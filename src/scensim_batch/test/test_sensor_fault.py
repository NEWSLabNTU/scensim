"""scensim #198 PR 7: `scensim.fault` in the batch (docs/design/sensor-faults.md section 4,
sensor-faults-plan.md B1-B4). CS4 compiles; its fault is a per-slot mask on what the policy may
see (`obs["sensor_ok"]`), over the observations stamped in (onset, onset + duration] as seats
holds back the measurements stamped there; a policy declares the sensors it perceives through;
an `ecu.*` fault clears the ECU's per-channel valid for the same stamps."""
import re
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import numpy as np
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
    from test_core import DT, PointMass, StraightWorld, Accel, cmds
except ImportError:
    torch = None

if torch is not None:
    class LaneWorld(StraightWorld):
        """test_core's straight world with lane coordinates (s along x, t across): CS4's
        cut-in trigger is a RelativeDistanceCondition in lane coordinates, which the batch
        runs only on a world adapter with lane_st."""

        def lane_st(self, x, y):
            return x, y


CS4 = HERE.parents[1] / "scensim_sampler" / "examples" / "cases" / "cs4_lidar_dropout_cutin.xosc"
NIGHT = ("world knob illumination=night",)


def cs4(line=None):
    """CS4, its fault line replaced by `line` when given."""
    if line is None:
        return CS4
    text = CS4.read_text()
    text, k = re.subn(r"(<CustomCommandAction type=\"scensim.fault\">)[^<]*(<)",
                      lambda m: m.group(1) + line + m.group(2), text)
    assert k == 1
    p = Path(tempfile.mkdtemp()) / "cs4.xosc"
    p.write_text(text)
    return p


def compiled(path=CS4, recs=({"values": {}},)):
    from scensim_batch import compile as C
    return C.compile_scenario(path, list(recs), LaneWorld(), provides=NIGHT)


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Compiles(unittest.TestCase):
    """B1: CS4 compiles; its line is seats' (scensim_sampler.fault_line), resolved per slot."""

    def test_cs4_compiles_to_a_fault_on_the_egos_top(self):
        from scensim_batch.storyboard import SensorFaultAction
        c = compiled(recs=({"values": {}}, {"values": {"fault_duration": 0.8}}))
        act = c.storyboard.by_name("action", "fault").action
        self.assertIsInstance(act, SensorFaultAction)
        self.assertEqual(act.sensor, "top")
        self.assertEqual(act.duration.tolist(), [1.5, 0.8])
        self.assertEqual(c.storyboard.fault_sensors(), ("top",))

    def test_a_sensor_that_differs_between_slots_is_refused_by_name(self):
        from scensim_batch.compile import CompileError as StoryboardError  # wraps it
        with self.assertRaisesRegex(StoryboardError, r"sensor=\$fault_sensor.*'top'.*'imu'"):
            compiled(recs=({"values": {}}, {"values": {"fault_sensor": "imu"}}))

    def test_a_fault_on_another_entity_than_the_ego_is_refused_by_name(self):
        from scensim_batch.compile import CompileError as StoryboardError  # wraps it
        with self.assertRaisesRegex(StoryboardError, r"entity=cutter.*the ego"):
            compiled(cs4("sensor_dropout entity=cutter sensor=top duration=1"))

    def test_a_line_seats_refuses_is_refused_in_its_words(self):
        from scensim_batch.compile import CompileError as StoryboardError  # wraps it
        with self.assertRaisesRegex(StoryboardError, "sensor_dropout needs duration="):
            compiled(cs4("sensor_dropout entity=ego sensor=top"))
        with self.assertRaisesRegex(StoryboardError, "duration=-1.0: a positive number"):
            compiled(cs4("sensor_dropout entity=ego sensor=top duration=$fault_duration"),
                     ({"values": {"fault_duration": -1.0}},))

    def test_an_unknown_ecu_channel_is_refused_naming_the_known_ones(self):
        from scensim_batch.compile import CompileError as StoryboardError  # wraps it
        with self.assertRaisesRegex(StoryboardError, r"ecu.wheel_speed.xx.*ecu.wheel_speed.fl.*"
                                                     r"ecu.imu"):
            compiled(cs4("sensor_dropout entity=ego sensor=ecu.wheel_speed.xx duration=1"))


def run_of(c, component=None):
    from scensim_batch import core
    comp = component if component is not None else ecu_batch.load_batch(Accel, {}, {},
                                                                         [1] * c.n)
    return core.BatchRun(c, LaneWorld(), PointMass(c.n), comp, route_length=2000.0)


def started(c):
    """The fault action's executions per slot so far."""
    return c.storyboard.count[id(c.storyboard.by_name("action", "fault"))]


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Window(unittest.TestCase):
    """B2: `obs["sensor_ok"]["top"]` is False for exactly round(duration / dt) steps: the
    observations stamped in (onset, onset + duration], onset the time of the tick that started
    the action (seats: the measurements stamped after the frame the fault was asked at, through
    its end, sim_vehicle_interfaces Fault.srv). The first masked step is the one after the
    start; elsewhere, and in every slot without the fault, True."""

    def window(self, dt, recs, steps):
        c = compiled(recs=recs)
        n = c.n
        run = run_of(c)
        obs = run.reset()
        self.assertEqual(obs["sensor_ok"]["top"].tolist(), [True] * n)
        start, masked = [None] * n, [[] for _ in range(n)]
        for k in range(1, steps + 1):
            obs = run.step(cmds(n, 0.0), dt)
            ok = obs["sensor_ok"]["top"]
            self.assertEqual(ok.dtype, torch.bool)
            for s in range(n):
                if start[s] is None and int(started(c)[s]) > 0:
                    start[s] = k
                if not bool(ok[s]):
                    masked[s].append(k)
        return start, masked

    def test_the_window_is_round_duration_over_dt_steps_after_the_start(self):
        start, masked = self.window(0.05, ({"values": {}}, {"values": {"fault_duration": 0.8}}),
                                    200)
        for s, d in ((0, 1.5), (1, 0.8)):
            self.assertIsNotNone(start[s])
            self.assertEqual(masked[s], list(range(start[s] + 1, start[s] + 1 + round(d / 0.05))),
                             s)
        self.assertEqual(len(masked[0]), 30)

    def test_a_step_that_does_not_add_up_exactly_still_gives_the_count(self):
        dt = 1 / 60          # sums of it are not exact in a double
        start, masked = self.window(dt, ({"values": {}},), 500)
        self.assertEqual(masked[0], list(range(start[0] + 1, start[0] + 91)))

    def test_a_reset_clears_the_slots_fault(self):
        c = compiled(recs=({"values": {}}, {"values": {}}))
        run = run_of(c)
        run.reset()
        for _ in range(200):
            obs = run.step(cmds(2, 0.0), DT)
            if not bool(obs["sensor_ok"]["top"].any()):
                break
        self.assertEqual(obs["sensor_ok"]["top"].tolist(), [False, False])
        obs = run.reset(torch.tensor([True, False]))
        self.assertEqual(obs["sensor_ok"]["top"].tolist(), [True, False])
        obs = run.step(cmds(2, 0.0), DT)
        self.assertEqual(obs["sensor_ok"]["top"].tolist(), [True, False])

    def test_a_scenario_without_a_fault_has_no_sensor_ok(self):
        from scensim_batch import compile as C
        cs2 = HERE.parents[1] / "scensim_sampler" / "examples" / "cases" / \
            "cs2_lead_brakes_wet_night.xosc"
        c = C.compile_scenario(cs2, [{"values": {}}], StraightWorld(), provides=NIGHT)
        obs = run_of(c).reset()
        self.assertNotIn("sensor_ok", obs)


def aeb_steps(mask_of, steps=200):
    """aeb_ttc on a walker standing 30 m ahead of an ego at 10 m/s (test_pointmass's), its
    `top` masked at the steps `mask_of(k, braking)` says; [(k, ttc, acceleration)]."""
    from types import SimpleNamespace as NS
    from scensim_batch import pointmass as P
    ent = lambda length, width: NS(cx=0.0, length=length, width=width)   # noqa: E731
    run = NS(ego=0, c=NS(n=1, entities=[ent(4.0, 2.0), ent(0.4, 0.5)]))
    aeb = P.AebTtc(run, 1)
    x, v, out = 0.0, 10.0, []
    t = lambda q: torch.tensor(q, dtype=torch.float64)   # noqa: E731
    for k in range(steps):
        obs = {"x": t([[x, 30.0]]), "y": t([[0.0, 0.0]]), "yaw": t([[0.0, 0.0]]),
               "v": t([[v, 0.0]]),
               "sensor_ok": {"top": torch.tensor([not mask_of(k, bool(aeb.braking[0]))])}}
        a = float(aeb(obs)["acceleration"][0])
        out.append((k, (30.0 - 0.2 - 2.0 - x) / v if v > 0 else None, a))
        v = max(0.0, v + a * DT)
        x += v * DT
    return out


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Policy(unittest.TestCase):
    """B3: aeb_ttc perceives the walker through `top`. While `top` is masked it keeps its
    braking latch and starts no new brake; a policy is refused, by name, on a run whose scenario
    faults an ego sensor it does not declare (at bind time: the compile does not know the
    policy)."""

    def test_aeb_ttc_declares_top(self):
        from scensim_batch import pointmass as P
        self.assertEqual(P.AebTtc.sensors, ("top",))

    def test_no_new_brake_while_top_is_masked(self):
        from scensim_batch import pointmass as P
        free = aeb_steps(lambda k, b: False)
        first = next(k for k, _, a in free if a < 0)
        late = first + 5
        held = aeb_steps(lambda k, b: k < late)
        for k, ttc, a in held[:late]:
            self.assertEqual(a, 0.0, (k, ttc))
        self.assertLess(held[first][1], P.TTC)      # it would have braked there
        self.assertEqual(held[late][2], -P.DECEL)   # and brakes on the first step it sees

    def test_the_latch_holds_while_top_is_masked(self):
        from scensim_batch import pointmass as P
        out = aeb_steps(lambda k, braking: braking)  # masked from the step after it brakes
        first = next(k for k, _, a in out if a < 0)
        moving = [a for k, ttc, a in out[first:] if ttc is not None]
        self.assertTrue(moving and all(a == -P.DECEL for a in moving))

    def test_a_run_that_faults_top_binds_aeb_ttc(self):
        from scensim_batch import pointmass as P
        c = compiled()
        P.AebTtc(run_of(c), c.index("cutter"))

    def test_a_fault_on_a_sensor_the_policy_does_not_declare_is_refused_by_name(self):
        from scensim_batch import faults, pointmass as P
        c = compiled(recs=({"values": {"fault_sensor": "camera6"}},))
        with self.assertRaisesRegex(faults.PolicySensorError,
                                    r"aeb_ttc.*'camera6'.*top.*velocity, steering, ecu\."):
            P.AebTtc(run_of(c), c.index("cutter"))
        with self.assertRaisesRegex(faults.PolicySensorError, r"blind.*'top'"):
            faults.check_policy(run_of(compiled()), "blind", ())

    def test_reports_and_ecu_channels_need_no_declaration(self):
        from scensim_batch import pointmass as P
        for sensor in ("velocity", "steering", "ecu.imu", "ecu.wheel_speed.rr"):
            c = compiled(recs=({"values": {"fault_sensor": sensor}},))
            P.AebTtc(run_of(c), c.index("cutter"))


class Spy:
    """A component that keeps the sensor dict each step hands it."""

    def __init__(self, inner):
        self.inner, self.seen = inner, []

    def __getattr__(self, k):
        return getattr(self.inner, k)

    def step_batch(self, commands, sensors, dt):
        self.seen.append(sensors)
        return self.inner.step_batch(commands, sensors, dt)


def model3():
    """sim_vehicle_ecu's own test car (its test/test_calibration.py), or None."""
    import importlib.util
    import sim_vehicle_ecu
    f = Path(sim_vehicle_ecu.__file__).resolve().parents[1] / "test" / "test_calibration.py"
    if not f.exists():
        return None
    spec = importlib.util.spec_from_file_location("ecu_test_calibration", f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.MODEL3


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class EcuChannels(unittest.TestCase):
    """B4: an `ecu.*` fault clears the ECU's per-channel valid (valid_wheels [N, 4], valid_imu
    [N]) for the readings stamped in (onset, onset + duration]: a reading the component takes
    before physics step j is the state of step j - 1, so the steps are the window's
    observations' successors, round(d / dt) of them."""

    def channels(self, sensor, recs=({"values": {}}, {"values": {"fault_duration": 0.8}}),
                 component=None, steps=200):
        c = compiled(cs4(f"sensor_dropout entity=ego sensor={sensor} "
                         "duration=$fault_duration"), recs)
        n = c.n
        spy = Spy(component if component is not None
                  else ecu_batch.load_batch(Accel, {}, {}, [1] * n))
        run = run_of(c, spy)
        run.reset()
        start = [None] * n
        for k in range(1, steps + 1):
            run.step(cmds(n, 0.0), DT)
            for s in range(n):
                if start[s] is None and int(started(c)[s]) > 0:
                    start[s] = k
        out = []
        for s in range(n):
            wheels = [[j + 1 for j, d in enumerate(spy.seen)
                       if not np.asarray(d.get("valid_wheels", np.ones((n, 4), bool)))[s, w]]
                      for w in range(4)]
            imu = [j + 1 for j, d in enumerate(spy.seen)
                   if not np.asarray(d.get("valid_imu", np.ones(n, bool)))[s]]
            out.append((start[s], wheels, imu))
        self.assertTrue(all(bool(np.all(np.asarray(d["valid"]))) for d in spy.seen[1:]))
        return out, spy

    def test_a_wheel_channel_is_invalid_for_exactly_the_window(self):
        out, _ = self.channels("ecu.wheel_speed.fl")
        for s, d in ((0, 1.5), (1, 0.8)):
            start, wheels, imu = out[s]
            self.assertIsNotNone(start)
            self.assertEqual(wheels[0], list(range(start + 2, start + 2 + round(d / DT))), s)
            self.assertEqual(wheels[1:], [[], [], []])
            self.assertEqual(imu, [])

    def test_the_imu_channel(self):
        out, _ = self.channels("ecu.imu", recs=({"values": {}},))
        start, wheels, imu = out[0]
        self.assertEqual(imu, list(range(start + 2, start + 32)))
        self.assertEqual(wheels, [[], [], [], []])

    def test_rr_is_the_fourth_wheel(self):
        out, _ = self.channels("ecu.wheel_speed.rr", recs=({"values": {}},))
        start, wheels, _ = out[0]
        self.assertEqual(wheels[:3], [[], [], []])
        self.assertEqual(len(wheels[3]), 30)

    def test_the_ecus_degraded_mode_follows_the_channel(self):
        car = model3()
        if car is None:
            self.skipTest("sim_vehicle_ecu's test car is not beside its package")
        ev = ecu_batch.load_batch("ev", car, None, [1, 2])
        degraded = []

        class Watch(Spy):
            def step_batch(self, commands, sensors, dt):
                act = Spy.step_batch(self, commands, sensors, dt)
                degraded.append((np.asarray(self.inner.debug["degraded_abs_off_0"]).copy(),
                                 np.asarray(self.inner.debug["degraded_esc_off"]).copy()))
                return act

        out, spy = self.channels("ecu.wheel_speed.fl", component=Watch(ev))
        for s in range(2):
            start, wheels, _ = out[s]
            self.assertEqual([j + 1 for j, (a, _) in enumerate(degraded) if a[s]], wheels[0])
            self.assertEqual([j + 1 for j, (_, e) in enumerate(degraded) if e[s]], wheels[0])


if __name__ == "__main__":
    unittest.main()
