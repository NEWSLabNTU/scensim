"""scensim #196 PR 6 (R4): actuator faults in the batch (docs/design/actuator-faults.md section 3,
actuator-faults-plan.md). The storyboard's `FaultAction`, which generalises #198's sensor fault
action, reads the actuator kinds with seats' line (scensim_sampler.fault_line); `SlotFaults`
holds each actuator fault's window per slot; `core.before_physics` hands the ECU component the
slot's ActuatorFaults (sim_vehicle_ecu's batch faults dict) for exactly the steps applied in
(onset, onset + duration], as aib's gate does on seats, and counts them (`affected`)."""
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
    from sim_vehicle_ecu import signals
    from test_core import DT, PointMass, Accel, AccelBatch, cmds
    from test_sensor_fault import LaneWorld, CS4, NIGHT, started, model3
except ImportError:
    torch = None

# aib's fault gate, the scalar path on seats (Isaac): pure Python, beside this repository as
# a submodule; the parity test skips without it
AIB = HERE.parents[1] / "autoware_isaac_bridge" / "src" / "aib"


def gate_module():
    if not (AIB / "aib" / "fault.py").exists():
        return None
    sys.path.insert(0, str(AIB))
    try:
        from aib import fault
    except ImportError:
        return None
    return fault


def cs4(line, remaining=None):
    """CS4, its fault line replaced by `line`, with a `remaining` parameter declared (0.3)."""
    text = CS4.read_text()
    text, k = re.subn(r"(<CustomCommandAction type=\"scensim.fault\">)[^<]*(<)",
                      lambda m: m.group(1) + line + m.group(2), text)
    assert k == 1
    text, k = re.subn(r"(<ParameterDeclaration name=\"fault_duration\"[^>]*/>)",
                      lambda m: m.group(1) + '<ParameterDeclaration name="remaining" '
                      'parameterType="double" value="0.3"/>', text)
    assert k == 1
    p = Path(tempfile.mkdtemp()) / "cs4_actuator.xosc"
    p.write_text(text)
    return p


BRAKE = "brake_loss entity=ego target=brake.front remaining=$remaining duration=$fault_duration"
# two slots that start and end on different steps: a smaller gap cuts in later, and the
# durations differ
TWO = ({"values": {}}, {"values": {"gap": 8.0, "fault_duration": 0.8, "remaining": 0.5}})


def compiled(line=BRAKE, recs=({"values": {}},)):
    from scensim_batch import compile as C
    return C.compile_scenario(cs4(line), list(recs), LaneWorld(), provides=NIGHT)


if torch is not None:
    class Spy(AccelBatch):
        """test_core's component, taking actuator faults: it keeps the dict each step gets."""
        vectorised = True

        def __init__(self, n):
            super().__init__(None, {}, [1] * n)
            self.seen = []

        def step_batch(self, c, s, dt, faults=None):
            self.seen.append(None if faults is None else
                             {k: np.asarray(v).copy() for k, v in faults.items()})
            return super().step_batch(c, s, dt)


def run_of(c, component):
    from scensim_batch import core
    return core.BatchRun(c, LaneWorld(), PointMass(c.n), component, route_length=2000.0)


def drive(c, component, steps=200):
    """Step a run, recording per step the slots' start and the time before physics."""
    run = run_of(c, component)
    run.reset()
    n = c.n
    start, t_before, onset = [None] * n, [], [None] * n
    for k in range(1, steps + 1):
        t_before.append(run.ctx.t.clone())
        run.step(cmds(n, 0.0), DT)
        for s in range(n):
            if start[s] is None and int(started(c)[s]) > 0:
                start[s], onset[s] = k, float(run.ctx.t[s])
    return run, start, t_before, onset


def slot_faults(seen, s):
    """Slot s's ActuatorFaults at each step (step j + 1 at index j); no dict: none."""
    out = []
    for f in seen:
        if f is None:
            out.append(signals.NO_FAULTS)
        else:
            out.append(ecu_batch.batch_to_faults({k: v[s:s + 1] for k, v in f.items()}, 1)[0])
    return out


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Compiles(unittest.TestCase):
    """The storyboard's FaultAction reads the actuator kinds, its value per slot."""

    def test_an_actuator_line_compiles_to_a_fault_action(self):
        from scensim_batch.storyboard import FaultAction
        c = compiled(recs=TWO)
        act = c.storyboard.by_name("action", "fault").action
        self.assertIsInstance(act, FaultAction)
        self.assertEqual((act.kind, act.sensor), ("brake_loss", "brake.front"))
        self.assertEqual(act.duration.tolist(), [1.5, 0.8])
        self.assertEqual(act.value.tolist(), [0.3, 0.5])
        self.assertEqual(c.storyboard.fault_sensors(), ())
        self.assertEqual(c.storyboard.fault_actuators(), (("brake_loss", "brake.front"),))

    def test_a_kind_without_a_value_has_none(self):
        c = compiled("steer_stuck entity=ego target=steering duration=1")
        act = c.storyboard.by_name("action", "fault").action
        self.assertIsNone(act.value)
        self.assertEqual(c.storyboard.fault_actuators(), (("steer_stuck", "steering"),))

    def test_the_sensor_fault_is_a_fault_action_too(self):
        from scensim_batch.storyboard import FaultAction
        c = compiled("sensor_dropout entity=ego sensor=top duration=1")
        act = c.storyboard.by_name("action", "fault").action
        self.assertIsInstance(act, FaultAction)
        self.assertEqual((act.kind, act.sensor, act.value), ("sensor_dropout", "top", None))
        self.assertEqual(c.storyboard.fault_sensors(), ("top",))
        self.assertEqual(c.storyboard.fault_actuators(), ())

    def test_a_line_seats_refuses_is_refused_in_its_words(self):
        from scensim_batch.compile import CompileError
        with self.assertRaisesRegex(CompileError, "remaining=: drive_stuck takes no parameter"):
            compiled("drive_stuck entity=ego target=drive remaining=0.5 duration=1")
        with self.assertRaisesRegex(CompileError, r"brake_loss remaining=1.5: in \[0, 1\) "
                                                  r"\(slot 1\)"):
            compiled(recs=({"values": {}}, {"values": {"remaining": 1.5}}))
        with self.assertRaisesRegex(CompileError, "brake_loss target=brake.xx: its targets"):
            compiled("brake_loss entity=ego target=brake.xx duration=1")

    def test_a_target_that_differs_between_slots_is_refused_by_name(self):
        from scensim_batch.compile import CompileError
        with self.assertRaisesRegex(CompileError, r"target=\$fault_sensor.*'brake'.*"
                                                  r"'brake.rear'.*one target"):
            compiled("brake_loss entity=ego target=$fault_sensor duration=1",
                     ({"values": {"fault_sensor": "brake"}},
                      {"values": {"fault_sensor": "brake.rear"}}))

    def test_a_fault_on_another_entity_than_the_ego_is_refused_by_name(self):
        from scensim_batch.compile import CompileError
        with self.assertRaisesRegex(CompileError, r"entity=cutter.*the ego's actuators"):
            compiled("drive_loss entity=cutter target=drive duration=1")


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Window(unittest.TestCase):
    """The per-slot factors cover exactly the window's steps: those applied in (onset, onset +
    duration], onset the time of the tick that started the action; a step is applied at the
    time it steps to (ctx.t + dt), as aib's gate counts its ECU steps."""

    def test_the_per_slot_factors_cover_exactly_the_windows_steps(self):
        c = compiled(recs=TWO)
        spy = Spy(c.n)
        run, start, _, _ = drive(c, spy)
        self.assertEqual(len(spy.seen), 200)
        for s, (d, v) in enumerate(((1.5, 0.3), (0.8, 0.5))):
            self.assertIsNotNone(start[s])
            fs = slot_faults(spy.seen, s)
            faulted = [j + 1 for j, f in enumerate(fs) if f != signals.NO_FAULTS]
            self.assertEqual(faulted, list(range(start[s] + 1, start[s] + 1 + round(d / DT))),
                             s)
            for j in faulted:
                self.assertEqual(fs[j - 1].brake_factor, (v, v, 1.0, 1.0))
            self.assertEqual(int(run.faults.affected[("brake_loss", "brake.front")][s]),
                             round(d / DT))

    def test_windows_in_different_slots_start_and_end_on_different_steps(self):
        c = compiled(recs=TWO)
        spy = Spy(c.n)
        _, start, _, _ = drive(c, spy)
        first, last = [], []
        for s in range(2):
            faulted = [j + 1 for j, f in enumerate(slot_faults(spy.seen, s))
                       if f != signals.NO_FAULTS]
            first.append(faulted[0])
            last.append(faulted[-1])
        self.assertNotEqual(start[0], start[1])
        self.assertNotEqual(first[0], first[1])
        self.assertNotEqual(last[0], last[1])

    def test_no_dict_before_or_after_every_window(self):
        """A step no slot's window holds hands the component no faults at all."""
        c = compiled()
        spy = Spy(c.n)
        _, start, _, _ = drive(c, spy)
        held = [j + 1 for j, f in enumerate(spy.seen) if f is not None]
        self.assertEqual(held, list(range(start[0] + 1, start[0] + 31)))

    def test_a_reset_clears_the_slots_window_and_count(self):
        c = compiled(recs=({"values": {}}, {"values": {}}))
        spy = Spy(c.n)
        run, start, _, _ = drive(c, spy, steps=start_plus(c, 5))
        key = ("brake_loss", "brake.front")
        self.assertEqual(run.faults.affected[key].tolist(), [5, 5])
        run.reset(torch.tensor([True, False]))
        self.assertEqual(run.faults.affected[key].tolist(), [0, 5])
        spy.seen.clear()
        run.step(cmds(2, 0.0), DT)
        f = spy.seen[0]
        self.assertEqual(f["brake_factor"][:, 0].tolist(), [1.0, 0.3])

    def test_a_step_that_does_not_add_up_exactly_still_gives_the_count(self):
        from scensim_batch import core
        dt = 1 / 60
        c = compiled()
        spy = Spy(c.n)
        run = core.BatchRun(c, LaneWorld(), PointMass(c.n), spy, route_length=2000.0)
        run.reset()
        start = None
        for k in range(1, 600):
            run.step(cmds(1, 0.0), dt)
            if start is None and int(started(c)[0]) > 0:
                start = k
        held = [j + 1 for j, f in enumerate(spy.seen) if f is not None]
        self.assertEqual(held, list(range(start + 1, start + 91)))

    def test_a_component_that_takes_no_faults_is_refused_by_name(self):
        c = compiled()
        with self.assertRaisesRegex(ValueError, r"brake_loss.*takes no actuator faults"):
            run_of(c, ecu_batch.load_batch(Accel, {}, {}, [1]))

    def test_a_component_without_faults_is_fine_on_a_sensor_fault(self):
        c = compiled("sensor_dropout entity=ego sensor=top duration=1")
        run = run_of(c, ecu_batch.load_batch(Accel, {}, {}, [1]))
        run.reset()
        run.step(cmds(1, 0.0), DT)


def start_plus(c, k):
    """The step count that puts a run k steps into its fault (both slots start together)."""
    spy = Spy(c.n)
    _, start, _, _ = drive(c, spy)
    return start[0] + k


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class AnEndedSlot(unittest.TestCase):
    """#254: a slot whose storyboard has ended (exitSuccess, exitFailure) keeps its clock where
    it ended, which may be inside a fault's window; the batch still steps it. It gets no fault
    and no count from its end on: `affected` covers only the steps the slot ran. A sensor's
    mask is the same: an ended slot's sensors read ok."""

    def end_slot_0(self, line, k=5, more=10):
        c = compiled(line, recs=({"values": {}}, {"values": {}}))
        spy = Spy(c.n)
        run, _, _, _ = drive(c, spy, steps=start_plus(c, k))
        run.storyboard.outcome[0] = 1          # slot 0's storyboard ends here (a success)
        spy.seen.clear()
        obs = []
        for _ in range(more):
            obs.append(run.step(cmds(2, 0.0), DT))
        return run, spy, obs

    def test_its_actuator_fault_and_count_stop_at_its_end(self):
        run, spy, _ = self.end_slot_0(BRAKE)
        key = ("brake_loss", "brake.front")
        self.assertEqual(run.faults.affected[key].tolist(), [5, 15])
        for f in spy.seen:
            self.assertIsNotNone(f)                       # slot 1 is still in its window
            self.assertEqual(f["brake_factor"][:, 0].tolist(), [1.0, 0.3])

    def test_its_sensor_reads_ok_from_its_end(self):
        _, _, obs = self.end_slot_0("sensor_dropout entity=ego sensor=top duration=1")
        for o in obs:
            self.assertEqual(o["sensor_ok"]["top"].tolist(), [True, False])


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Scalar(unittest.TestCase):
    """The onset matches the scalar path: aib's fault gate (seats on Isaac), told the frame the
    fault was asked at (the start tick's time) and asked each step at the time it steps to,
    gives the same ActuatorFaults as the batch's slot, step for step."""

    def parity(self, line, recs, target, value):
        fault = gate_module()
        if fault is None:
            self.skipTest("aib (autoware_isaac_bridge) is not beside this repository")
        c = compiled(line, recs)
        spy = Spy(c.n)
        _, start, t_before, onset = drive(c, spy)
        for s in range(c.n):
            gate = fault.FaultGate([], ecu=True)
            gate.on_frame(round(onset[s] * 1e9))
            d = float(c.storyboard.by_name("action", "fault").action.duration[s])
            ok, why, on_ns, _ = gate.request("f", line.split()[0], target, d, value[s])
            self.assertTrue(ok, why)
            self.assertEqual(on_ns, round(onset[s] * 1e9))
            batch = slot_faults(spy.seen, s)
            for j in range(start[s], len(spy.seen)):    # the steps after the request
                at = round((float(t_before[j][s]) + DT) * 1e9)
                want = gate.actuator_faults(at) or signals.NO_FAULTS
                self.assertEqual(batch[j], want, (s, j + 1))

    def test_brake_loss_on_a_circuit(self):
        self.parity(BRAKE, TWO, "brake.front", (0.3, 0.5))

    def test_steer_stuck(self):
        nan = float("nan")
        self.parity("steer_stuck entity=ego target=steering duration=$fault_duration", TWO,
                    "steering", (nan, nan))

    def test_drive_loss_default(self):
        nan = float("nan")
        self.parity("drive_loss entity=ego target=drive duration=$fault_duration", TWO,
                    "drive", (nan, nan))


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Ecu(unittest.TestCase):
    """On the shipped ECU's batch (`ev`), the degraded flag follows the window per slot."""

    def test_brake_loss_degrades_for_exactly_the_window(self):
        car = model3()
        if car is None:
            self.skipTest("sim_vehicle_ecu's test car is not beside its package")
        c = compiled(recs=TWO)
        ev = ecu_batch.load_batch("ev", car, None, [1, 2])
        flags = []

        class Watch:
            def __init__(self, inner):
                self.inner = inner

            def __getattr__(self, k):
                return getattr(self.inner, k)

            def step_batch(self, commands, sensors, dt, faults=None):
                act = self.inner.step_batch(commands, sensors, dt, faults=faults)
                flags.append(np.asarray(self.inner.debug["degraded_brake_loss"]).copy())
                return act

        _, start, _, _ = drive(c, Watch(ev))
        for s, d in ((0, 1.5), (1, 0.8)):
            self.assertEqual([j + 1 for j, f in enumerate(flags) if f[s]],
                             list(range(start[s] + 1, start[s] + 1 + round(d / DT))), s)


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Grammar(unittest.TestCase):
    """#253: the batch reads a line's parameters as seats do, key=$name only."""

    def test_a_bare_or_expression_parameter_is_refused_by_name(self):
        from scensim_batch.compile import CompileError
        with self.assertRaisesRegex(CompileError, r"'\$k': a parameter is written key=\$name"):
            compiled("$k entity=ego target=brake duration=1")
        with self.assertRaisesRegex(CompileError, "an expression"):
            compiled("brake_loss entity=ego target=brake duration=${fault_duration}")
