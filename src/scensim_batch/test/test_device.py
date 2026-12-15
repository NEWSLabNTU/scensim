"""K2.2c: BatchRun resident on a GPU equals the CPU path. The same compiled scenario
(cs2: an SSv2 default lead and a storyboard that brakes it), the same commands, once on the
CPU with a numpy component (the reference: the CPU contract) and once compiled, stepped and
observed on cuda with the component on torch there (array_api "torch"): every entity's pose
and speed agree to 1e-9 (bit for bit where no transcendental is computed; CUDA's sin, cos and
atan2 may differ from the CPU's in the last bit), the storyboard's states and the outcomes
exactly. Skipped without torch 2 and a GPU it has kernels for (the Isaac Lab venv's)."""
import contextlib
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
# before its own sim_vehicle_ecu imports, not through test_core's: gpu_test.sh discovers this
# file alone (issue 283)
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

def cuda_unusable(torch):
    """Why torch cannot run on CUDA device 0 here, or None (issue 179; the same check as
    src/scensim/test/test_behaviour.py's, which has its tests): no device, or a card this
    torch has no kernel for (sm_XY, an earlier minor of its major, or a PTX at or below it)."""
    if not torch.cuda.is_available():
        return "no CUDA device"
    major, minor = torch.cuda.get_device_capability(0)
    cc = major * 10 + minor
    get = getattr(torch.cuda, "get_arch_list", None)
    archs = list(get()) if get else []
    if not archs:
        return None

    def number(a, prefix):
        digits = "".join(ch for ch in a[len(prefix):] if ch.isdigit())
        return int(digits) if a.startswith(prefix) and digits else None
    for a in archs:
        sm, ptx = number(a, "sm_"), number(a, "compute_")
        if (sm is not None and sm // 10 == major and sm <= cc) or (ptx is not None and ptx <= cc):
            return None
    return (f"torch {torch.__version__} has no kernel for {torch.cuda.get_device_name(0)} "
            f"(sm_{cc}); its arch list: {' '.join(archs)}")


try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
    from sim_vehicle_ecu import xp as xpmod
    if int(torch.__version__.split(".")[0]) < 2:
        WHY = f"torch {torch.__version__}: torch 2 needed"
    else:
        WHY = cuda_unusable(torch)
    # and a kernel run, for what an arch list cannot tell
    if WHY is None and torch.zeros(1, device="cuda").add(1).item() != 1.0:
        WHY = "a kernel on cuda gave a wrong result"
except Exception as e:   # noqa: BLE001 - no torch, or a GPU it cannot run on
    WHY = f"no torch 2 with a usable GPU ({type(e).__name__}: {e})"
CUDA = WHY is None
WHY = WHY or ""
try:      # the CPU tests: torch and sim_vehicle_ecu, any GPU or none
    import numpy as np
    import torch  # noqa: F811
    from sim_vehicle_ecu import batch as ecu_batch  # noqa: F811
    HAVE_ECU = True
except Exception:   # noqa: BLE001
    HAVE_ECU = False

from test_core import CASES, DT, MASS, RADIUS, PointMass, StraightWorld, cmds  # noqa: E402


class AccelXBatch:
    """test_core's AccelBatch written over sim_vehicle_ecu.xp: numpy and torch."""
    commands, truth = "autoware", ()
    array_api = ("numpy", "torch")

    def __init__(self, vehicle, params, seeds, xp=None):
        self.xp = xp or xpmod.namespace("numpy")
        self.n = len(seeds)

    def reset_batch(self, mask):
        pass

    def step_batch(self, c, s, dt):
        xp = self.xp
        a = xp.where(xp.asarray(c["valid"], xp.bool), xp.asarray(c["acceleration"], xp.float64),
                     0.0)
        torque = a * MASS * RADIUS
        zero = xp.zeros(self.n)
        rear_d = xp.where(torque > 0, torque / 2, zero)
        rear_b = xp.where(torque < 0, -torque / 2, zero)
        drive = xp.zeros((self.n, 4))
        brake = xp.zeros((self.n, 4))
        drive[:, 2], drive[:, 3] = rear_d, rear_d
        brake[:, 2], brake[:, 3] = rear_b, rear_b
        return {"drive": drive, "brake": brake, "tire_angle": xp.zeros(self.n)}


class AccelX:
    batch = AccelXBatch


@unittest.skipUnless(CUDA, WHY)
class DeviceResident(unittest.TestCase):
    def run_on(self, device, recs, steps):
        from scensim_batch import compile as C, core
        ctx = torch.device(device) if device != "cpu" else None
        if ctx is not None:
            ctx.__enter__()
        try:
            c = C.compile_scenario(CASES / "cs2_lead_brakes_wet_night.xosc", recs,
                                   StraightWorld(), provides=("world knob illumination=night",),
                                   device=device)
            c.y[:, c.index("ego")] = 3.5      # the next lane, as test_core's
            backend = PointMass(c.n)
        finally:
            if ctx is not None:
                ctx.__exit__(None, None, None)
        api = "torch" if device != "cpu" else "numpy"
        comp = ecu_batch.load_batch(AccelX, {}, {}, [7] * len(recs), array_api=api,
                                    device=device if api == "torch" else None)
        run = core.BatchRun(c, StraightWorld(), backend, comp, device=device)
        run.route_length = 1000.0
        run.reset()
        out = []
        for k in range(steps):
            a = 1.0 if k < 40 else -2.0
            cm = cmds(len(recs), a)
            if device != "cpu":
                cm = {f: torch.as_tensor(v, device=device) for f, v in cm.items()}
            obs = run.step(cm, DT)
            states = {p: int(run.storyboard.state[id(node)][0])
                      for p, node in _paths(run.storyboard).items()}
            out.append(({f: obs[f].detach().cpu().clone() for f in ("x", "y", "yaw", "v")},
                        states, [o for o in run.outcome()]))
        return c, run, out

    def test_cuda_equals_the_cpu_path(self):
        recs = [{"values": {"ego_speed": 20.0, "lead_speed": 22.0, "onset_s": 3.0}},
                {"values": {"ego_speed": 10.0, "onset_s": 2.0}}]
        _, cpu_run, cpu = self.run_on("cpu", recs, 120)
        _, gpu_run, gpu = self.run_on("cuda", recs, 120)
        self.assertEqual(gpu_run.obs["x"].device.type, "cuda")
        self.assertEqual(gpu_run.storyboard.outcome.device.type, "cuda")
        for k, ((a, sa, oa), (b, sb, ob)) in enumerate(zip(cpu, gpu)):
            for f in a:
                self.assertTrue(torch.allclose(a[f], b[f], rtol=0, atol=1e-9),
                                (k, f, (a[f] - b[f]).abs().max().item()))
            self.assertEqual(sa, sb, k)
            self.assertEqual(oa, ob, k)


def _speed_loop():
    """scensim's own stateful test component and its car (#132: it stands where the roboracer
    project's VESC stood, which left with the project): batched tensor state, a per-step update
    of tensors alone, a host check only at BatchRun's checks."""
    sys.path.insert(0, str(HERE / "data"))
    from speed_loop_component import CAR, SpeedLoop
    return SpeedLoop, CAR


@unittest.skipUnless(CUDA, WHY)
class NoHostSync(unittest.TestCase):
    """094 P2's configuration (an ego alone, a storyboard that ends it on time, a stateful
    component on torch on the device: scensim's speed loop, as the VESC was): no host sync in a step between BatchRun's checks, every
    `sync_every` steps (torch's sync debug mode raises on one); what the skipped checks guard is
    raised at the next."""

    def run_of(self, cls, vehicle, n=4, **kw):
        from scensim_batch import compile as C, core
        with torch.device("cuda"):
            c = C.compile_scenario(HERE.parent / "scripts" / "check_resident.xosc", [{}] * n,
                                   StraightWorld(), device="cuda")
            backend = PointMass(n)
        comp = ecu_batch.load_batch(cls, vehicle, {}, list(range(n)), array_api="torch",
                                    device="cuda")
        run = core.BatchRun(c, StraightWorld(), backend, comp, device="cuda", **kw)
        run.route_length = 1000.0
        run.reset()
        return run

    def vesc_commands(self, n):
        from sim_vehicle_ecu.signals import MOTOR_MODES
        d = "cuda"
        return {"value": torch.full((n,), 3000.0, dtype=torch.float64, device=d),
                "servo": torch.full((n,), 0.6, dtype=torch.float64, device=d),
                "motor": torch.full((n,), MOTOR_MODES.index("speed"), dtype=torch.int64, device=d),
                "age": torch.zeros(n, dtype=torch.float64, device=d),
                "valid": torch.ones(n, dtype=torch.bool, device=d)}

    @contextlib.contextmanager
    def allow_running_distance(self, calls):
        """Let SSv2's running distance sync (npc.running_distance: its planner looped until every
        vehicle reached its target, asked every 8th iteration; batch-executor.md's 2.5 syncs a
        step for cs2), as test_no_host_reads' CPU twin does, counting its calls: any other sync
        still raises. #283's ruling (B): only that read is allowed."""
        from scensim_batch import npc
        inner = npc.running_distance

        def counted(*a, **k):
            mode = torch.cuda.get_sync_debug_mode()
            torch.cuda.set_sync_debug_mode(0)
            try:
                return inner(*a, **k)
            finally:
                torch.cuda.set_sync_debug_mode(mode)
                calls.append(mode)
        npc.running_distance = counted
        try:
            yield
        finally:
            npc.running_distance = inner

    def steps_without_sync(self, run, commands, steps):
        checks, quiet = 0, 0
        for _ in range(steps):
            checking = run._ticks % run.sync_every == 0
            if not checking:
                torch.cuda.set_sync_debug_mode("error")
            try:
                run.step(commands, DT)
            finally:
                torch.cuda.set_sync_debug_mode(0)
            checks += checking
            quiet += not checking
        return checks, quiet

    def test_no_sync_between_checks_with_a_stateful_component(self):
        cls, car = _speed_loop()
        run = self.run_of(cls, car)
        cm = self.vesc_commands(run.c.n)
        for _ in range(2):          # the first steps build what later ones reuse
            run.step(cm, DT)
        checks, quiet = self.steps_without_sync(run, cm, 140)    # past the 6 s exit
        self.assertGreater(quiet, 120)
        self.assertGreaterEqual(checks, 8)
        self.assertEqual(run.outcome(), ["success"] * run.c.n)

    def test_no_sync_between_checks_with_a_torch_component(self):
        run = self.run_of(AccelX, {})
        cm = {f: torch.as_tensor(v, device="cuda") for f, v in cmds(run.c.n, 1.0).items()}
        for _ in range(2):
            run.step(cm, DT)
        checks, quiet = self.steps_without_sync(run, cm, 140)
        self.assertGreater(quiet, 120)
        self.assertEqual(run.outcome(), ["success"] * run.c.n)

    def test_no_sync_between_checks_with_signals(self):
        """092 K2.3 signals, step 5 (batch-executor.md section 16, "Sync-free steps"): a run
        with RoadNetwork's controllers, a TrafficSignalStateAction, a TrafficSignalController-
        Action and a default vehicle that stops for its lights (data/nohostsync_signals.xosc, on
        test_npc_signals' polyline map) steps with no host read between checks but the default
        vehicle's own running distance (allowed and counted, as in test_no_host_reads; #283);
        the vehicle's stop lines are found on the host only when its route is built. The vehicle brakes for a
        light (the stop-line path ran) and every slot ends in success at t > 9."""
        from scensim_batch import compile as C, core
        from test_npc_signals import world
        n = 4
        w = world()
        with torch.device("cuda"):
            c = C.compile_scenario(HERE / "data" / "nohostsync_signals.xosc", [{}] * n, w,
                                   device="cuda")
            backend = PointMass(n)
        comp = ecu_batch.load_batch(AccelX, {}, {}, list(range(n)), array_api="torch",
                                    device="cuda")
        run = core.BatchRun(c, w, backend, comp, route_length=200.0, device="cuda")
        run.reset()
        self.assertIsNotNone(run.signals)
        cm = {f: torch.as_tensor(v, device="cuda") for f, v in cmds(n, 0.0).items()}
        car = c.index("car")
        for _ in range(2):          # the first steps build what later ones reuse
            run.step(cm, DT)
        slowest, checks, quiet, calls = float("inf"), 0, 0, []
        for _ in range(int(9.5 / DT)):
            with self.allow_running_distance(calls):
                c_, q_ = self.steps_without_sync(run, cm, 1)
            checks, quiet = checks + c_, quiet + q_
            if c_:                  # read on a check's step only: a read is a sync
                slowest = min(slowest, float(run.obs["v"][:, car].min()))
        self.assertGreater(quiet, 150)
        # the allowed read ran between checks (mode 2, "error"): it is the one sync there
        self.assertGreater(calls.count(2), 150)
        self.assertLess(slowest, 7.5)       # it braked for a light
        self.assertEqual(run.outcome(), ["success"] * n)

    def test_no_sync_between_checks_with_trajectories(self):
        """FollowTrajectoryActions on a default car and a pedestrian (data/ft_straight.xosc) on
        the engine that claims no sync, torch_sync_free (batch-executor.md section 18; #283):
        none but the car's running distance in the step the actions start in (t = 0.5) and two
        with both running. Few steps: a lazy one takes about 7 s on a GPU."""
        from scensim_batch import compile as C, core
        n = 2
        with torch.device("cuda"):
            c = C.compile_scenario(HERE / "data" / "ft_straight.xosc", [{}] * n, StraightWorld(),
                                   device="cuda")
            backend = PointMass(n)
        comp = ecu_batch.load_batch(AccelX, {}, {}, list(range(n)), array_api="torch",
                                    device="cuda")
        run = core.BatchRun(c, StraightWorld(), backend, comp, route_length=1000.0,
                            device="cuda", trajectories="torch_sync_free")
        run.reset()
        cm = {f: torch.as_tensor(v, device="cuda") for f, v in cmds(n, 0.0).items()}
        tr, actors = run.trajectories, [c.index("tracker"), c.index("walker")]
        lazy_every, run.sync_every = run.sync_every, 1
        for _ in range(10):         # checked steps, quick: to the one before the actions start
            run.step(cm, DT)
        self.assertEqual(tr.state[:, actors].tolist(), [[tr.NONE] * 2] * n)
        run.sync_every, calls = lazy_every, []
        with self.allow_running_distance(calls):
            checks, quiet = self.steps_without_sync(run, cm, 3)
        run._check()
        self.assertEqual((checks, quiet), (0, 3))
        self.assertEqual(calls.count(2), 3)         # the one allowed sync, once a lazy step
        self.assertEqual(tr.state[:, actors].tolist(), [[tr.ACTIVE] * 2] * n)

    def test_a_story_lane_change_syncs_only_until_it_settles(self):
        """A LaneChangeAction starts on the host: a lazy tick asks whether a slot starts it (one
        sync) until a check finds it settled (its event complete in every slot); then none."""
        import warnings

        from scensim_batch import compile as C, core
        from test_storyboard import NIGHT, case, event, lane_change, story, time_trigger
        p = case(story(event("lc", lane_change(), time_trigger(0.5))),
                 params='<ParameterDeclaration name="lc_t" parameterType="double" value="1"/>')
        text = p.read_text()
        i = text.index('<Private entityRef="lead">')
        p.write_text(text[:i] + text[i:].replace('laneId="34513"', 'laneId="34514"', 1))
        n = 2
        with torch.device("cuda"):
            c = C.compile_scenario(p, [{"values": {}}] * n, StraightWorld(), provides=NIGHT,
                                   device="cuda")
            c.y[:, c.index("ego")] = -7.0
            backend = PointMass(n)
        comp = ecu_batch.load_batch(AccelX, {}, {}, [1] * n, array_api="torch", device="cuda")
        run = core.BatchRun(c, StraightWorld(), backend, comp, route_length=2000.0,
                            device="cuda")
        run.reset()
        cm = {f: torch.as_tensor(v, device="cuda") for f, v in cmds(n, 0.0).items()}
        node = next(x for x in run.storyboard.host_nodes)
        per_tick = []
        seen = []

        def hook(msg, *a, **k):
            if "synchroniz" in str(msg):
                import traceback
                st = [f for f in traceback.extract_stack() if "scensim_batch/" in f.filename
                      and "test" not in f.filename]
                if any(f.filename.endswith("storyboard.py") for f in st):
                    seen.append(f"{st[-1].filename.split('/')[-1]}:{st[-1].lineno}")
        old = warnings.showwarning
        warnings.showwarning = hook
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("always")
                warnings.showwarning = hook
                for _ in range(80):        # 4 s: the change (0.5 s + 1 s) and its settling
                    lazy = run._ticks % run.sync_every != 0
                    seen.clear()
                    if lazy:
                        torch.cuda.set_sync_debug_mode("warn")
                    run.step(cm, DT)
                    torch.cuda.set_sync_debug_mode(0)
                    if lazy:
                        per_tick.append((id(node) in run.storyboard.settled, len(seen)))
        finally:
            warnings.showwarning = old
        self.assertIn(id(node), run.storyboard.settled)
        self.assertEqual(float(run.obs["y"][0, c.index("lead")]), 0.0)    # the change ran
        before = [k for s, k in per_tick if not s]
        after = [k for s, k in per_tick if s]
        self.assertTrue(before and after)
        # before it settles, a sync each time a lazy tick asks whether a slot starts it: twice
        # a tick (from its event's start and its own evaluation); the tick it starts, its
        # curve's on the host as well
        self.assertEqual(sorted(set(before))[0], 2, per_tick)
        self.assertEqual(sum(k > 2 for k in before), 1, per_tick)
        self.assertEqual(set(after), {0})        # none after

    def test_a_bad_actuation_is_raised_at_the_next_check(self):
        class Bad(AccelXBatch):
            k = 0

            def step_batch(self, c, s, dt):
                out = super().step_batch(c, s, dt)
                Bad.k += 1
                if Bad.k == 20:
                    out["brake"] = out["brake"] - 1.0
                return out

        class BadCls:
            batch = Bad

        run = self.run_of(BadCls, {})
        cm = {f: torch.as_tensor(v, device="cuda") for f, v in cmds(run.c.n, 1.0).items()}
        with self.assertRaisesRegex(Exception, "brake negative"):
            for k in range(64):
                run.step(cm, DT)
        self.assertEqual(run._ticks % run.sync_every, 0)   # raised at a check, not before
        self.assertGreater(k, 19)


def _paths(sb):
    from scensim_batch import agreement as A
    return A.element_paths(sb)



@unittest.skipIf("ecu_batch" not in globals(), "no torch, or no sim_vehicle_ecu")
class HeldCommand(unittest.TestCase):
    """A command held over steps (the same dict, as ScensimEnv holds one action over its
    decimation's substeps) is one message that ages (BatchRun.before_physics). Before, it stayed
    at age 0, a component that times its command out (roboracer_vesc then, the speed loop here,
    #132) read it as the message it had, and released the motor at its 0.5 s timeout under a
    steady command (094 P2: the MuSHR stalled at 0.33 m/s)."""

    def test_a_steady_held_command_keeps_the_component_driving_past_its_timeout(self):
        cls, car = _speed_loop()
        import numpy as np
        from scensim_batch import compile as C, core
        from sim_vehicle_ecu.signals import MOTOR_MODES
        n = 2
        c = C.compile_scenario(HERE.parent / "scripts" / "check_resident.xosc", [{}] * n,
                               StraightWorld())
        comp = ecu_batch.load_batch(cls, car, {}, list(range(n)))
        run = core.BatchRun(c, StraightWorld(), PointMass(n), comp)
        run.route_length = 1000.0
        run.reset()
        steps = round(1.0 / DT)                          # 1 s, twice the loop's timeout
        for _ in range(steps // 4):                      # a 4-substep env: 4 steps a message
            held = {"value": np.full(n, 3000.0), "servo": np.full(n, 0.6),
                    "motor": np.full(n, MOTOR_MODES.index("speed"), dtype=np.int64),
                    "age": np.zeros(n), "valid": np.ones(n, bool)}
            for _ in range(4):
                run.before_physics(held, DT)
                run.backend.advance(DT)
                run.after_physics(DT)
        torque = np.asarray(comp.torque)
        self.assertTrue((torque > 0.0).all(), torque)     # still driving: not timed out
        # one dict held for the whole second is one message: it times out, as a real VESC's
        run.reset()
        for _ in range(steps):
            run.before_physics(held, DT)
            run.backend.advance(DT)
            run.after_physics(DT)
        self.assertTrue((np.asarray(comp.torque) == 0.0).all())


@unittest.skipIf(not HAVE_ECU, "no torch or no sim_vehicle_ecu")
class SpeedLoopComponent(unittest.TestCase):
    """The stateful test component itself, on the CPU: numpy and torch give the same outputs
    bit for bit, its state is per car, a reset touches only the masked cars, and its host check
    raises what step_batch only flagged."""

    N = 3

    def make(self, api):
        cls, car = _speed_loop()
        return ecu_batch.load_batch(cls, car, {}, list(range(self.N)), array_api=api,
                                    device="cpu")

    def commands(self, xp, k, valid=(True, True, True)):
        from sim_vehicle_ecu.signals import MOTOR_MODES
        return {"value": xp.asarray([2000.0 + 100 * k, 3000.0, 1000.0 * (k % 3)], xp.float64),
                "servo": xp.asarray([0.6, 0.4 + 0.01 * k, 0.5], xp.float64),
                "motor": xp.asarray([MOTOR_MODES.index("speed")] * self.N, xp.int64),
                "age": xp.zeros(self.N, xp.float64),
                "valid": xp.asarray(list(valid), xp.bool)}

    def sensors(self, xp, k):
        w = [[10.0 + k, 10.0 + k, 9.0 + k, 9.0 + k], [5.0] * 4, [0.5 * k] * 4]
        return {"valid": xp.asarray([True] * self.N, xp.bool),
                "wheel_speeds": xp.asarray(w, xp.float64)}

    def out(self, comp, xp, k, **kw):
        return comp.step_batch(self.commands(xp, k, **kw), self.sensors(xp, k), DT)

    def test_numpy_and_torch_agree_bit_for_bit(self):
        a, b = self.make("numpy"), self.make("torch")
        for k in range(50):
            oa, ob = self.out(a, a.xp, k), self.out(b, b.xp, k)
            for key in ("drive", "brake", "tire_angle"):
                self.assertTrue((np.asarray(oa[key]) == ob[key].cpu().numpy()).all(), (k, key))

    def test_its_state_is_per_car_and_a_reset_is_masked(self):
        c = self.make("numpy")
        for k in range(20):
            self.out(c, c.xp, k, valid=(True, False, True))
        self.assertNotEqual(c.integral[0], 0.0)
        self.assertEqual(c.integral[1], 0.0)      # no command yet: its loop never ran
        self.assertNotEqual(c.integral[2], 0.0)
        c.reset_batch(np.array([True, False, False]))
        self.assertEqual(c.integral[0], 0.0)
        self.assertNotEqual(c.integral[2], 0.0)

    def test_a_bad_command_is_flagged_in_the_step_and_raised_at_the_check(self):
        c = self.make("numpy")
        cm = self.commands(c.xp, 0)
        cm["value"][1] = np.nan
        c.step_batch(cm, self.sensors(c.xp, 0), DT)     # tensors only: no raise here
        with self.assertRaisesRegex(RuntimeError, r"speed_loop: a non-finite command in car 1"):
            c.check()


if __name__ == "__main__":
    unittest.main()
