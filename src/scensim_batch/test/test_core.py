"""The batch's step (092 K2.2) on a kinematic stand-in for the engine: the ego through a
vectorised component, SSv2's default vehicles reacting to it, per-slot resets, and a LoopBatch
refused."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))

try:
    import numpy as np
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:   # no torch, or the sim_vehicle_ecu submodule absent
    torch = None

CASES = HERE.parents[1] / "scensim_sampler" / "examples" / "cases"
DT = 0.05
RADIUS, MASS = 0.35, 1800.0


class StraightWorld:
    def lane_pose(self, lanes, s, offset):
        y = torch.tensor([3.5 * (int(l) - 34513) for l in lanes], dtype=torch.float64)
        return s, y + offset, torch.zeros_like(s)

    def route(self, x, y, yaw, length, points):
        k = torch.linspace(0, length, points, dtype=torch.float64)
        px = x[..., None] + k * torch.cos(yaw)[..., None]
        py = y[..., None] + k * torch.sin(yaw)[..., None]
        return torch.stack([px, py], -1)

    def speed_limit(self, x, y):
        return 30.0

    # the map queries a lane change makes (storyboard.LaneChangeAction): lanelet 34513 + k is
    # the lane at y = 3.5 k, its s the x; its centreline sampled every metre, so SSv2's spline
    # tangent there is (1, 0)
    def lanelet_pose(self, x, y, yaw):
        k = round(y / 3.5)
        return 34513 + k, x, y - 3.5 * k

    def along_lanelet(self, lane, s, distance):
        return lane, s + distance

    def can_change_lane(self, frm, to):
        return True

    def adjacent_lane(self, lane, direction, shift):
        return lane + shift if direction == "left" else lane - shift

    def collision_s(self, lane, p0, p1):
        yl = 3.5 * (lane - 34513)
        a, b = p0[1] - yl, p1[1] - yl
        if a * b > 0 or a == b:
            return None
        f = a / (a - b)
        return p0[0] + f * (p1[0] - p0[0])

    def tangent(self, lane, s):
        return 1.0, 0.0


class PointMass:
    """The engine's stand-in: a point mass along its heading, wheels at one radius."""

    def __init__(self, n):
        z = torch.zeros(n, dtype=torch.float64)
        self.x, self.y, self.yaw, self.v, self.ax = z.clone(), z.clone(), z.clone(), z.clone(), z.clone()
        self.force = z.clone()

    def reset(self, mask, x, y, yaw, speed):
        for name, val in (("x", x), ("y", y), ("yaw", yaw), ("v", speed)):
            setattr(self, name, torch.where(mask, val, getattr(self, name)))
        self.ax = torch.where(mask, torch.zeros_like(self.ax), self.ax)

    def apply(self, act, velocity=None, gear=None):
        drive = torch.as_tensor(act["drive"]).sum(-1)
        brake = torch.as_tensor(act["brake"]).sum(-1)
        self.force = (drive - brake * torch.sign(self.v)) / RADIUS

    def advance(self, dt):
        self.ax = self.force / MASS
        self.v = torch.clamp(self.v + self.ax * dt, min=0.0)
        self.x = self.x + self.v * torch.cos(self.yaw) * dt
        self.y = self.y + self.v * torch.sin(self.yaw) * dt

    def state(self):
        w = (self.v / RADIUS)[:, None].expand(-1, 4)
        z = torch.zeros_like(self.v)
        return {"x": self.x, "y": self.y, "yaw": self.yaw, "v": self.v, "yaw_rate": z,
                "accel_x": self.ax, "accel_y": z, "wheel_speeds": w}


class AccelBatch:
    """A vectorised autoware component: the requested acceleration as rear-wheel torque."""
    commands = "autoware"
    truth = ()

    def __init__(self, vehicle, params, seeds):
        self.n = len(seeds)
        self.resets = np.zeros(self.n, int)

    def reset_batch(self, mask):
        self.resets += np.asarray(mask, int)

    def step_batch(self, c, s, dt):
        a = np.where(c["valid"], c["acceleration"], 0.0)
        torque = a * MASS * RADIUS
        drive = np.zeros((self.n, 4))
        brake = np.zeros((self.n, 4))
        drive[:, 2] = drive[:, 3] = np.where(torque > 0, torque / 2, 0.0)
        brake[:, 2] = brake[:, 3] = np.where(torque < 0, -torque / 2, 0.0)
        return {"drive": drive, "brake": brake, "tire_angle": np.zeros(self.n)}


class Accel:   # what load_batch resolves: a class declaring its batch
    batch = AccelBatch


def cmds(n, accel):
    reqs = np.full(n, accel, dtype=float)
    return {"acceleration": reqs, "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.zeros(n, dtype=np.int64), "valid": np.ones(n, bool)}


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Core(unittest.TestCase):
    def run_of(self, recs):
        from scensim_batch import compile as C, core
        c = C.compile_scenario(CASES / "cs2_lead_brakes_wet_night.xosc", recs, StraightWorld(),
                               provides=("world knob illumination=night",))
        comp = ecu_batch.load_batch(Accel, {}, {}, [7] * len(recs))
        return c, core.BatchRun(c, StraightWorld(), PointMass(c.n), comp)

    def test_the_lead_drives_its_init_speed_and_the_ego_its_component(self):
        # the onset beyond the run: the storyboard's brake never fires (test_storyboard has it)
        recs = [{"values": {"ego_speed": 20.0, "lead_speed": 22.0, "onset_s": 5000.0}},
                {"values": {"ego_speed": 10.0, "onset_s": 5000.0}}]
        c, run = self.run_of(recs)
        c.y[:, c.index("ego")] = 3.5   # the next lane: the point mass would drive through the lead
        run.route_length = 1000.0
        run.reset()
        for _ in range(40):   # 2 s
            obs = run.step(cmds(2, 1.0), DT)
        ego, lead = c.index("ego"), c.index("lead")
        # the ego: +1 m/s^2 from its Init speed (the component's first step has no reading)
        self.assertAlmostEqual(obs["v"][0, ego].item(), 22.0, delta=0.06)
        self.assertAlmostEqual(obs["v"][1, ego].item(), 12.0, delta=0.06)
        # the lead: no Init SpeedAction, so SSv2's default behaviour from rest towards the
        # speed limit (30), jerk-limited
        self.assertTrue(math.isnan(run.vehicles.target[0, 0].item()))
        v2 = obs["v"][0, lead].item()
        self.assertGreater(v2, 0.0)
        for _ in range(360):   # to 20 s
            obs = run.step(cmds(2, 0.0), DT)
        self.assertAlmostEqual(obs["v"][0, lead].item(), 30.0, delta=0.02)

    def test_the_controller_max_speed_is_not_made_on_the_host_each_lazy_step(self):
        """#283: a lazy step resets a finished speed job's constraints to the controller's
        (_post_update -> _reset_constraints), and _controller_constraint built max_speed with
        torch.tensor from a Python list each time: on a device a host-to-device copy, a sync
        between checks (seen on GPU 0 in test_device's signals run). The column is made once;
        no lazy step calls torch.tensor from there, and the run's values are unchanged."""
        from unittest import mock

        from scensim_batch import core
        recs = [{"values": {"ego_speed": 10.0, "onset_s": 5000.0}}] * 2
        c, _ = self.run_of(recs)
        run = core.BatchRun(c, StraightWorld(), PointMass(c.n),
                            ecu_batch.load_batch(Accel, {}, {}, [7] * c.n), sync_every=16)
        run.route_length = 1000.0
        run.reset()
        real, made, called = torch.tensor, [], []
        inner = run._controller_constraint

        def tensor(*a, **k):
            if sys._getframe(1).f_code.co_name == "_controller_constraint":
                made.append(run._ticks)
            return real(*a, **k)

        def constraint(k, like):
            called.append((run._ticks, k))
            return inner(k, like)
        run._controller_constraint = constraint
        with mock.patch.object(core.torch, "tensor", tensor):
            for _ in range(40):
                run.step(cmds(2, 0.0), DT)
        lazy = [t for t, k in called if k == "max_speed" and t % run.sync_every != 0]
        self.assertGreater(len(lazy), 20)
        self.assertEqual(made, [])

    def test_a_lead_reacts_to_an_ego_stopped_ahead_of_it(self):
        recs = [{"values": {"ego_speed": 0.0}}]
        from scensim_batch import compile as C, core
        c = C.compile_scenario(CASES / "cs2_lead_brakes_wet_night.xosc", recs, StraightWorld(),
                               provides=("world knob illumination=night",))
        c.x[0, c.index("ego")] = 90.0     # the ego, stopped 54 m ahead of the lead
        run = core.BatchRun(c, StraightWorld(), PointMass(1), ecu_batch.load_batch(Accel, {}, {}, [1]))
        run.reset()
        for _ in range(400):
            obs = run.step(cmds(1, 0.0), DT)
        lead = c.index("lead")
        self.assertLess(obs["v"][0, lead].item(), 0.05)
        self.assertLess(obs["x"][0, lead].item() + 4.7 / 2, 90.0 - 4.7 / 2)

    def test_ssv2s_vehicles_see_the_ego_two_steps_back(self):
        """092 K2.4: SSv2's update in tick k reads the ego read back that tick, w(k-1), and its
        poses reach the world at k+1, so a default vehicle at frame f reacted to the ego at
        f-2; the observation's ego is current."""
        recs = [{"values": {"ego_speed": 0.0}}]
        from scensim_batch import compile as C, core
        c = C.compile_scenario(CASES / "cs2_lead_brakes_wet_night.xosc", recs, StraightWorld(),
                               provides=("world knob illumination=night",))
        run = core.BatchRun(c, StraightWorld(), PointMass(1), ecu_batch.load_batch(Accel, {}, {}, [1]))
        run.reset()
        e = run.ego
        seen, step = [], run.vehicles.step
        run.vehicles.step = lambda dt, others: (seen.append((others["x"][0, 0].item(),
                                                             others["v"][0, 0].item())),
                                                step(dt, others))[1]
        xs = [run.obs["x"][0, e].item()]
        vs = [run.obs["v"][0, e].item()]
        for _ in range(4):
            obs = run.step(cmds(1, 2.0), DT)
            xs.append(obs["x"][0, e].item())
            vs.append(obs["v"][0, e].item())
        self.assertNotEqual(xs[2], xs[1])                   # the ego moved
        self.assertEqual([p[0] for p in seen], [xs[0], xs[0], xs[1], xs[2]])
        self.assertEqual([p[1] for p in seen], [vs[0], vs[0], vs[1], vs[2]])

    def test_a_masked_reset_touches_only_its_slots(self):
        c, run = self.run_of([{"values": {}}, {"values": {}}])
        run.reset()
        for _ in range(20):
            run.step(cmds(2, 2.0), DT)
        lead = c.index("lead")
        before = run.vehicles.s[1, 0].item()
        run.reset(torch.tensor([True, False]))
        self.assertEqual(run.vehicles.s[0, 0].item(), 0.0)
        self.assertEqual(run.vehicles.s[1, 0].item(), before)
        self.assertEqual(run.backend.v[0].item(), 22.0)
        self.assertEqual(run.vehicles.v[0, 0].item(), 0.0)
        self.assertGreater(run.backend.v[1].item(), 22.0)
        self.assertEqual(run.component.resets.tolist(), [2, 1])
        _ = lead

    def test_an_ego_preroll_moves_the_ego_only(self):
        """092 K2.4: the pre-roll steps the ego through commands before the scenario's time;
        SSv2's vehicles stay at their spawn, the clock at its start, and only a reset of
        every slot takes one."""
        c, run = self.run_of([{"values": {}}, {"values": {}}])
        v0 = None

        def preroll(r):
            nonlocal v0
            v0 = r.backend.v.clone()
            for _ in range(10):
                r.before_physics(cmds(2, 2.0), DT)
                r.backend.advance(DT)

        run.reset(preroll=preroll)
        self.assertTrue(bool((run.backend.v > v0).all()))       # the ego moved
        self.assertEqual(run.vehicles.s[:, 0].tolist(), [0.0, 0.0])  # SSv2's lead did not
        self.assertEqual(run.clock.tolist(), [run.a0, run.a0])
        self.assertTrue(bool((run.obs["ego"]["v"] == run.backend.v).all()))  # observed after it
        with self.assertRaisesRegex(ValueError, "a reset of every slot only"):
            run.reset(torch.tensor([True, False]), preroll=preroll)

    def test_the_storyboard_sees_the_ego_two_steps_late(self):
        """092 K2.4: seats tick k evaluates the storyboard first, on the ego the tick before
        read back, which is the world two frames before the one tick k makes (API::updateFrame:
        evaluate, then the readback, then UpdateFrame). Seats' follow_to_goal: the ego's ssv2
        pose first within 3 m at S + 1262, its exit at tick 1263. A reset seeds both steps
        with its pose; the observation is current."""
        c, run = self.run_of([{"values": {}}])
        run.reset()
        e = run.ego
        x0 = run.obs["x"][:, e].clone()
        run.step(cmds(1, 2.0), DT)
        x1 = run.obs["x"][:, e].clone()
        self.assertTrue(bool((x1 != x0).all()))
        self.assertEqual(run.ctx.col("x", e).tolist(), x0.tolist())   # the reset, seeded
        run.step(cmds(1, 2.0), DT)
        x2 = run.obs["x"][:, e].clone()
        self.assertTrue(bool((x2 != x1).all()))
        self.assertEqual(run.ctx.col("x", e).tolist(), x0.tolist())   # step 0
        run.step(cmds(1, 2.0), DT)
        self.assertEqual(run.ctx.col("x", e).tolist(), x1.tolist())   # step 1

    def test_a_masked_reset_reseeds_only_its_slots_storyboard_ego(self):
        c, run = self.run_of([{"values": {}}, {"values": {}}])
        run.reset()
        e = run.ego
        for _ in range(3):
            run.step(cmds(2, 2.0), DT)
        before = run.seen_before["x"].clone()
        run.reset(torch.tensor([True, False]))
        self.assertEqual(run.seen_before["x"][1].item(), before[1].item())
        self.assertEqual(run.seen_before["x"][0].item(), run.obs["x"][0, e].item())
        self.assertEqual(run.seen["x"][0].item(), run.obs["x"][0, e].item())

    def test_a_reset_does_not_evaluate_the_storyboard(self):
        """SSv2's first evaluation is a step after startNpcLogic: the reset does none."""
        c, run = self.run_of([{"values": {}}])
        if run.storyboard is None:
            self.skipTest("no storyboard")
        calls = []
        tick = run.storyboard.tick
        run.storyboard.tick = lambda ctx: (calls.append(1), tick(ctx))[1]
        run.reset()
        self.assertEqual(calls, [])
        run.step(cmds(1, 2.0), DT)
        self.assertEqual(calls, [1])

    def test_a_loop_batch_is_refused(self):
        from scensim_batch import compile as C, core

        class Scalar:
            commands, truth = "autoware", ()

            def __init__(self, *a):
                pass

            def reset(self):
                pass

            def step(self, *a):
                pass

        c = C.compile_scenario(CASES / "cs2_lead_brakes_wet_night.xosc", [{"values": {}}],
                               StraightWorld(), provides=("world knob illumination=night",))
        loop = ecu_batch.load_batch(Scalar, {}, {}, [1])
        with self.assertRaisesRegex(ecu_batch.BatchError, "has no batched form"):
            core.BatchRun(c, StraightWorld(), PointMass(1), loop)
        run = core.BatchRun(c, StraightWorld(), PointMass(1), loop, allow_loop=True)
        self.assertTrue(run.looped)


if __name__ == "__main__":
    unittest.main()
_ = math


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class RequestMotion(unittest.TestCase):
    def test_the_requests_velocity_and_gear_reach_the_sticky_release(self):
        """As aib's Vehicle.apply derives them: without them the release holds a car whose
        request is to stop (K2.2's env smoke: every ego braked to rest)."""
        from scensim_batch.core import request_motion
        v, g = request_motion("autoware", cmds(2, 1.0) | {"velocity": np.array([20.0, 0.0]),
                                                           "gear": np.array([2, 20])})
        self.assertEqual((v.tolist(), g.tolist()), ([20.0, 0.0], [2, 20]))
        v, g = request_motion("ackermann", {"speed": np.array([-2.0, 3.0]),
                                            "age": np.array([0.0, np.inf])})
        self.assertEqual((v.tolist(), g.tolist()), ([-2.0, 0.0], [20, 2]))
        v, g = request_motion("vesc", {"value": np.array([1.0])})
        self.assertEqual((v.tolist(), g.tolist()), ([0.0], [2]))
