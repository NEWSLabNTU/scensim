"""SpeedProfileAction in the batch executor (092 K2.3): the k23_speed_profile scenario compiled and
run by BatchRun against its seats run (data/seats_k23_speed_profile.json): every frame at the
scalar ports' tolerance, each entry's switch on SSv2's tick, and pos's stall as SSv2 has it.

SSv2 advances an entry when the entity's speed equals the entry's target to DBL_EPSILON
(openscenario_interpreter functional/equal_to.hpp 42-54, speed_profile_action.cpp 120-140), so a
switch happens only where the speed change clamps onto the target, and SSv2's arithmetic decides
it to the last bit: pos's -2 entry (a time, so a LINEAR ramp at (target - v) / time, not
continuous) lands 2.22e-15 off -2; the change's job ends within the planner's 0.01
(longitudinal_speed_planning.cpp 136-141, entity_base.cpp 459-495), target_speed_ is released
and FollowLane drives pos to the route's speed limit (follow_lane_action.cpp 162-163); the
profile never leaves that entry. The batch reproduces it in float64, op for op."""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import POSITION_TOL, YAW_TOL, town01_world, yaw_error  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

FIXTURE = HERE / "data" / "seats_k23_speed_profile.json"
XOSC = REPO / "scenarios" / "projects" / "k23_speed_profile" / "scenarios" / "k23_speed_profile.xosc"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}
DT = 0.05
START_FRAMES = 19          # as k23: SSv2's scenario time counts from npc_logic_started
EGO = {"x": 305.0, "y": -133.5, "yaw": 0.0, "vx_map": 0.0, "vy_map": 0.0}   # 155 m clear
NAMES = ("pos", "fol", "rel")


def run_sp(world, xosc=XOSC, n=1, steps=None):
    """Compile `xosc` and run it (default: the fixture's 30 s) with the ego held at its start;
    returns (compiled, run, frames): frames[j] = (ctx.t, obs) after step j."""
    from scensim_batch import compile as C, core, playback
    c = C.compile_scenario(xosc, [{}] * n, world, catalogs=CATALOGS)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO], n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    run.reset()
    frames = []
    for _ in range(steps or int(round(30.0 / DT))):
        obs = run.step(cmds(n), DT)
        frames.append((run.ctx.t.clone(), {k: obs[k].clone() for k in ("x", "y", "yaw", "v")}))
    return c, run, frames


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class K23SpeedProfileInTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())
        cls.world, cls.why = town01_world()
        cls.ran = None

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def ran_once(self):
        if type(self).ran is None:
            type(self).ran = run_sp(self.world)
        return type(self).ran

    def test_every_vehicle_holds_seats_every_frame(self):
        """The fixture's pose at t is the batch's observation of the step whose tick is t (as
        k23): position and yaw every frame, the reverses included."""
        c, _, frames = self.ran_once()
        at = {round(float(t[0]) / DT): obs for t, obs in frames}
        for name in NAMES:
            i = c.index(name)
            for t, want in zip(self.fx["t"], self.fx[name]["poses"]):
                obs = at[round(t / DT)]
                x, y, yaw = (float(obs[k][0, i]) for k in ("x", "y", "yaw"))
                pos = math.hypot(x - want[0], y - want[1])
                self.assertLessEqual(pos, POSITION_TOL, f"{name} at t={t}: {pos:.3f} m off")
                self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"{name} yaw at t={t}")

    def test_pos_runs_ssv2s_arithmetic_bit_for_bit_into_its_stall(self):
        """SSv2's speed read at t[k+1] is the speed of the update at t[k], the batch's v at t[k]:
        equal to the bit from the start through the -2 entry's last hold (call 154), where SSv2
        is 2.22e-15 off -2 and no switch happens."""
        c, _, frames = self.ran_once()
        i = c.index("pos")
        at = {round(float(t[0]) / DT): obs for t, obs in frames}
        speeds = self.fx["pos"]["speeds"]
        for k in range(0, 154):
            t = self.fx["t"][k]
            v = float(at[round(t / DT)]["v"][0, i])
            self.assertEqual(v, speeds[k + 1], f"pos v at t={t}: {v!r}, SSv2 {speeds[k + 1]!r}")
        self.assertEqual(speeds[154], -1.9999999999999978)
        self.assertNotEqual(speeds[154], -2.0)

    def test_each_entry_switches_on_ssv2s_tick(self):
        """An entry's next is applied in the call whose speed equals its target: pos 2.75 only
        (it never leaves -2), fol 4.45, 8.85, 12.00, rel 13.75, 14.95, the debug run's calls as
        the context log stamps them, a tick after the evaluation (k23's finding): the batch's
        tick is each less a step."""
        _, run, _ = run_sp(self.world, steps=1)
        sb = run.storyboard
        acts = {n: sb.by_name("action", f"{n}_speed_profile").action for n in NAMES}
        seen = {n: [] for n in NAMES}
        last = {n: int(acts[n].entry[0, 0]) for n in NAMES}
        for _ in range(int(round(30.0 / DT)) - 1):
            run.step(cmds(1), DT)
            for n, a in acts.items():
                e = int(a.entry[0, 0])
                if e != last[n]:
                    seen[n].append(round(float(run.ctx.t[0]), 2))
                    last[n] = e
        for n in NAMES:
            want = self.fx[n]["switches"]
            self.assertEqual(len(seen[n]), len(want), f"{n}: {seen[n]} against {want}")
            for got, w in zip(seen[n], want):
                self.assertAlmostEqual(got, w - DT, delta=DT / 2, msg=f"{n}: {seen[n]} against {want}")
        self.assertEqual(int(acts["pos"].entry[0, 0]), 1)          # still on -2 at the end

    def test_each_profile_completes_on_seats_tick_and_pos_never(self):
        """completeState in the call that passes the last entry (accomplished, as its switch),
        the batch's tick a step before the context log's stamp, as the switches: fol 12.00 and
        rel 14.95 on seats; pos never."""
        from scensim_batch.storyboard import COMPLETE
        _, run, _ = run_sp(self.world, steps=1)
        sb = run.storyboard
        acts = {n: sb.by_name("action", f"{n}_speed_profile") for n in NAMES}
        seen = {}
        for _ in range(int(round(30.0 / DT)) - 1):
            run.step(cmds(1), DT)
            for n, a in acts.items():
                if n not in seen and bool(sb.state[id(a)][0] == COMPLETE):
                    seen[n] = float(run.ctx.t[0])
        self.assertNotIn("pos", seen)
        for n in ("fol", "rel"):
            self.assertIn(n, seen)
            self.assertAlmostEqual(seen[n], self.fx["done"][n] - DT, delta=DT / 2, msg=n)
        self.assertEqual(run.storyboard.errors, {})


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class SpeedProfileIsNoLongerPending(unittest.TestCase):
    def test_the_checker_lets_a_speed_profile_through(self):
        from scensim_sampler import subset
        self.assertNotIn("SpeedProfileAction", subset.EXECUTOR_PENDING)


if __name__ == "__main__":
    unittest.main()
