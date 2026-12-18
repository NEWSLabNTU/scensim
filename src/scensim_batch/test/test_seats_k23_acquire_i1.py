"""092 K2.3, issue 298: AcquirePositionAction on a default vehicle, the batch against a seats run.

The fixture (data/seats_k23_acquire_i1.json) is the seats run of project k23_acquire_i1 of
2026-12-19: CARLA 0.9.16, Town01, carla_basic ego, 901 frames from S = 19. It holds the ego's
states (played back here, as `agreement_run.py --ego-from-truth` plays them), the lead's SSv2 poses
and speeds at seats frames S + k, and the seats storyboard steps the checks use. Seats frame
S + k pairs with batch step k.

The checks are the predictions fixed before that run (expected-k23-acquire-i1.md, sha256 13f9188c)
that passed: P2 (position), P4 (no stop at the goal), P5 (timing) and P6 (outcome). P1 (the
lanelets of the turn) and P3 (the storyboard steps) failed as written and are on issue 298, not
here.
"""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch  # noqa: F401
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import town01_world  # noqa: E402

FIXTURE = HERE / "data" / "seats_k23_acquire_i1.json"
PROJECT = REPO / "scenarios" / "projects" / "k23_acquire_i1"
XOSC = PROJECT / "scenarios" / "k23_acquire_i1.xosc"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class K23AcquireI1AgainstSeats(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())
        cls.world, cls.why = town01_world()
        cls.res = cls.replay() if cls.world is not None else None

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    @classmethod
    def replay(cls):
        """BatchRun of the scenario on the seats ego's states: the lead's (x, y, v) at batch steps
        0 .. steps (step 0 the reset), the first step each watched event ran or completed, and
        the outcome when the storyboard ended."""
        from scensim_batch import compile as C, core
        from scensim_batch.playback import NoComponent, TruthPlayback
        from scensim_batch.storyboard import COMPLETE, RUNNING
        fx = cls.fx
        c = C.compile_scenario(XOSC, [{}], cls.world, ego="truth", project=str(PROJECT),
                               catalogs=CATALOGS)
        run = core.BatchRun(c, cls.world, TruthPlayback(fx["ego_states"]),
                            ecu_batch.load_batch(NoComponent, {}, {}, [0]), allow_loop=True,
                            start_frames=fx["S"], step_time=fx["step_time"])
        run.reset()
        i = c.index("lead")
        sb = run.storyboard
        events = {n: sb.by_name("event", n) for n in ("lead_go", "lead_at_goal", "touched")}
        lead = [tuple(float(run.obs[q][0, i]) for q in ("x", "y", "v"))]
        first = {}
        cmd = {"valid": [True], "acceleration": [0.0], "velocity": [0.0], "gear": [2],
               "tire_angle": [0.0]}
        outcome, end = "running", None
        for k in range(1, fx["steps"] + 5):
            obs = run.step(cmd, fx["step_time"])
            lead.append(tuple(float(obs[q][0, i]) for q in ("x", "y", "v")))
            for n, node in events.items():
                st = int(sb.state[id(node)][0])
                if st in (RUNNING, COMPLETE) and (n, "start") not in first:
                    first[(n, "start")] = k
                if st == COMPLETE and (n, "complete") not in first:
                    first[(n, "complete")] = k
            outcome = run.outcome()[0]
            if outcome != "running":
                end = k
                break
        return {"lead": lead, "first": first, "outcome": outcome, "end": end,
                "errors": dict(sb.errors)}

    def test_p2_the_leads_position_agrees_with_seats(self):
        """At most 0.05 m in every paired frame; at most 0.01 m while held (before lead_go)."""
        poses, lead = self.fx["lead"]["poses"], self.res["lead"]
        n = min(len(poses), len(lead))
        err = [math.hypot(lead[k][0] - poses[k][0], lead[k][1] - poses[k][1]) for k in range(n)]
        go = self.fx["storyboard"]["lead_go_running"]
        self.assertEqual(n, self.fx["steps"])
        self.assertLessEqual(max(err), 0.05)
        self.assertLessEqual(max(err[:go]), 0.01)

    def test_p4_the_lead_does_not_stop_at_the_goal(self):
        """For 100 frames from lead_at_goal, the lead keeps at least 7.9 m/s on both sides."""
        g_seats = self.fx["storyboard"]["lead_at_goal_complete"]
        g_batch = self.res["first"][("lead_at_goal", "start")]
        seats_v = self.fx["lead"]["speed"][g_seats:g_seats + 100]
        batch_v = [v for _, _, v in self.res["lead"][g_batch:g_batch + 100]]
        self.assertEqual((len(seats_v), len(batch_v)), (100, 100))
        self.assertGreaterEqual(min(seats_v), 7.9)
        self.assertGreaterEqual(min(batch_v), 7.9)

    def test_p5_seats_reaches_the_goal_between_28_and_40_s(self):
        """The fixture's own timing: seats' lead_at_goal at scenario time 28 to 40 s."""
        t = self.fx["storyboard"]["lead_at_goal_complete"] * self.fx["step_time"]
        self.assertTrue(28.0 <= t <= 40.0, t)

    def test_p6_success_at_time_up_and_no_touch(self):
        """The batch ends in success at time_up, as seats did, and touched never starts."""
        self.assertEqual(self.res["outcome"], "success")
        self.assertEqual(self.res["end"], self.fx["storyboard"]["time_up_running"])
        self.assertNotIn(("touched", "start"), self.res["first"])
        self.assertIsNone(self.fx["storyboard"]["touched_running"])
        self.assertEqual(self.res["errors"], {})


if __name__ == "__main__":
    unittest.main()
