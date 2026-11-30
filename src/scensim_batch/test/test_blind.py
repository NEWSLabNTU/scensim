"""isBlind in the batch (092, batch-executor.md section 12).

The interpreter sets `see_around = not isBlind` (simulator_core.hpp 369): a blind vehicle follows
its lane and reads no other entity (follow_lane_action.cpp 101; FollowFrontEntity, Yield and the
StopAt* nodes fail their preconditions)."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import CATALOGS, DT, START_FRAMES, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

REAR = REPO / "src" / "scensim_examples" / "scenarios" / "basic" / "town01_rear_contact.xosc"
# town01_rear_contact's ego start, held there (TruthPlayback): npc_rear starts 25 m behind it
EGO = {"x": 190.8, "y": -130.1, "yaw": 3.14159, "vx_map": 0.0, "vy_map": 0.0}


def batch_run(world, xosc, n=1):
    from scensim_batch import compile as C, core, playback
    from sim_vehicle_ecu import batch as ecu_batch
    c = C.compile_scenario(xosc, [{}] * n, world, catalogs=CATALOGS)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO] * n, n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    run.reset()
    return c, run


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Blind(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_rear_contact_compiles_with_npc_rear_blind(self):
        """npc_rear's controller sets isBlind only (the minJerk and maxJerk in the file are the
        ego's Autoware controller's)."""
        c, run = batch_run(self.world, REAR)
        i = c.index("npc_rear")
        e = c.entities[i]
        self.assertEqual(e.role, "default")
        d = run.defaults.index(i)
        self.assertFalse(bool(run.vehicles.see_around[0, d]))

    def test_a_blind_vehicle_closes_on_the_ego_without_slowing(self):
        """npc_rear steps to 8 m/s at 2 s and, blind, keeps it until it touches the held ego
        (its CollisionCondition starts npc_brake); seeing, it would stop behind it."""
        c, run = batch_run(self.world, REAR)
        d = run.defaults.index(c.index("npc_rear"))
        brake = run.storyboard.by_name("event", "npc_brake")
        from scensim_batch.storyboard import RUNNING, COMPLETE
        speeds = []
        hit = None
        for _ in range(int(round(10.0 / DT))):
            run.step(cmds(1), DT)
            st = run.storyboard.state[id(brake)][0]
            if hit is None and bool((st == RUNNING) | (st == COMPLETE)):
                hit = float(run.ctx.t[0])
                break
            if float(run.ctx.t[0]) > 2.2:
                speeds.append(float(run.vehicles.v[0, d]))
        self.assertIsNotNone(hit, "npc_rear never touched the held ego")
        self.assertTrue(speeds and min(speeds) >= 8.0 - 1e-9, min(speeds or [math.nan]))


if __name__ == "__main__":
    unittest.main()
