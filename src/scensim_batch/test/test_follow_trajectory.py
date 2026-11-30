"""SSv2's FollowTrajectoryAction (092 K2.3) against SSv2 itself: a timed polyline for a car and an
untimed one for a pedestrian, recorded from a seats run (data/seats_k23_follow_trajectory.json,
scenarios/projects/k23_follow_trajectory). The port steps each entity from its start pose at the
action's start, one step per recorded frame, and must hold the recorded pose every frame and
finish on the frame SSv2 did."""
import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

FIXTURE = Path(__file__).resolve().parent / "data" / "seats_k23_follow_trajectory.json"

# The tolerance, fixed before the port (133, K2.3): every frame, the position within 5 cm and the
# yaw within 0.01 rad of SSv2's; the action complete on the same frame as SSv2's.
POSITION_TOL = 0.05
YAW_TOL = 0.01


def yaw_error(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class FollowTrajectoryAgainstSSv2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())

    def replay(self, name):
        from scensim_batch import follow_trajectory as fta
        fx = self.fx
        e = fx[name]
        action = fta.FollowTrajectory(
            kind=e["kind"], pose=e["start"], speed=e["speed"], vertices=e["vertices"],
            timing=e["timing"], constraints=e["constraints"], target_speed=e["target_speed"],
            start_time=fx["action_start"], step_time=fx["step_time"])
        worst_pos = worst_yaw = 0.0
        done_at = None
        for t, want in zip(fx["t"], e["poses"]):
            x, y, z, yaw = action.step(t)
            pos = math.dist((x, y, z), want[:3])
            self.assertLessEqual(pos, POSITION_TOL, f"{name} at t={t}: {pos:.3f} m off")
            self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"{name} yaw at t={t}")
            worst_pos = max(worst_pos, pos)
            worst_yaw = max(worst_yaw, yaw_error(yaw, want[3]))
            if done_at is None and action.done:
                done_at = t
        self.assertIsNotNone(done_at, f"{name} never completed")
        self.assertAlmostEqual(done_at, fx["done"][name], delta=fx["step_time"] / 2)
        return worst_pos, worst_yaw

    def test_a_timed_polyline_holds_ssv2s_car_every_frame(self):
        """Relative timing restarting at each timed vertex reached, the wait on the start vertex
        (its yaw then SSv2's 0), the jerk-limited legs and the stop on the final vertex."""
        self.replay("tracker")

    def test_an_untimed_polyline_holds_ssv2s_pedestrian_every_frame(self):
        """At the target speed of its SpeedAction, turning at each vertex, stopping on the last."""
        self.replay("walker")

    def test_the_fixture_covers_both_actions_to_completion(self):
        fx = self.fx
        self.assertEqual(fx["t"][0], fx["action_start"])
        self.assertGreater(fx["t"][-1], max(fx["done"].values()))
        for name in ("tracker", "walker"):
            self.assertEqual(len(fx[name]["poses"]), len(fx["t"]))
            last = fx[name]["vertices"][-1]
            self.assertLess(math.dist(fx[name]["poses"][-1][:2], last[:2]), 0.01, name)


if __name__ == "__main__":
    unittest.main()
