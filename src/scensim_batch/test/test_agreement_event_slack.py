"""#74: a threshold event one step apart on seats and batch, accepted only when the entity's
speeds on the two sides agree within EVENT_SPEED_TOL at both steps; the row's verdict, which
also holds each model entity's trajectory to MODEL_POSE_TOL. Every row names both."""
import sys
import unittest
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_launch" / "scripts"))   # gap_geometry

from scensim_batch import agreement as A   # noqa: E402


def speeds(n, at=None):
    """[v for k in 0..n-1]: 1.0 everywhere, `at` {k: v} overriding."""
    out = [1.0] * n
    for k, v in (at or {}).items():
        out[k] = v
    return out


SEATS = {"car": [(0, "follow"), (5, "stopped")]}
LATE = {"car": [(0, "follow"), (6, "stopped")]}


class EventSlack(unittest.TestCase):
    def test_the_tolerances_are_the_ruled_values(self):
        self.assertEqual(A.EVENT_SPEED_TOL, 0.01)
        self.assertEqual(A.MODEL_POSE_TOL, 0.05)
        self.assertEqual(A.THRESHOLD_EVENTS, {"stopped"})

    def test_a_stop_one_step_late_agrees_when_the_speeds_agree_at_both_steps(self):
        s = {"car": speeds(10, {5: 0.0608, 6: 0.0461})}
        b = {"car": speeds(10, {5: 0.0666, 6: 0.0515})}
        d = A.decisions_agree(SEATS, LATE, s, b)["car"]
        self.assertTrue(d["agree"])
        self.assertEqual(d["event_speed_tol"], 0.01)
        self.assertEqual(len(d["step_slack"]), 1)
        sl = d["step_slack"][0]
        self.assertEqual((sl["event"], sl["seats"], sl["batch"]), ("stopped", 5, 6))
        self.assertAlmostEqual(sl["speed_gap"], 0.0058, places=4)

    def test_the_same_steps_agree_with_no_slack_named(self):
        d = A.decisions_agree(SEATS, SEATS, {"car": speeds(10)}, {"car": speeds(10)})["car"]
        self.assertTrue(d["agree"])
        self.assertEqual(d["step_slack"], [])
        self.assertEqual(d["event_speed_tol"], 0.01)

    def test_a_speed_gap_over_the_tolerance_at_either_step_disagrees(self):
        s = {"car": speeds(10, {5: 0.06, 6: 0.04})}
        for b in ({"car": speeds(10, {5: 0.075, 6: 0.045})},     # 0.015 at the seats step
                  {"car": speeds(10, {5: 0.065, 6: 0.055})}):    # 0.015 at the batch step
            d = A.decisions_agree(SEATS, LATE, s, b)["car"]
            self.assertFalse(d["agree"])
            self.assertEqual(d["step_slack"], [])

    def test_two_steps_apart_disagrees(self):
        d = A.decisions_agree(SEATS, {"car": [(0, "follow"), (7, "stopped")]},
                              {"car": speeds(10)}, {"car": speeds(10)})["car"]
        self.assertFalse(d["agree"])

    def test_an_event_not_decided_by_a_threshold_gets_no_slack(self):
        d = A.decisions_agree({"car": [(0, "follow")]}, {"car": [(1, "follow")]},
                              {"car": speeds(10)}, {"car": speeds(10)})["car"]
        self.assertFalse(d["agree"])

    def test_without_speeds_a_step_apart_disagrees(self):
        self.assertFalse(A.decisions_agree(SEATS, LATE)["car"]["agree"])
        s = {"car": speeds(10, {6: None})}
        self.assertFalse(A.decisions_agree(SEATS, LATE, s, {"car": speeds(10)})["car"]["agree"])

    def test_other_events_must_still_match(self):
        d = A.decisions_agree(SEATS, {"car": [(0, "free"), (6, "stopped")]},
                              {"car": speeds(10)}, {"car": speeds(10)})["car"]
        self.assertFalse(d["agree"])


def sides(model_offset):
    """A BEFORE-shaped pair: the model's stop one step late, speeds within the tolerance, and
    the model `model_offset` m off; the ego played back exactly."""
    n = 8
    seats = {"poses": {"ego": [(k, 0, 0) for k in range(n)],
                       "car": [(10 + k, 0, 0) for k in range(n)]},
             "steps": {}, "outcome": "success", "decisions": SEATS,
             "speeds": {"car": speeds(n, {5: 0.06, 6: 0.045})}}
    batch = {"poses": {"ego": [(k, 0, 0) for k in range(n)],
                       "car": [(10 + k, model_offset, 0) for k in range(n)]},
             "steps": {}, "outcome": "success", "decisions": LATE,
             "speeds": {"car": speeds(n, {5: 0.065, 6: 0.05})}, "models": ["car"]}
    return seats, batch


class RowVerdict(unittest.TestCase):
    def test_a_model_off_by_more_than_the_pose_tolerance_fails_the_row(self):
        seats, batch = sides(0.4)
        row = A.compare(seats, batch)
        self.assertTrue(row["outcome"]["agree"])
        self.assertTrue(row["decisions"]["car"]["agree"])       # the slack took the stop
        self.assertFalse(row["agree"])
        self.assertEqual(row["model_pose_tol"], 0.05)

    def test_within_both_tolerances_the_row_agrees(self):
        seats, batch = sides(0.0365)
        row = A.compare(seats, batch)
        self.assertTrue(row["agree"])
        self.assertEqual(len(row["decisions"]["car"]["step_slack"]), 1)

    def test_the_ego_is_not_held_to_the_model_tolerance(self):
        seats, batch = sides(0.0)
        batch["poses"]["ego"] = [(k, 0.3, 0) for k in range(8)]
        self.assertTrue(A.compare(seats, batch)["agree"])

    def test_a_decision_that_disagrees_fails_the_row(self):
        seats, batch = sides(0.0)
        batch["speeds"]["car"][5] = 0.09
        row = A.compare(seats, batch)
        self.assertFalse(row["decisions"]["car"]["agree"])
        self.assertFalse(row["agree"])

    def test_an_outcome_that_disagrees_fails_the_row(self):
        seats, batch = sides(0.0)
        batch["outcome"] = "failure"
        self.assertFalse(A.compare(seats, batch)["agree"])


@dataclass
class V:
    velocity: object


@dataclass
class Fr:
    frame: int
    entities: dict


@dataclass
class Tr:
    frames: list


class Speeds(unittest.TestCase):
    def test_seats_speeds_are_planar_from_the_truth_from_frame_S(self):
        tr = Tr([Fr(10 + i, {"car": V((3.0 * i, 4.0 * i, 9.0))}) for i in range(5)])
        self.assertEqual(A.seats_speeds(tr, 2, 3, ["car"]), {"car": [10.0, 15.0, 20.0]})

    def test_a_missing_frame_or_velocity_is_none(self):
        tr = Tr([Fr(10, {"car": V(None)}), Fr(11, {})])
        self.assertEqual(A.seats_speeds(tr, 0, 3, ["car"]), {"car": [None, None, None]})

    def test_the_batch_recorder_keeps_each_entitys_speed(self):
        from types import SimpleNamespace as NS
        sys.path.insert(0, str(HERE.parents[1] / "scensim"))
        try:
            import numpy as np
            import scensim.behaviour  # noqa: F401
        except ImportError as e:
            self.skipTest(f"numpy or scensim.behaviour is not importable here ({e})")
        run = NS(c=NS(entities=[NS(name="ego", role="ego", model=None),
                                NS(name="car", role="model", model=None)]), storyboard=None)
        rec = A.BatchRecorder(run)
        z = np.zeros((1, 2))
        for v in (2.0, -0.5):
            rec.record({"x": z, "y": z, "yaw": z, "v": np.array([[1.0, v]])})
        self.assertEqual(rec.speeds["car"], [2.0, 0.5])
        self.assertEqual(rec.speeds["ego"], [1.0, 1.0])


if __name__ == "__main__":
    unittest.main()
