"""Issue 220: SSv2's out-of-range job in the batch (held until its seats check).

An entity an Init TeleportAction spawns goes through AddEntityAction (teleport_action.cpp
55-56), which arms activateOutOfRangeJob (add_entity_action.cpp 96): every POST_UPDATE, speed
in [-maxSpeed, maxSpeed] and acceleration in [-maxDeceleration, maxAcceleration] of its
Performance, jerk in its controller's [minJerk, maxJerk], each within 0.01 (entity_base.cpp
687-726); a violation is a SpecificationViolation, a junit Error (InternalError: the
interpreter's last handler)."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_blind import batch_run  # noqa: E402
from test_speed_profile_executor import DT, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

K219 = REPO / "scenarios" / "projects" / "k219_speed_dimension" / "scenarios" / "k219_speed_dimension.xosc"


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class OutOfRange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_a_jerk_past_max_jerk_ends_the_slot_as_an_error(self):
        """k219's tim with maxJerk 1.5 and its linear SpeedAction at rate 4: at 1 s it sets the
        acceleration to 4 and the planner clamps it to its Performance's 3 in the same update, a
        jerk of -20 m/s^3 in the status (dynamic_states): SSv2's out-of-range job throws at that
        POST_UPDATE, an InternalError; the batch ends the slot as an error naming it."""
        # tim's linear SpeedAction at rate 4: the constraint seats read its time 4 as before
        # issue 219's fix (k220's variants carry the same rewrite)
        lt = '<SpeedActionDynamics dynamicsShape="linear" value="4" dynamicsDimension="time" />'
        text = K219.read_text()
        self.assertEqual(text.count(lt), 1)
        text = text.replace(lt, lt.replace('"time"', '"rate"'))
        old = ('<ScenarioObject name="tim">', '<ObjectController><Controller name=""><Properties /></Controller></ObjectController>')
        head, rest = text.split(old[0], 1)
        rest = rest.replace(old[1], '<ObjectController><Controller name=""><Properties>'
                            '<Property name="maxJerk" value="1.5" />'
                            '<Property name="minJerk" value="-1.5" />'
                            '</Properties></Controller></ObjectController>', 1)
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "k219_jerk.xosc"
            x.write_text(head + old[0] + rest)
            _, run = batch_run(self.world, x)
            ended = None
            for _ in range(int(round(3.0 / DT))):
                run.step(cmds(1), DT)
                if run.storyboard.errors:
                    ended = float(run.ctx.t[0])
                    break
        self.assertIsNotNone(ended)
        self.assertLessEqual(ended, 1.0 + 2 * DT)
        msg = " ".join(str(v) for v in run.storyboard.errors.values())
        self.assertIn("tim", msg)
        self.assertIn("jerk", msg)


FORCING = HERE / "data" / "seats_k220_forcing.json"
K219_DIR = K219.parent


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheForcingSetAsSeats(unittest.TestCase):
    """Issue 220's forcing set ran on seats (data/seats_k220_forcing.json: each run's junit
    message and the frame it ended in). The batch ends each slot as an error on the same check,
    the same value and range, and the same frame: the jerk below minJerk -1.5 and the
    acceleration past the Performance when tim's SpeedAction starts, the jerk above maxJerk -1 at
    the first update."""

    @classmethod
    def setUpClass(cls):
        import json
        cls.fx = json.loads(FORCING.read_text())["runs"]
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def ended(self, name):
        _, run = batch_run(self.world, K219_DIR / f"{name}.xosc")
        if run.storyboard.errors:
            return float(run.ctx.t[0]), " ".join(map(str, run.storyboard.errors.values()))
        for _ in range(int(round(3.0 / DT))):
            run.step(cmds(1), DT)
            if run.storyboard.errors:
                return float(run.ctx.t[0]), " ".join(map(str, run.storyboard.errors.values()))
        return None, None

    def check(self, name):
        import math
        import re
        want = self.fx[name]
        t, msg = self.ended(name)
        self.assertIsNotNone(t, f"{name}: no error in 3 s")
        self.assertAlmostEqual(t, want["tick"], delta=DT / 2, msg=name)
        m = re.search(r"Entity: tim - current (\w+) \(which is ([^)]*)\) is out of range "
                      r"\(which is \[([^,]*), ([^\]]*)\]\)", msg)
        self.assertIsNotNone(m, msg)
        self.assertEqual(m.group(1), want["quantity"])
        self.assertAlmostEqual(float(m.group(2)), want["value"], delta=1e-6)
        for got, w in zip((m.group(3), m.group(4)), want["range"]):
            if w is None:          # SSv2 prints +/- the largest double; the batch +/- inf
                self.assertTrue(math.isinf(float(got)), msg)
            else:
                self.assertEqual(float(got), w)

    def test_min_jerk_at_tim_speeds_start(self):
        self.check("k220_tim_minjerk_m1p5")

    def test_max_jerk_at_the_first_update(self):
        self.check("k220_tim_maxjerk_m1")

    def test_a_stepped_speed_past_performance_fails_the_acceleration_check(self):
        self.check("k220_tim_maxspeed_4_step")


if __name__ == "__main__":
    unittest.main()
