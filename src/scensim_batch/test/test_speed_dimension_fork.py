"""A SpeedAction's dynamicsDimension in the batch after issue 219's fix in our SSv2 fork
(scenario_simulator_v2 f8f3a1a4): `time` is the change's duration and `distance` is refused.

The fork maps DynamicsDimension `time` to speed_change::Constraint::Type::TIME. On an absolute
target (continuous) a linear change over a time is EntityBase's constant-acceleration change at
(target - speed) / time, the speed taken when the action starts (requestSpeedChangeWithTime-
Constraint's LINEAR branch); a time at most machine epsilon is a step. A non-step SpeedAction
over a distance is a SyntaxError when the scenario is read; a step over a distance is a step.
These run on temporary copies of k219_speed_dimension (tim's dynamics replaced) and of
k219_speed_distance (dis's)."""
import re
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import DT, run_sp, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402

K219 = (REPO / "scenarios" / "projects" / "k219_speed_dimension" / "scenarios"
        / "k219_speed_dimension.xosc")
DISTANCE = K219.with_name("k219_speed_distance.xosc")
STEPS = int(round(8.0 / DT))
REFUSAL = "traffic_simulator has no speed change over a distance"


def variant(tmp, base=K219, **dynamics):
    """`base` with `<name>_speed`'s SpeedActionDynamics replaced: name=(shape, dimension, value)."""
    text = base.read_text()
    for name, (shape, dim, value) in dynamics.items():
        pat = re.compile(r'(<Action name="%s_speed">.*?)<SpeedActionDynamics [^>]*/>' % name,
                         re.S)
        new = (f'<SpeedActionDynamics dynamicsShape="{shape}" value="{value}" '
               f'dynamicsDimension="{dim}" />')
        text, k = pat.subn(lambda m: m.group(1) + new, text, count=1)
        assert k == 1, name
    x = Path(tmp) / ("k219_" + "_".join(f"{n}_{s}_{d}_{v}" for n, (s, d, v)
                                        in dynamics.items()) + ".xosc")
    x.write_text(text)
    return x


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheForksSpeedDimension(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def speeds(self, x, name):
        c, _, frames = run_sp(self.world, xosc=x, steps=STEPS)
        i = c.index(name)
        return [(float(t[0]), float(obs["x"][0, i]), float(obs["y"][0, i]),
                 float(obs["v"][0, i])) for t, obs in frames]

    def test_a_linear_change_over_a_time_is_its_rate_from_the_start(self):
        """tim, at rest, linear to 5 m/s over 4 s: the same every frame as linear at 1.25 m/s^2."""
        with tempfile.TemporaryDirectory() as tmp:
            over_time = self.speeds(variant(tmp, tim=("linear", "time", 4)), "tim")
            at_rate = self.speeds(variant(tmp, tim=("linear", "rate", 1.25)), "tim")
        self.assertEqual(over_time, at_rate)
        v = {round(t / DT): s for t, _, _, s in over_time}
        self.assertLess(v[round(3.0 / DT)], 5.0)     # still accelerating 2 s in

    def test_a_linear_change_over_no_time_is_a_step(self):
        with tempfile.TemporaryDirectory() as tmp:
            over_none = self.speeds(variant(tmp, tim=("linear", "time", 0)), "tim")
            step = self.speeds(variant(tmp, tim=("step", "time", 0)), "tim")
        self.assertEqual(over_none, step)

    def test_a_linear_change_over_a_distance_is_refused(self):
        from scensim_batch.compile import CompileError
        for shape in ("linear", "cubic"):
            with tempfile.TemporaryDirectory() as tmp, self.subTest(shape=shape):
                x = variant(tmp, DISTANCE, dis=(shape, "distance", 1))
                with self.assertRaises(CompileError) as e:
                    run_sp(self.world, xosc=x, steps=1)
                self.assertIn(REFUSAL, str(e.exception))
                self.assertIn("dis_speed", str(e.exception))

    def test_a_step_over_a_distance_is_a_step(self):
        with tempfile.TemporaryDirectory() as tmp:
            over_distance = self.speeds(variant(tmp, DISTANCE, dis=("step", "distance", 1)), "dis")
            step = self.speeds(variant(tmp, DISTANCE, dis=("step", "time", 0)), "dis")
        self.assertEqual(over_distance, step)


if __name__ == "__main__":
    unittest.main()
