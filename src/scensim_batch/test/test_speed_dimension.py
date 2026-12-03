"""A SpeedAction's dynamicsDimension in the batch executor (issue 219): the k219_speed_dimension
scenario compiled and run by BatchRun against its seats run (data/seats_k219_speed_dimension.json).

That seats run (2026-11-30T21-52-48_k219_speed_dimension_r0, SSv2 bacd9865) predates issue 219's
fix: SSv2 then read every dimension's value as an acceleration, `time` and `distance` falling
to `default: return {};`, LONGITUDINAL_ACCELERATION (dynamics_dimension.hpp 61-69). Our SSv2
fork (f8f3a1a4) maps `time` to TIME and refuses a non-step change over a distance. So only
`rat`, the rate control, is still held to the fixture; its `tim` and `dis` poses record the old
reading. `tim` is held to its rate equivalent in test_speed_dimension_fork, and `dis` moved to
k219_speed_distance, which is refused when compiled."""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import DT, run_sp, torch  # noqa: E402
from test_follow_trajectory import POSITION_TOL, YAW_TOL, town01_world, yaw_error  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

FIXTURE = HERE / "data" / "seats_k219_speed_dimension.json"
XOSC = (REPO / "scenarios" / "projects" / "k219_speed_dimension" / "scenarios"
        / "k219_speed_dimension.xosc")
DISTANCE = XOSC.with_name("k219_speed_distance.xosc")
REFUSAL = ("SpeedAction with dynamicsShape linear and dynamicsDimension distance is not "
           "supported: traffic_simulator has no speed change over a distance. Use "
           "dynamicsDimension rate or time.")
NAMES = ("rat",)          # the fixture's tim and dis ran on the old reading
STEPS = int(round(19.95 / DT))


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class K219SpeedDimensionInTheBatch(unittest.TestCase):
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
            type(self).ran = run_sp(self.world, xosc=XOSC, steps=STEPS)
        return type(self).ran

    def test_the_rate_control_every_frame(self):
        """The fixture's pose at t is the batch's observation of the step whose tick is t (as
        k23): rat (rate 1) within 5 cm and 0.01 rad."""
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

    def test_each_speed_action_completes_on_seats_tick(self):
        """completeState when the speed equals 5 to the epsilon, the batch's tick a step before
        the context log's stamp: rat 6.10 on seats."""
        from scensim_batch.storyboard import COMPLETE
        _, run, _ = run_sp(self.world, xosc=XOSC, steps=1)
        sb = run.storyboard
        acts = {n: sb.by_name("action", f"{n}_speed") for n in NAMES}
        seen = {}
        for _ in range(STEPS - 1):
            run.step(cmds(1), DT)
            for n, a in acts.items():
                if n not in seen and bool(sb.state[id(a)][0] == COMPLETE):
                    seen[n] = float(run.ctx.t[0])
        for n in NAMES:
            self.assertIn(n, seen)
            self.assertAlmostEqual(seen[n], self.fx["done"][n] - DT, delta=DT / 2, msg=n)


    def test_a_linear_change_over_a_distance_is_refused_when_compiled(self):
        """k219_speed_distance, an expected refusal: SSv2's SyntaxError text, naming the action."""
        from scensim_batch.compile import CompileError
        with self.assertRaises(CompileError) as e:
            run_sp(self.world, xosc=DISTANCE, steps=1)
        self.assertIn(REFUSAL, str(e.exception))
        self.assertIn("dis_speed", str(e.exception))


if __name__ == "__main__":
    unittest.main()
