"""A SpeedAction's dynamicsDimension in the batch executor (issue 219): the k219_speed_dimension
scenario compiled and run by BatchRun against its seats run (data/seats_k219_speed_dimension.json).

SSv2 hands a SpeedAction's dynamics to the entity as a speed_change::Constraint whose type comes
from DynamicsDimension (openscenario_interpreter syntax/transition_dynamics.hpp 47-52):
`rate` maps to LONGITUDINAL_ACCELERATION and `time` and `distance` fall to `default: return {};`
(dynamics_dimension.hpp 61-69), the enum's first member, LONGITUDINAL_ACCELERATION too
(traffic_simulator data_type/speed_change.hpp 36-41). So every dimension's value is an
acceleration: tim's "over 4 s" is 4 m/s^2 (the limit clamped to its Performance 3), dis's "over
1 m" is 1 m/s^2. Seats shows it (issue 219's scoring: both within 0.001 cm of that reading)."""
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
NAMES = ("tim", "dis", "rat")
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

    def test_every_dimension_is_an_acceleration_every_frame(self):
        """The fixture's pose at t is the batch's observation of the step whose tick is t (as
        k23): tim (time 4), dis (distance 1) and rat (rate 1) each within 5 cm and 0.01 rad."""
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
        the context log's stamp: tim 2.75, dis and rat 6.10 on seats."""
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


if __name__ == "__main__":
    unittest.main()
