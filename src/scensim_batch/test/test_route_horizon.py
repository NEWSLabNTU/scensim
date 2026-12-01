"""A default vehicle that lane-follows past its route's length (092 K2.4 batch 1, 2026-12-01).

SSv2 has no horizon for lane following: each frame the route planner takes the lanelets
following the entity's current one (traffic_simulator route_planner.cpp 40-64; with no route,
lanelet_wrapper route.cpp 113-140 followingLanelets: the first "straight" next lanelet, else the
first next lanelet, to the horizon). The batch built each vehicle's route once, 300 m from its
Init pose, and held the vehicle at its end: town01_follow_to_goal's lead (4 m/s) froze at 75 s
while seats' drove on through two junctions. The fixture is that seats run's lead
(data/seats_town01_follow_to_goal_lead.json)."""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import DT, run_sp, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402

FIXTURE = HERE / "data" / "seats_town01_follow_to_goal_lead.json"
XOSC = REPO / "src" / "scensim_examples" / "scenarios" / "tutorial" / "town01_follow_to_goal.xosc"


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class PastTheRoutesLength(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def lead_errors(self, replan_s=None):
        """run_sp's lead against the fixture at every fixture step: [(error m, step)]."""
        from scensim_batch import npc
        steps = self.fx["steps"]
        old, npc.DefaultVehicles.replan_s = npc.DefaultVehicles.replan_s, replan_s
        try:
            c, _, frames = run_sp(self.world, xosc=XOSC, steps=steps[-1])
        finally:
            npc.DefaultVehicles.replan_s = old
        i = c.index("lead")
        want = dict(zip(steps, self.fx["poses"]))
        out = []
        for k, (_, obs) in enumerate(frames, start=1):
            if k in want:
                x, y = float(obs["x"][0, i]), float(obs["y"][0, i])
                out.append((math.hypot(x - want[k][0], y - want[k][1]), k))
        return out

    def test_the_lead_follows_seats_past_300_m_and_through_two_junctions(self):
        """The lead at 4 m/s, 120 s: 480 m, past the route's 300 m at 75 s (it froze there
        before), then a junction at (88, -326) onto the westbound road and one at (2, -326) onto
        the northbound. Within 8 cm of seats' lead at every 20th step: the junction curves carry
        the lanelet-joint excess (092 K2.4 follow-up: 3.9 cm on the first curve, 6.3 and 7.7 cm
        on the two after 300 m, the same with one 700 m route and no re-plan); the ego, held far
        behind, does not touch the lead. The 8 cm bound covers that excess and is not a limit of
        its own: it tightens to 5 cm when the per-lanelet spline lands."""
        errs = self.lead_errors()
        self.assertEqual(len(errs), len(self.fx["steps"]))
        worst = max(errs)
        self.assertLessEqual(worst[0], 0.08, f"step {worst[1]} (t {worst[1] * DT:.2f} s): "
                                             f"{worst[0]:.3f} m off")

    def test_a_re_plan_inside_a_junction_keeps_the_lanelet(self):
        """Re-planned every 5 m, so inside each junction's curve, where lanelets overlap: the
        pose is matched on the route's own lanelets (SSv2 canonicalizes against the route's), so
        the lead stays on its lanelet. Matched on any lanelet, it took the overlapping northbound
        turn at the first junction and was 228 m off by 75 s (measured, 2026-12-01). The
        joint excess moves with where the spline is cut: 10 cm here."""
        errs = self.lead_errors(replan_s=5.0)
        worst = max(errs)
        self.assertLessEqual(worst[0], 0.10, f"step {worst[1]}: {worst[0]:.3f} m off")


if __name__ == "__main__":
    unittest.main()
