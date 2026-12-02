"""A RelativeDistanceCondition with freespace="true" in the entity's coordinate system (092
K2.4's refusals: town01_pedestrian and first_drive's pedestrian_crossing), as SSv2 computes it.

SSv2 (scenario_simulator_v2 bacd9865): relative_distance_condition.cpp 75-86, 96-107 and
109-117 take |x|, |y| or hypot(x, y, z) of makeNativeBoundingBoxRelativeWorldPosition
(simulator_core.hpp 251-265), which is traffic_simulator::pose::boundingBoxRelativePose
(traffic_simulator src/utils/pose.cpp 263-281): the two boxes' closest points
(math::geometry::getClosestPoses, common/math/geometry src/bounding_box.cpp 58-99), each
relative to the triggering entity's pose, the first less the second. getClosestPoses runs only
when the boxes are disjoint (else nullopt, so a NaN pose and a false condition): every vertex
of one box projected onto every edge of the other (pointToSegmentProjection, 101-119), the
triggering box's edges first, the first strict minimum kept. The boxes' corners are
front-left, rear-left, rear-right, front-right, closed (getPointsFromBbox 129-157,
toBoostPolygon 220-229)."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import CATALOGS, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402


def pose(x, y, yaw=0.0):
    t = lambda v: torch.tensor([v], dtype=torch.float64)    # noqa: E731
    return t(x), t(y), t(yaw)


def offset(a, box_a, b, box_b):
    """(x, y) of b's closest point relative to a's, in a's frame, SSv2's way: one slot."""
    from scensim_batch import storyboard as S
    (ax, ay, ah), (bx, by, bh) = a, b
    pa = S.ssv2_box(ax, ay, ah, *box_a)
    pb = S.ssv2_box(bx, by, bh, *box_b)
    lon, lat = S.freespace_offset(pa, pb, ah)
    return float(lon[0]), float(lat[0])


UNIT = (1.0, 1.0, 0.0, 0.0)           # length, width, centre x, centre y


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class ClosestPointsAsSSv2(unittest.TestCase):
    def test_ssv2s_own_case_two_unit_boxes_diagonal(self):
        """common/math/geometry test_bounding_box.cpp 140-165: (0, 0) and (5, 5), unit boxes;
        the closest points are (4.5, 4.5) and (0.5, 0.5), the first the other box's."""
        self.assertEqual(offset(pose(0, 0), UNIT, pose(5, 5), UNIT), (4.0, 4.0))
        self.assertEqual(offset(pose(5, 5), UNIT, pose(0, 0), UNIT), (-4.0, -4.0))

    def test_ssv2s_own_case_almost_touching(self):
        """test_bounding_box.cpp 167-187: a unit box and a 1 x 10 one at (1.1, 0); 0.1 apart.
        The first minimum is the second pass's: the unit box's front-left corner (0.5, 0.5) on
        the long box's rear edge at (0.6, 0.5); the front-right corner ties and is not kept.
        The expected value is SSv2's arithmetic written out in its operation order, not the
        batch's output: transformPoint (transform.cpp 65-82) rotates, row by row m00*x + m01*y
        + m02*z, then adds the position; pointToSegmentProjection (bounding_box.cpp 101-119)
        adds v * (c1 / c2) to the segment's start; boundingBoxRelativePose (pose.cpp 263-281)
        takes each point relative to the triggering pose (getRelativePose: less its position,
        through its inverse rotation, here the identity), then the first less the second."""
        lon, lat = offset(pose(0, 0), UNIT, pose(1.1, 0), (1.0, 10.0, 0.0, 0.0))
        # the unit box's front-left corner (0.5, 0.5, up 0.0), pose (0, 0), yaw 0
        first_x = (1.0 * 0.5 + 0.0 * 0.5 + 0.0 * 0.0) + 0.0
        # the long box's rear-left (-0.5, 5.0) to rear-right (-0.5, -5.0), pose (1.1, 0), yaw 0
        a_x = (1.0 * -0.5 + 0.0 * 5.0 + 0.0 * 0.0) + 1.1
        b_x = (1.0 * -0.5 + 0.0 * -5.0 + 0.0 * 0.0) + 1.1
        a_y = (0.0 * -0.5 + 1.0 * 5.0 + 0.0 * 0.0) + 0.0
        b_y = (0.0 * -0.5 + 1.0 * -5.0 + 0.0 * 0.0) + 0.0
        v_x, v_y = b_x - a_x, b_y - a_y
        w_x, w_y = first_x - a_x, 0.5 - a_y
        c1 = w_x * v_x + w_y * v_y
        c2 = v_x * v_x + v_y * v_y
        second_x = a_x + v_x * (c1 / c2)
        want = (first_x - 0.0) - (second_x - 0.0)
        self.assertEqual(want, -0.10000000000000009)    # not 0.5 - 0.6
        self.assertEqual(lon, want)
        self.assertEqual(lat, 0.0)

    def test_overlapping_boxes_have_no_distance(self):
        """test_bounding_box.cpp 189-197: not disjoint, so no closest points: NaN."""
        lon, lat = offset(pose(0, 0), UNIT, pose(0.6, 0.6), UNIT)
        self.assertTrue(math.isnan(lon) and math.isnan(lat))

    def test_touching_boxes_are_not_disjoint(self):
        """boost::geometry::disjoint is false for boxes that share an edge: NaN, not 0."""
        lon, lat = offset(pose(0, 0), UNIT, pose(1.0, 0), UNIT)
        self.assertTrue(math.isnan(lon) and math.isnan(lat))

    def test_in_the_triggering_entitys_frame(self):
        """The triggering box turned a quarter: the other, 5 m north, is 4 m ahead and abreast."""
        lon, lat = offset(pose(0, 0, math.pi / 2), UNIT, pose(0, 5), UNIT)
        self.assertAlmostEqual(lon, 4.0, delta=1e-12)
        self.assertAlmostEqual(lat, 0.0, delta=1e-12)

    def test_the_box_centre_offset_moves_the_box(self):
        """BoundingBox/Center.x 1.5 (a car's rear-axle origin): the front edge 1.5 m further."""
        lon, _ = offset(pose(0, 0), (1.0, 1.0, 1.5, 0.0), pose(5, 0), UNIT)
        self.assertEqual(abs(lon), 2.5)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheRefusedScenariosCompile(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_town01_pedestrian_has_no_freespace_refusal(self):
        from scensim_batch import compile as C
        xosc = REPO / "src" / "scensim_examples" / "scenarios" / "basic" / "town01_pedestrian.xosc"
        try:
            C.compile_scenario(str(xosc), [{}], self.world, catalogs=CATALOGS)
        except C.CompileError as e:
            self.assertNotIn("freespace", str(e))


SEATS = HERE / "data" / "seats_town01_pedestrian_freespace.json"


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheSeatsRunsFlips(unittest.TestCase):
    """town01_pedestrian replayed with the seats ego (host 118, 2026-12-01; agreement_run's
    --ego-from-truth set-up, data/seats_town01_pedestrian_freespace.json): each freespace
    condition's truth value flips at the batch's tick a step before SSv2's context stamp (K2.3:
    a context line carries the evaluation a step earlier; issue 224: the evaluation pairs the
    ego's read-back a step before the walker, as the replay does). The walker's lateral flip at
    13.10 was about 1 s early until issue 225's fix (the walker's stale status time). The one at
    78.50 is still one step late: SSv2's value there clears 0.3 by 2.7 mm (0.302745), and the
    batch's walker sits about 3 mm behind SSv2's on that leg, 225's open residual on legs 2 and
    3; it stays an expected failure until that residual is found."""

    flips = None

    @classmethod
    def setUpClass(cls):
        import json
        cls.fx = json.loads(SEATS.read_text())
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def batch_flips(self):
        if type(self).flips is not None:
            return type(self).flips
        from scensim_batch import compile as C, core
        from scensim_batch.playback import NoComponent, TruthPlayback
        from sim_vehicle_ecu import batch as ecu_batch
        fx = self.fx
        xosc = REPO / "src" / "scensim_examples" / "scenarios" / "basic" / "town01_pedestrian.xosc"
        c = C.compile_scenario(str(xosc), [{}], self.world, catalogs=CATALOGS)
        states = [dict(zip(("x", "y", "yaw", "vx_map", "vy_map"), e)) for e in fx["ego"]]
        run = core.BatchRun(c, self.world, TruthPlayback(states),
                            ecu_batch.load_batch(NoComponent, {}, {}, [0]), allow_loop=True,
                            start_frames=fx["S"], step_time=fx["step_time"])
        run.reset()
        names = {"pedestrian_in_ego_path": "lateral",
                 "ego_within_1m_of_pedestrian_ahead": "longitudinal"}
        conds = {names[x.name]: x for x in run.storyboard.conditions() if x.name in names}
        cmd = {"valid": [True], "acceleration": [0.0], "velocity": [0.0], "gear": [2],
               "tire_angle": [0.0]}
        out, last = {k: [] for k in conds}, {k: False for k in conds}
        for _ in range(len(fx["ego"]) - 1):
            run.step(cmd, fx["step_time"])
            t = round(float(run.ctx.t[0]), 2)
            for k, x in conds.items():
                v = bool(x.current[0])
                if v != last[k]:
                    out[k].append(t)
                    last[k] = v
            if run.outcome()[0] != "running":
                break
        type(self).flips = out
        return out

    def want(self, kind, walker):
        bad = set(self.fx["walker_affected"].get(kind, []))
        return [round(t - self.fx["step_time"], 2) for t in self.fx["flips"][kind]
                if (t in bad) == walker]

    def test_the_longitudinal_flips_a_step_before_ssv2s_stamps(self):
        got = self.batch_flips()["longitudinal"]
        self.assertEqual(got, self.want("longitudinal", walker=False))

    def test_the_lateral_flip_the_walker_agrees_on(self):
        got = self.batch_flips()["lateral"]
        for t in self.want("lateral", walker=False):
            self.assertIn(t, got)

    def walker_flip(self, stamp):
        """A flip on the walker's lateral position, a step before SSv2's stamp."""
        assert stamp in self.fx["walker_affected"]["lateral"]
        self.assertIn(round(stamp - self.fx["step_time"], 2), self.batch_flips()["lateral"])

    def test_the_lateral_flip_at_13_10_after_issue_225(self):
        self.walker_flip(13.1)

    def test_the_lateral_flip_at_78_50_moves_a_step_on_the_fork(self):
        """The seats run's 78.50 stamp came from upstream SSv2, whose walker led the fork's by
        3.03 mm there (issue 225: the upstream size_t wrap; our fork clamps, b0fc6569). The
        condition evaluated offline on the seats ego and the fork's walker
        (data/ssv2_fork_225_pedestrian_after_clamp.json), with the pairing that reproduces the
        seats run's stamps from its own walker (13.10, 78.50), puts the fork's stamp at 78.55:
        the batch flips a step before it, at 78.50, and no longer at 78.45."""
        flips = self.batch_flips()["lateral"]
        self.assertIn(78.5, flips)
        self.assertNotIn(78.45, flips)


if __name__ == "__main__":
    unittest.main()
