"""RelativeClearanceCondition in the batch (roadmap 092 K2.3): SSv2's semantics on the lane graph,
every quirk named (relative_clearance_condition.cpp), the batch's per-pair rule held to the
scalar reference (ssv2_ref.clearance_blocks) on hand-built multi-lane maps, and the compile's
refusals by name. The seats acceptance is a separate fixture (K2.3's plan, section 4)."""
import math
import random
import unittest

try:
    import lanelet2  # noqa: F401
except ImportError:   # no pytest here: the Isaac lane runs these suites without it
    raise unittest.SkipTest("no python3 lanelet2")

import ssv2_ref  # noqa: E402
from test_lane_graph import lanes  # noqa: E402

from scensim_batch import storyboard as S  # noqa: E402

CAR = {"length": 4.5, "cx": 1.4}
WALKER = {"length": 0.6, "cx": 0.0}


def at(w, lane, s, offset=0.0, back=False, body=CAR):
    """An entity on `lane` at `s`, heading along it (or against it, `back`)."""
    x, y, h = w._pose(lane, s, offset)
    return {"x": x, "y": y, "yaw": h + (math.pi if back else 0.0), **body}


def both(w, trig, other, forward=50.0, backward=50.0, free_space=False, ranges=()):
    want = ssv2_ref.clearance_blocks(w, trig, other, forward, backward, free_space, list(ranges))
    got = S.clearance_blocks(w, trig, other, forward, backward, free_space, list(ranges))
    return want, got


class TheQuirks(unittest.TestCase):
    """Each of SSv2's behaviours the port keeps, against the reference and by value."""

    @classmethod
    def setUpClass(cls):
        cls.m, cls.g, cls.w, cls.ids = lanes(3, [30.0, 30.0, 30.0])

    def blocks(self, *a, **k):
        want, got = both(self.w, *a, **k)
        self.assertEqual(got, want)
        return got

    def test_ahead_within_distance_forward_blocks_beyond_it_does_not(self):
        a = self.ids[0][0]
        self.assertTrue(self.blocks(at(self.w, a, 5.0), at(self.w, a, 20.0), forward=20.0))
        self.assertFalse(self.blocks(at(self.w, a, 5.0), at(self.w, a, 28.0), forward=20.0))

    def test_behind_reads_distance_backward(self):
        a, b = self.ids[0][0], self.ids[0][1]
        self.assertTrue(self.blocks(at(self.w, b, 5.0), at(self.w, a, 20.0), backward=20.0))
        self.assertFalse(self.blocks(at(self.w, b, 5.0), at(self.w, a, 20.0), backward=10.0))

    def test_far_ahead_through_followers_is_lane_zero(self):
        a, c = self.ids[1][0], self.ids[1][2]
        self.assertTrue(self.blocks(at(self.w, a, 1.0), at(self.w, c, 20.0), forward=100.0,
                                    ranges=[(0, 0)]))

    def test_a_lane_to_the_left_counts_plus_one(self):
        a, left = self.ids[0][0], self.ids[1][1]
        self.assertTrue(self.blocks(at(self.w, a, 5.0), at(self.w, left, 5.0), forward=60.0,
                                    ranges=[(1, 1)]))
        self.assertFalse(self.blocks(at(self.w, a, 5.0), at(self.w, left, 5.0), forward=60.0,
                                     ranges=[(0, 0)]))
        self.assertTrue(self.blocks(at(self.w, a, 5.0), at(self.w, left, 5.0), forward=60.0,
                                    ranges=[(None, 2)]))

    def test_behind_with_a_lane_range_is_out_of_range(self):
        """countLaneChanges routes forward only: a target behind has no route, so lat is false
        and the target is clear, however close."""
        a, b = self.ids[0][0], self.ids[0][1]
        self.assertFalse(self.blocks(at(self.w, b, 2.0), at(self.w, a, 28.0), backward=50.0,
                                     ranges=[(0, 0)]))
        self.assertTrue(self.blocks(at(self.w, b, 2.0), at(self.w, a, 28.0), backward=50.0))

    def test_a_reversed_trigger_swaps_ahead_and_behind(self):
        a = self.ids[0][0]
        trig = at(self.w, a, 10.0, back=True)
        ahead_in_lane = at(self.w, a, 25.0)
        self.assertFalse(self.blocks(trig, ahead_in_lane, forward=50.0, backward=5.0))
        self.assertTrue(self.blocks(trig, ahead_in_lane, forward=5.0, backward=50.0))

    def test_free_space_takes_the_box_edges_off(self):
        a = self.ids[0][0]
        trig, other = at(self.w, a, 5.0), at(self.w, a, 15.0)
        # s = 10; the boxes' edges: |1.4 + 2.25| + |1.4 - 2.25| = 4.5
        self.assertFalse(self.blocks(trig, other, forward=6.0))
        self.assertTrue(self.blocks(trig, other, forward=6.0, free_space=True))

    def test_no_route_either_way_is_clear(self):
        m, g, w, ids = lanes(2, [30.0], dashed=False)
        want, got = both(w, at(w, ids[0][0], 5.0), at(w, ids[1][0], 5.0), forward=1e9,
                         backward=1e9)
        self.assertEqual(got, want)
        self.assertFalse(got)

    def test_an_entity_not_added_is_clear(self):
        a = self.ids[0][0]
        self.assertFalse(self.blocks(at(self.w, a, 5.0), None, forward=1e9, backward=1e9))

    def test_off_the_map_is_clear(self):
        a = self.ids[0][0]
        far = {"x": 1e4, "y": 1e4, "yaw": 0.0, **CAR}
        self.assertFalse(self.blocks(at(self.w, a, 5.0), far, forward=1e9, backward=1e9))
        self.assertFalse(self.blocks(far, at(self.w, a, 5.0), forward=1e9, backward=1e9))


class TheBatchRuleIsTheReference(unittest.TestCase):
    def test_on_random_pairs_of_a_three_lane_road(self):
        m, g, w, ids = lanes(3, [30.0, 30.0, 30.0])
        every = [i for row in ids for i in row]
        rng = random.Random(7)
        ranges = [(), [(0, 0)], [(-1, 1)], [(None, 0)], [(1, None)], [(2, 2), (-2, -2)]]
        for _ in range(600):
            trig = at(w, rng.choice(every), rng.uniform(0.0, 29.0), rng.uniform(-0.5, 0.5),
                      back=rng.random() < 0.2, body=rng.choice([CAR, WALKER]))
            other = at(w, rng.choice(every), rng.uniform(0.0, 29.0), rng.uniform(-0.5, 0.5),
                       back=rng.random() < 0.2, body=rng.choice([CAR, WALKER]))
            kw = dict(forward=rng.choice([0.0, 5.0, 20.0, 60.0]),
                      backward=rng.choice([0.0, 5.0, 20.0, 60.0]),
                      free_space=rng.random() < 0.5, ranges=rng.choice(ranges))
            want, got = both(w, trig, other, **kw)
            self.assertEqual(got, want, (trig, other, kw))


def _clearance(entity_refs="", ranges="", forward="20", backward="0", free_space="false"):
    refs = "".join(f'<EntityRef entityRef="{r}"/>' for r in entity_refs.split() if r)
    rr = "".join(f'<RelativeLaneRange from="{a}" to="{b}"/>' for a, b in
                 (x.split(":") for x in ranges.split() if x))
    return ('<StartTrigger><ConditionGroup><Condition name="clear" delay="0" '
            'conditionEdge="none"><ByEntityCondition><TriggeringEntities '
            'triggeringEntitiesRule="any"><EntityRef entityRef="ego"/></TriggeringEntities>'
            f'<EntityCondition><RelativeClearanceCondition distanceForward="{forward}" '
            f'distanceBackward="{backward}" freeSpace="{free_space}" oppositeLanes="false">'
            f'{rr}{refs}</RelativeClearanceCondition></EntityCondition></ByEntityCondition>'
            '</Condition></ConditionGroup></StartTrigger>')


class TheCompile(unittest.TestCase):
    def test_the_row_is_implemented_not_pending(self):
        from scensim_sampler import subset
        self.assertIn("RelativeClearanceCondition", S.IMPLEMENTED)
        self.assertNotIn("RelativeClearanceCondition", subset.EXECUTOR_PENDING)

    def test_a_world_without_the_lane_graph_is_refused_by_name(self):
        from test_storyboard import NIGHT, StraightWorld, case, event, speed, story

        from scensim_batch import compile as C
        p = case(story(event("e", speed(5.0, "linear", "rate", "1"), _clearance())))
        with self.assertRaisesRegex(C.CompileError, "RelativeClearanceCondition.*lane graph"):
            C.compile_scenario(p, [{"values": {}}], StraightWorld(), provides=NIGHT)

    def test_a_map_with_road_shoulders_is_refused_by_name(self):
        """Our export's graph is lanelet2 Germany/Vehicle; SSv2 routes on
        VEHICLE_WITH_ROAD_SHOULDER. They agree on maps without shoulders (Town01)."""
        m, g, w, ids = lanes(2, [30.0])
        w.lanelets[ids[1][0]]["subtype"] = "road_shoulder"
        with self.assertRaisesRegex(ValueError, "road_shoulder"):
            S.check_clearance_world(w, "here")
        m, g, w, ids = lanes(2, [30.0])
        S.check_clearance_world(w, "here")   # no shoulders: fine
