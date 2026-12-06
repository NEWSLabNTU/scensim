"""Default vehicles that keep a planned route (roadmap 092 K2.3, AssignRouteAction part A): the
batch's RoutePlanner lookahead (scensim_batch.route_planner) gives the lanelets SSv2's
RoutePlanner drives a vehicle through, asked every frame (ssv2_ref.RoutePlannerRef,
route_planner.cpp), on Town01 with lanelet2's own routing. The batch asks only when it builds a
route (at reset, at a re-plan, at an action's start), so the lookahead must equal the per-frame
drive."""
import random
import unittest

import ssv2_ref
from test_follow_trajectory import town01_world

HORIZON = 300.0


class TheLookaheadIsThePerFrameDrive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)
        from scensim_batch import route_planner
        self.rp = route_planner

    def both(self, waypoints, pose, distance=600.0):
        ref = ssv2_ref.RoutePlannerRef()
        if waypoints:
            ref.set_waypoints(waypoints)
        want = ssv2_ref.drive_lanelets(self.world, ref, pose, distance)
        st = self.rp.RouteState()
        if waypoints:
            st.set_waypoints(waypoints)
        got = self.rp.lookahead(self.world, st, pose[0], pose[1], distance)
        n = min(len(want), len(got.ids))
        self.assertEqual(got.ids[:n], want[:n], (waypoints, pose))
        self.assertGreaterEqual(len(got.ids), len(want) - 1, (waypoints, pose))
        return got, want

    def test_no_waypoints_is_the_default_followers(self):
        lane = sorted(self.world.lanelets)[10]
        got, want = self.both([], (lane, 1.0))
        self.assertEqual(got.ids[:5], self.world.following(lane, 1e9)[:5])

    def test_i1s_lead_turns_where_lanelet2_turns(self):
        """i1's lead, the AcquirePosition case t1: lanelet2 goes 33476, 37233, 9379, where the
        straight-first followers go 33476, 37014, 8194."""
        got, want = self.both([(9379, 5.0)], (33476, 1.0))
        self.assertEqual(got.ids[:3], [33476, 37233, 9379])

    def test_random_waypoint_sets_on_town01(self):
        rng = random.Random(11)
        lanes = sorted(k for k, v in self.world.lanelets.items() if v.get("subtype") == "road")
        for _ in range(150):
            start = rng.choice(lanes)
            wps = [(rng.choice(lanes), rng.uniform(0.0, 5.0))
                   for _ in range(rng.choice([1, 1, 2, 3]))]
            self.both(wps, (start, rng.uniform(0.0, 0.5 * self.world.length(start))))

    def test_after_a_pop_the_old_route_is_kept_until_the_vehicle_leaves_it(self):
        """route_planner.cpp: updateRoute pops the front but keeps route_ while the vehicle's
        lanelet is on it, so the second leg is routed only from the first lanelet past the old
        route's end (its default follower)."""
        got, want = self.both([(37233, 1.0), (9379, 1.0)], (33476, 1.0))
        self.assertEqual(got.ids[:2], [33476, 37233])

    def test_a_waypoint_on_no_route_without_a_lane_change_leaves_the_defaults(self):
        """lane_path's [] (no route without a lane change): the defaults, and the waypoint is
        never popped unless the vehicle lands on its lanelet."""
        a = 33476
        far = [k for k in sorted(self.world.lanelets) if not self.world.lane_path(a, k)][:1]
        if not far:
            self.skipTest("every lanelet reachable from 33476")
        got, want = self.both([(far[0], 0.0)], (a, 1.0))
        self.assertEqual(got.ids[:3], self.world.following(a, 1e9)[:3])


class TheStateCarriesAcrossRebuilds(unittest.TestCase):
    """The batch rebuilds a vehicle's route every half route (150 m): the planner state at the
    lanelet it has reached is the lookahead's state there, so a rebuild continues the plan."""

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_a_rebuild_mid_route_continues_the_drive(self):
        from scensim_batch import route_planner as rp
        wps = [(37233, 1.0), (9379, 1.0)]
        st = rp.RouteState()
        st.set_waypoints(wps)
        whole = rp.lookahead(self.world, st, 33476, 1.0, 600.0)
        i = 2                                  # rebuild on the third lanelet, at its start
        st2 = whole.state_at(i)
        part = rp.lookahead(self.world, st2, whole.ids[i], 0.0, 400.0)
        n = min(len(part.ids), len(whole.ids) - i)
        self.assertEqual(part.ids[:n], whole.ids[i:i + n])


class TheRouteAhead(unittest.TestCase):
    """route_ahead(k, d, horizon): the lanelet ids of the vehicle's route from its lanelet, out
    to `horizon` metres along it (139's StopAtTrafficLight reads it)."""

    def test_it_is_the_chain_cut_at_the_horizon(self):
        from scensim_batch import route_planner as rp
        lengths = {1: 30.0, 2: 40.0, 3: 50.0, 4: 60.0}
        self.assertEqual(rp.cut(lambda k: lengths[k], [1, 2, 3, 4], 1, 10.0, 50.0), [1, 2])
        self.assertEqual(rp.cut(lambda k: lengths[k], [1, 2, 3, 4], 2, 0.0, 30.0), [2])
        self.assertEqual(rp.cut(lambda k: lengths[k], [1, 2, 3, 4], 2, 0.0, 41.0), [2, 3])
