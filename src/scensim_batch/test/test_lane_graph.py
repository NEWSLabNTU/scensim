"""The lane graph SSv2's RelativeClearanceCondition reads (roadmap 092 K2.3): a route with lane
changes, the lane changes along it, and the longitudinal distance between two lane poses, on
LaneletWorld, held to lanelet2's own router on hand-built maps.

SSv2 routes with getRoute(from, to, routing cost 0, allow_lane_change) on a graph built with
lanelet2's default costs (lanelet_wrapper.hpp:85-103; RoutingCost.h:122-124): cost 0 is
RoutingCostDistance(laneChangeCost 10 m), a following step costing (length(from) +
length(to)) / 2. countLaneChanges is lane_change.cpp:75-102; longitudinalDistance
distance.cpp:67-136."""
import itertools
import math
import unittest

try:
    import lanelet2
except ImportError:   # no pytest here: the Isaac lane runs these suites without it
    raise unittest.SkipTest("no python3 lanelet2")

from lanelet2.core import Lanelet, LaneletMap, LineString3d, Point3d, getId  # noqa: E402

from scensim_batch import map_export  # noqa: E402
from scensim_batch.world_lanelet import LaneletWorld  # noqa: E402

W = 3.5   # lane width (m)


def lanes(n_lanes, lengths, dashed=True):
    """`n_lanes` parallel lanes heading +x, lane 0 at y = 0 and lane k at y = k W, each cut into
    segments of `lengths`; bounds between lanes are dashed (a lane change is allowed). Returns
    (lanelet2 map, its routing graph, LaneletWorld, ids[lane][segment])."""
    xs = [0.0]
    for L in lengths:
        xs.append(xs[-1] + L)
    # one point per x per boundary, shared by the segments and lanes that meet there
    pts = {(b, i): Point3d(getId(), x, (b - 0.5) * W, 0.0)
           for b in range(n_lanes + 1) for i, x in enumerate(xs)}
    m = LaneletMap()
    ids = [[None] * len(lengths) for _ in range(n_lanes)]
    bounds = {}
    for b in range(n_lanes + 1):
        inner = dashed and 0 < b < n_lanes
        for i in range(len(lengths)):
            bounds[b, i] = LineString3d(getId(), [pts[b, i], pts[b, i + 1]],
                                        {"type": "line_thin",
                                         "subtype": "dashed" if inner else "solid"})
    for k in range(n_lanes):
        for i in range(len(lengths)):
            ll = Lanelet(getId(), bounds[k + 1, i], bounds[k, i],
                         {"type": "lanelet", "subtype": "road", "location": "urban",
                          "one_way": "yes"})
            m.add(ll)
            ids[k][i] = ll.id
    rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                          lanelet2.traffic_rules.Participants.Vehicle)
    graph = lanelet2.routing.RoutingGraph(m, rules)
    return m, graph, world_of(m, graph), ids


def world_of(m, graph):
    """map_export's fields for an in-memory map (the same calls as export())."""
    def one(x):
        return int(x.id) if x is not None else None
    out = {}
    for ll in m.laneletLayer:
        out[ll.id] = {
            "centerline": map_export.ssv2_centerline(
                [(p.x, p.y, p.z) for p in ll.leftBound], [(p.x, p.y, p.z) for p in ll.rightBound]),
            "left_bound": [[p.x, p.y] for p in ll.leftBound],
            "right_bound": [[p.x, p.y] for p in ll.rightBound],
            "subtype": "road", "turn_direction": "else",
            "following": [int(x.id) for x in graph.following(ll)],
            "previous": [int(x.id) for x in graph.previous(ll)],
            "left": one(graph.left(ll)), "right": one(graph.right(ll)),
            "adjacent_left": one(graph.adjacentLeft(ll)),
            "adjacent_right": one(graph.adjacentRight(ll)),
            "speed_limit": 50 / 3.6, "speed_limit_tagged": False,
            "routing_length": float(lanelet2.geometry.approximatedLength2d(ll)),
        }
    return LaneletWorld(out, "hand-built")


def lanelet2_route(m, graph, a, b):
    r = graph.getRoute(m.laneletLayer[a], m.laneletLayer[b], 0, True)
    return [] if r is None or len(r.shortestPath()) == 0 else [ll.id for ll in r.shortestPath()]


def lanelet2_changes(m, graph, a, b):
    """countLaneChanges on lanelet2's route (SSv2's rule, lane_change.cpp:75-102)."""
    route = lanelet2_route(m, graph, a, b)
    if not route:
        return None
    left = right = 0
    for p, c in zip(route, route[1:]):
        P = m.laneletLayer[p]
        if c in [x.id for x in graph.following(P)]:
            continue
        if c in [x.id for x in graph.lefts(P)]:
            left += 1
        elif c in [x.id for x in graph.rights(P)]:
            right += 1
    return left, right


class TheRouteWithLaneChanges(unittest.TestCase):
    def test_is_lanelet2s_on_every_pair_of_a_three_lane_road(self):
        m, g, w, ids = lanes(3, [30.0, 30.0, 30.0])
        every = [i for row in ids for i in row]
        for a, b in itertools.product(every, every):
            assert w.route_lc(a, b) == lanelet2_route(m, g, a, b), (a, b)
            assert w.lane_changes(a, b) == lanelet2_changes(m, g, a, b), (a, b)

    def test_a_tie_between_change_first_and_change_last_is_broken_as_lanelet2_breaks_it(self):
        """10 m segments: a following step and a lane change both cost 10, so A1 -> A2 -> B2
        and A1 -> B1 -> B2 tie; the route is lanelet2's choice, whichever it is."""
        m, g, w, ids = lanes(2, [10.0, 10.0])
        a, b = ids[0][0], ids[1][1]
        want = lanelet2_route(m, g, a, b)
        assert len(want) == 3
        assert w.route_lc(a, b) == want

    def test_a_lane_change_costs_ten_metres(self):
        """5 m segments: two following steps (5 + 5) beat nothing, but going sideways twice
        costs 20 against one change plus following (10 + 5): lanelet2's cost, not hops."""
        m, g, w, ids = lanes(3, [5.0, 5.0, 5.0])
        for a, b in [(ids[0][0], ids[2][2]), (ids[2][0], ids[0][1]), (ids[0][0], ids[1][0])]:
            assert w.route_lc(a, b) == lanelet2_route(m, g, a, b)

    def test_backwards_there_is_no_route_and_no_count(self):
        m, g, w, ids = lanes(2, [30.0, 30.0])
        assert w.route_lc(ids[0][1], ids[0][0]) == []
        assert w.lane_changes(ids[0][1], ids[1][0]) is None
        assert w.lane_changes(ids[0][0], ids[0][0]) == (0, 0)


class TheLongitudinalDistance(unittest.TestCase):
    """SSv2's lanelet_wrapper::distance::longitudinalDistance: one direction, the route's
    lanelet lengths (SSv2's 2 m centre line) less from.s plus to.s; a lane-change step adds
    the matched s instead of a length; negative or no route: None."""

    def test_along_followers(self):
        m, g, w, ids = lanes(1, [30.0, 30.0, 30.0])
        a, c = ids[0][0], ids[0][2]
        self.assertAlmostEqual(w.longitudinal_distance((a, 10.0), (c, 5.0)),
                               w.length(a) + w.length(ids[0][1]) - 10.0 + 5.0, places=6)
        self.assertAlmostEqual(w.longitudinal_distance((a, 10.0), (a, 12.5)), 2.5, places=6)
        assert w.longitudinal_distance((a, 12.5), (a, 10.0)) is None    # negative
        assert w.longitudinal_distance((c, 1.0), (a, 1.0)) is None      # no route

    def test_across_a_lane_change_the_matched_s_replaces_a_length(self):
        """Parallel, aligned segments: B's start matches A at s = 0, so a change adds 0."""
        m, g, w, ids = lanes(2, [30.0, 30.0])
        a, b = ids[0][0], ids[1][0]
        assert w.route_lc(a, b) == [a, b]
        self.assertAlmostEqual(w.longitudinal_distance((a, 10.0), (b, 14.0)), 4.0, places=6)

    def test_the_relative_s_takes_the_shorter_way_signed(self):
        """utils::pose::relativeLaneletPose's s: forward and backward, the smaller magnitude,
        negative when only (or more shortly) backward; NaN when neither."""
        m, g, w, ids = lanes(1, [30.0, 30.0])
        a, b = ids[0][0], ids[0][1]
        self.assertAlmostEqual(w.relative_s((a, 10.0), (b, 5.0)), w.length(a) - 5.0, places=6)
        self.assertAlmostEqual(w.relative_s((b, 5.0), (a, 10.0)), -(w.length(a) - 5.0), places=6)
        m2, g2, w2, ids2 = lanes(2, [30.0], dashed=False)   # no lane change: no route
        assert math.isnan(w2.relative_s((ids2[0][0], 1.0), (ids2[1][0], 1.0)))
