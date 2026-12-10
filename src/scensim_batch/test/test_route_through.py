"""The ego's route polyline along the lanes (roadmap 092 K2.3, docs/roadmap/092-k23/
route-through.md): LaneletWorld.route_through, the route the batch's route goal measures the
ego's progress and the distance left on (storyboard.RouteGoal). Before it, the route was the
chords between the ego and its waypoints, which cut every junction's corner.

The predictions, fixed before the code (route-through.md):

1. A straight lane, the ego on its centre line: the route equals the chords (1e-9 m).
2. An ego or a waypoint on no lanelet, or no route between their lanelets: the chords.
3. Town01's i1 (lanelet2 turns 33476, 37233, 9379): every point on one of those centre lines
   (0.05 m), the route's length their lengths from the ego's s to the goal's (0.5 m), its end
   the goal (0.05 m), and at least 1 m from the chords somewhere.
4. Two waypoints: the two legs joined, the length their sum (0.5 m).
5. A lane change on two parallel lanes: every point between the two centre lines, x never
   decreasing, the length between the straight distance and that plus one lane width.
6. RouteGoal takes the world's route when the world has route_through: at the start the
   distance left is the route's length.
"""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

try:
    import torch
    from scensim_batch import storyboard as SB
    from scensim_batch import world_lanelet as W
except ImportError:   # no torch
    torch = None

P = 128


def t(v):
    return torch.as_tensor(v, dtype=torch.float64)


def through(world, ego, waypoints, points=P):
    """route_through for one slot: ego (x, y, yaw), waypoints [(x, y, yaw), ...] -> [P, 2]."""
    wp = t([[list(w) for w in waypoints]])                          # [1, W, 3]
    out = world.route_through(t([ego[0]]), t([ego[1]]), t([ego[2]]), wp, points)
    out = torch.as_tensor(out, dtype=torch.float64)
    assert out.shape == (1, points, 2), out.shape
    return out[0]


def chords(ego, waypoints, points=P):
    poly = t([[[ego[0], ego[1]]] + [[w[0], w[1]] for w in waypoints]])
    return SB._resample(poly, points)[0]


def length(pts):
    return float((pts[1:] - pts[:-1]).norm(dim=-1).sum())


def off_centre(world, lanes, pts):
    """Each point's distance to the nearest of `lanes`' centre lines (their splines)."""
    out = []
    for x, y in pts.tolist():
        best = math.inf
        for k in lanes:
            sp = world.spline(k)
            n = max(2, int(sp.length / 0.05) + 1)
            for i in range(n):
                px, py, _ = sp.point(sp.length * i / (n - 1))
                best = min(best, math.hypot(x - px, y - py))
        out.append(best)
    return out


@unittest.skipIf(torch is None, "no torch")
class Polylines(unittest.TestCase):
    def straight(self):
        return W.LaneletWorld.from_polylines({1: [[0.0, 0.0], [100.0, 0.0], [200.0, 0.0]]},
                                             width=3.5)

    def test_1_a_straight_lane_is_the_chords(self):
        w = self.straight()
        ego, goal = (5.0, 0.0, 0.0), [(80.0, 0.0, 0.0)]
        got, want = through(w, ego, goal), chords(ego, goal)
        self.assertLess(float((got - want).norm(dim=-1).max()), 1e-9)

    def test_2_an_ego_on_no_lanelet_is_the_chords(self):
        w = self.straight()
        ego, goal = (5.0, 30.0, 0.0), [(80.0, 0.0, 0.0)]
        got, want = through(w, ego, goal), chords(ego, goal)
        self.assertLess(float((got - want).norm(dim=-1).max()), 1e-9)

    def test_2_a_waypoint_on_no_lanelet_is_the_chords(self):
        w = self.straight()
        ego, goal = (5.0, 0.0, 0.0), [(80.0, -40.0, 0.0)]
        got, want = through(w, ego, goal), chords(ego, goal)
        self.assertLess(float((got - want).norm(dim=-1).max()), 1e-9)

    def test_2_no_route_between_the_lanelets_is_the_chords(self):
        w = W.LaneletWorld.from_polylines({1: [[0.0, 0.0], [100.0, 0.0]],
                                           2: [[0.0, 50.0], [100.0, 50.0]]}, width=3.5)
        ego, goal = (5.0, 0.0, 0.0), [(80.0, 50.0, 0.0)]
        got, want = through(w, ego, goal), chords(ego, goal)
        self.assertLess(float((got - want).norm(dim=-1).max()), 1e-9)

    def test_6_route_goal_measures_on_the_worlds_route(self):
        w = W.LaneletWorld.from_polylines({1: [[0.0, 0.0], [60.0, 0.0]],
                                           2: [[60.0, 0.0], [80.0, 5.0], [90.0, 20.0],
                                               [92.0, 60.0]]},
                                          following={1: [2]}, width=3.5)

        class Run:
            pass
        run = Run()
        run.world, run.ego, run.obs = w, 0, None
        run.c = Run()
        run.c.n = 1
        run.c.x, run.c.y, run.c.yaw = t([[5.0]]), t([[0.0]]), t([[0.0]])
        g = SB.RouteGoal(run, points=P)
        goal = (t([92.0]), t([55.0]), t([math.pi / 2]))
        g.set(torch.tensor([True]), [goal])
        r = g.update({"x": run.c.x, "y": run.c.y})
        want = through(w, (5.0, 0.0, 0.0), [(92.0, 55.0, math.pi / 2)])
        self.assertLess(float((g.points[0] - want).norm(dim=-1).max()), 1e-9)
        self.assertAlmostEqual(float(r["remaining"][0]), length(want), delta=1e-6)
        self.assertGreater(float(r["remaining"][0]), length(chords((5.0, 0.0, 0.0),
                                                                   [(92.0, 55.0, 0.0)])) + 1.0)


try:
    import lanelet2   # noqa: F401
    from test_lane_graph import lanes, W as LANE_W
except (ImportError, unittest.SkipTest):
    lanes = None


@unittest.skipIf(torch is None or lanes is None, "no torch or no python3 lanelet2")
class LaneChange(unittest.TestCase):
    def test_5_a_lane_change_stays_between_the_lanes(self):
        _, _, w, ids = lanes(2, [50.0, 50.0, 50.0])
        ego, goal = (5.0, 0.0, 0.0), [(140.0, LANE_W, 0.0)]
        self.assertTrue(len(w.route_lc(ids[0][0], ids[1][2])) >= 2)
        pts = through(w, ego, goal)
        ys = pts[:, 1]
        self.assertGreaterEqual(float(ys.min()), -1e-6)
        self.assertLessEqual(float(ys.max()), LANE_W + 1e-6)
        self.assertGreaterEqual(float((pts[1:, 0] - pts[:-1, 0]).min()), -1e-9)
        straight = math.hypot(135.0, LANE_W)
        self.assertGreaterEqual(length(pts), straight - 1e-6)
        self.assertLessEqual(length(pts), 135.0 + LANE_W + 1e-6)
        self.assertLess(float((pts[-1] - t([140.0, LANE_W])).norm()), 0.05)


@unittest.skipIf(torch is None, "no torch")
class Town01(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from test_follow_trajectory import town01_world
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def pose(self, lane, s):
        x, y, h = self.world._pose(lane, s, 0.0)
        return (x, y, h)

    def test_3_i1s_route_turns_with_lanelet2(self):
        w = self.world
        route = [33476, 37233, 9379]
        self.assertEqual(w.route_lc(33476, 9379), route)
        ego, goal = self.pose(33476, 1.0), self.pose(9379, 5.0)
        pts = through(w, ego, [goal])
        self.assertLess(max(off_centre(w, route, pts)), 0.05)
        want = (w.length(33476) - 1.0) + w.length(37233) + 5.0
        self.assertAlmostEqual(length(pts), want, delta=0.5)
        self.assertLess(float((pts[-1] - t(goal[:2])).norm()), 0.05)
        self.assertLess(float((pts[0] - t(ego[:2])).norm()), 0.05)
        self.assertGreater(float((pts - chords(ego, [goal])).norm(dim=-1).max()), 1.0)

    def test_4_two_waypoints_are_the_legs_joined(self):
        w = self.world
        ego, mid, goal = self.pose(33476, 1.0), self.pose(37233, 2.0), self.pose(9379, 5.0)
        pts = through(w, ego, [mid, goal])
        one = through(w, ego, [mid])
        two = through(w, mid, [goal])
        self.assertAlmostEqual(length(pts), length(one) + length(two), delta=0.5)
        self.assertLess(max(off_centre(w, [33476, 37233, 9379], pts)), 0.05)

    def test_4_a_waypoint_where_a_junctions_lanelets_overlap(self):
        """139's review of #282: every Town01 turn path A -> B -> C (A with two or more
        followers, 72 paths), a waypoint early on B, where B and its sibling overlap and match
        it at the same cost. The stops are matched jointly, so the next leg decides: the route
        is A, B, C, its length theirs from the ego's s to the goal's (0.5 m). Matched one leg
        at a time, 57 of the 72 went round the block (149, 35397, 1159: 754.6 m, not 63.0)."""
        w = self.world
        fol = {k: [int(f) for f in (v.get("following") or [])] for k, v in w.lanelets.items()}
        cases = [(a, b, c) for a, fs in fol.items() if len(fs) >= 2
                 for b in fs for c in fol.get(b, [])]
        self.assertEqual(len(cases), 72)
        bad = []
        for a, b, c in cases:
            want = w.length(a) - 1.0 + w.length(b) + 5.0
            for s in (0.5, 1.0, 2.0):
                got = length(through(w, self.pose(a, 1.0), [self.pose(b, s),
                                                             self.pose(c, 5.0)]))
                if abs(got - want) > 0.5:
                    bad.append((a, b, c, s, round(got, 1), round(want, 1)))
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()
