"""The torch form of FollowTrajectoryAction's lanelet distance (lanelet_distance_torch, 092 K2.3
part b) against the scalar port's (follow_trajectory.lanelet_distance), which stays the
reference.

The route tables: one Dijkstra per source over lanelet_route's costs gives, for every pair of
lanelets, the scalar's route, so the sum of its steps (a follower's centre-line length, a lane
change's mutual s) and of its lane changes' offsets, accumulated in the route's order, equal the
per-pair scalar sums bit for bit; a pair with no route, or a lane change that matches nothing,
is NaN.

The match (nearbyLaneletIds, then toLaneletPose) and the distance: bit for bit the scalar
port's on glibc's math, so in a subprocess with ATEN_CPU_CAPABILITY=default (torch's own
vectorised sin, cos, atan2, acos and pow differ from libm in the last bit, as for part a): a
small draw in CI, a large one in the gate only. The offset is toLaneletPose's root of the
squares and the last step SSv2's std::hypot of two (glibc's hypot) on both sides, the user's
ruling of 2026-12-11.

In Isaac's Python torch 2.11.0+cu128's default-capability cos, sin and acos are not glibc's
(1 ulp off, issue 290), so there the subprocess compares under the user's ruling of 2026-12-14
(subtest.ISAAC): the nearby lanelets, the matched lanelet and the NaN pattern exact, every s,
offset and distance within 1e-12, relative with a floor at 1 (an offset of -2.9e-14 against 0
is measured). The system lane stays bit for bit. CUDA is not covered: its tolerance is set when
someone measures it on a GPU."""
import math
import os
import random
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

try:
    import torch
except ImportError:     # pragma: no cover - the gate's lanes all have torch
    torch = None

import subtest  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402

ON_CI = os.environ.get("GITHUB_ACTIONS") == "true"
GATE_ONLY = "gate-only: the large bit-for-bit draw of the lanelet match, minutes on CI"
EXACT = (os.environ.get("SCENSIM_LDT_EXACT") in ("small", "large")
         and os.environ.get("ATEN_CPU_CAPABILITY") == "default")
LARGE = os.environ.get("SCENSIM_LDT_EXACT") == "large"
TOLERANT = EXACT and subtest.tolerant()


def _agree(a, b):
    """Bit for bit, or in Isaac's tolerant subprocess within subtest.ISAAC's lanelet bound."""
    return subtest.close(a, b, subtest.ISAAC["lanelet"]) if TOLERANT else a == b


def _same_pose(want, got):
    """lanelet_pose's (id, s, offset) or None: the id exact, s and the offset by _agree."""
    if want is None or got is None:
        return want is got
    return want[0] == got[0] and _agree(want[1], got[1]) and _agree(want[2], got[2])


def _scalar_sums(world, a, b):
    """The scalar lanelet_distance's route sums from lanelet a to b, before from.s, to.s and the
    offsets: (longitudinal steps, lateral steps), each None as the scalar gives none."""
    from scensim_batch import follow_trajectory as fta
    r = fta.lanelet_route(world, a, b)
    if r is None:
        return None, None
    lon, lat = 0.0, 0.0
    for cur, nxt in zip(r, r[1:]):
        if nxt in (world.lanelets[cur].get("following") or []):
            if lon is not None:
                lon += world.length(cur)
            continue
        s = fta._lane_change_s(world, cur, nxt)
        lon = None if (lon is None or s is None) else lon + s
        o = fta._lane_change_offset(world, cur, nxt)
        lat = None if (lat is None or o is None) else lat + o
    return lon, lat


def _same(table_value, scalar_value):
    if scalar_value is None:
        return math.isnan(table_value)
    return table_value == scalar_value


@unittest.skipIf(torch is None, "torch is not importable here")
class TheRouteTables(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, why = town01_world()
        if cls.world is None:
            raise unittest.SkipTest(why)
        from scensim_batch import lanelet_distance_torch as ldt
        cls.ldt = ldt
        cls.tables = ldt.RouteTables.of(cls.world)

    def test_equal_the_scalar_routes_sums_on_town01(self):
        t = self.tables
        lon, lat = t.lon.tolist(), t.lat.tolist()
        ks = t.ids
        rng = random.Random(7)
        pairs = [(a, b) for a in ks for b in rng.sample(ks, 12)] + [(a, a) for a in ks]
        bad = []
        for a, b in pairs:
            i, j = t.index[a], t.index[b]
            want_lon, want_lat = _scalar_sums(self.world, a, b)
            if not (_same(lon[i][j], want_lon) and _same(lat[i][j], want_lat)):
                bad.append((a, b, lon[i][j], want_lon, lat[i][j], want_lat))
        self.assertEqual(bad[:5], [], f"{len(bad)} of {len(pairs)} pairs differ")

    def test_some_pairs_have_no_route(self):
        """Town01 has dead ends and one-way roads (and no lane-changeable lanelets, so the lane
        changes are lane_world's)."""
        self.assertTrue(torch.isnan(self.tables.lon).any().item())

    def test_are_built_once_per_map(self):
        self.assertIs(self.ldt.RouteTables.of(self.world), self.tables)


def lane_world():
    """Curved three-lane roads with lane changes both ways, followers, a loop, and one lane
    change whose lanelets lie 40 m apart, so its s and offset match nothing (NaN)."""
    from scensim_batch.world_lanelet import LaneletWorld

    def arc(r, a0, a1, n=24):
        return [[r * math.cos(a0 + (a1 - a0) * i / (n - 1)),
                 r * math.sin(a0 + (a1 - a0) * i / (n - 1))] for i in range(n)]
    lines = {1: arc(50.0, 0.0, 1.2), 2: arc(53.5, 0.0, 1.2), 3: arc(57.0, -0.05, 1.1),
             4: arc(50.0, 1.2, 2.6), 5: arc(53.5, 1.2, 2.6), 6: arc(57.0, 1.1, 2.6),
             7: arc(50.0, 2.6, 6.2832), 8: [[300.0, 0.0], [340.0, 10.0], [380.0, 0.0]]}
    following = {1: [4], 2: [5], 3: [6], 4: [7], 5: [], 6: [], 7: [1]}
    w = LaneletWorld.from_polylines(lines, following, width=3.5)
    for a, b in ((1, 2), (2, 3), (4, 5), (5, 6)):
        w.lanelets[a]["left"] = b
        w.lanelets[b]["right"] = a
    w.lanelets[7]["left"] = 8        # far away: the lane change matches nothing
    return w


@unittest.skipIf(torch is None, "torch is not importable here")
class TheRouteTablesWithLaneChanges(unittest.TestCase):
    def test_equal_the_scalar_routes_sums_for_every_pair(self):
        from scensim_batch import lanelet_distance_torch as ldt
        w = lane_world()
        t = ldt.RouteTables.of(w)
        lon, lat = t.lon.tolist(), t.lat.tolist()
        bad = []
        for a in t.ids:
            for b in t.ids:
                want_lon, want_lat = _scalar_sums(w, a, b)
                i, j = t.index[a], t.index[b]
                if not (_same(lon[i][j], want_lon) and _same(lat[i][j], want_lat)):
                    bad.append((a, b, lon[i][j], want_lon, lat[i][j], want_lat))
        self.assertEqual(bad, [])
        self.assertTrue(t.changes.any().item())
        i7, i8 = t.index[7], t.index[8]
        self.assertTrue(math.isnan(lon[i7][i8]))
        finite_changes = [(a, b) for a in t.ids for b in t.ids if t.changes[t.index[a], t.index[b]]
                          and not math.isnan(lon[t.index[a]][t.index[b]])]
        self.assertTrue(finite_changes)


def _points(world, n, rng):
    """Points on, beside and off the lanelets: a centre line's point at a random s (past either
    end too), offset 0, within a lane or well off it, some nudged by a millimetre."""
    ks = list(world.lanelets)
    out = []
    for _ in range(n):
        sp = world.spline(rng.choice(ks))
        s = rng.uniform(-2.0, sp.length + 2.0)
        off = rng.choice([0.0, rng.uniform(-2.5, 2.5), rng.uniform(-8.0, 8.0)])
        x, y, _ = sp.point(min(max(s, 0.0), sp.length), off)
        if rng.random() < 0.3:
            x += rng.uniform(-1e-3, 1e-3)
        out.append((x, y, 0.0))
    return out


class _Compare:
    """The torch match and distance against the scalar port's on `world`, n points."""

    def check(self, world, n, seed):
        from scensim_batch import follow_trajectory as fta
        from scensim_batch import lanelet_distance_torch as ldt
        rng = random.Random(seed)
        g = ldt.Geometry.of(world)
        pts = _points(world, n, rng)
        yaws = [rng.uniform(-math.pi, math.pi) for _ in pts]
        for q in range(0, n, 10):            # axis-aligned normals: s_value's inf and NaN
            yaws[q] = (0.0, math.pi, -math.pi / 2, math.pi / 2)[(q // 10) % 4]
        cws = [rng.random() < 0.3 for _ in pts]
        F64 = torch.float64
        X = torch.tensor([p[0] for p in pts], dtype=F64)
        Y = torch.tensor([p[1] for p in pts], dtype=F64)
        W, CW = torch.tensor(yaws, dtype=F64), torch.tensor(cws)
        lanes = ldt.nearby(g, X, Y, CW).tolist()
        hit, ln, s, off = (v.tolist() for v in ldt.match(g, X, Y, W, CW))
        bad_near, bad_pose, found = [], [], 0
        for q, (p, cw) in enumerate(zip(pts, cws)):
            near = world.nearby(p[0], p[1], include_crosswalk=cw)
            if near != [g.ids[i] for i in lanes[q] if i >= 0]:
                bad_near.append((p, cw))
            want = world.lanelet_pose(p[0], p[1], yaws[q], lanes=near)
            found += want is not None
            if not _same_pose(want, (g.ids[ln[q]], s[q], off[q]) if hit[q] else None):
                bad_pose.append((p, yaws[q], want))
        self.assertEqual(bad_near[:3], [], f"nearby: {len(bad_near)} of {n} differ")
        self.assertEqual(bad_pose[:3], [], f"lanelet_pose: {len(bad_pose)} of {n} differ")
        self.assertGreater(found, n // 10)
        b = _points(world, n, rng)
        for q in range(0, n, 3):           # short legs too, along and across the lanes
            b[q] = (pts[q][0] + rng.uniform(-6, 6), pts[q][1] + rng.uniform(-6, 6), 0.0)
        A, B = torch.tensor(pts, dtype=F64), torch.tensor(b, dtype=F64)
        for kind in ("vehicle", "pedestrian"):
            d = ldt.LaneletDistance(world, 1)
            got = d.pairs(A, B, torch.full((n,), kind == "pedestrian")).tolist()
            f = fta.lanelet_distance(world, kind)
            want = [f(p, q) for p, q in zip(pts, b)]
            bad = [(q, want[q], got[q]) for q in range(n) if not _agree(want[q], got[q])]
            self.assertEqual(bad[:3], [], f"{kind}: {len(bad)} of {n} distances differ")
            along = sum(1 for q in range(n) if want[q] != fta.euclidean(pts[q], b[q]))
            self.assertGreater(along, n // 100)      # the lanelet arithmetic, not the fallback


@unittest.skipUnless(EXACT, "run by TheMatchOnGlibcMath in a subprocess, with "
                     "ATEN_CPU_CAPABILITY=default and SCENSIM_LDT_EXACT")
class BitForBit(_Compare, unittest.TestCase):
    def test_py_hypot_is_pythons_math_hypot(self):
        from scensim_batch import lanelet_distance_torch as ldt
        rng = random.Random(5)
        xs = [rng.uniform(-80, 80) for _ in range(20000)] + [0.0, 3.5, -1e-9, 1e6]
        ys = [rng.uniform(-5, 5) for _ in range(20000)] + [0.0, -3.5, 2e-9, -1e-6]
        got = ldt.py_hypot(torch.tensor(xs, dtype=torch.float64),
                           torch.tensor(ys, dtype=torch.float64)).tolist()
        self.assertEqual(got, [math.hypot(x, y) for x, y in zip(xs, ys)])

    def test_on_curved_lanes_with_lane_changes(self):
        self.check(lane_world(), 1500 if LARGE else 300, 11)

    def test_on_town01(self):
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        self.check(world, 4000 if LARGE else 300, 12)

    def test_torch_hypot_is_glibcs(self):
        """The last step's torch.hypot is glibc's hypot, as the scalar port's hypot2."""
        from test_follow_trajectory import glibc_hypot, hypot_draw, same
        libm = glibc_hypot()
        xs, ys = zip(*hypot_draw(200000 if LARGE else 20000, 41))
        got = torch.hypot(torch.tensor(xs, dtype=torch.float64),
                          torch.tensor(ys, dtype=torch.float64)).tolist()
        if TOLERANT:
            self.assertLessEqual(max(subtest.ulps(g, libm(x, y)) for x, y, g in zip(xs, ys, got)),
                                 subtest.ISAAC["ulp"])
            return
        self.assertEqual([(x, y) for x, y, g in zip(xs, ys, got) if not same(g, libm(x, y))], [])

    def test_the_last_hypot_is_the_scalar_ports(self):
        """LaneletDistance, bit for bit the scalar port's, its last step included."""
        from scensim_batch import follow_trajectory as fta
        from scensim_batch import lanelet_distance_torch as ldt
        w = lane_world()
        rng = random.Random(13)
        a, b = _points(w, 3000, rng), _points(w, 3000, rng)
        d = ldt.LaneletDistance(w, 1)
        got = d.pairs(torch.tensor(a, dtype=torch.float64), torch.tensor(b, dtype=torch.float64),
                      torch.zeros(3000, dtype=torch.bool)).tolist()
        f = fta.lanelet_distance(w)
        want = [f(p, q) for p, q in zip(a, b)]
        self.assertEqual([(q, want[q], got[q]) for q in range(3000) if not _agree(want[q], got[q])],
                         [])


def _expected():
    """The subprocess's tally, (ran, skipped): test_on_town01 skips where the Town01 map is not
    fetched (CI)."""
    return (5, 0) if town01_world()[0] is not None else (5, 1)


def _subprocess(test, size):
    """BitForBit under unittest (subtest), with SCENSIM_LDT_EXACT=size; its (ran, skipped).
    In Isaac's Python, under issue 290's tolerance where torch's default-capability math is not
    glibc's (subtest.glibc_lane)."""
    lane = subtest.glibc_lane(test)
    r = subtest.run([f"{Path(__file__).stem}.BitForBit"], cwd=HERE, timeout=3600,
                    SCENSIM_LDT_EXACT=size, ATEN_CPU_CAPABILITY="default", **lane)
    test.assertTrue(r.ok, r.output[-6000:])
    return r.ran, r.skipped


@unittest.skipIf(torch is None, "torch is not importable here")
class TheMatchOnGlibcMath(unittest.TestCase):
    """The bit-for-bit draws, in a subprocess (ATEN_CPU_CAPABILITY is read when torch loads)."""

    def test_a_small_draw(self):
        if EXACT:
            self.skipTest("this is that subprocess")
        self.assertEqual(_subprocess(self, "small"), _expected())

    @unittest.skipIf(ON_CI, GATE_ONLY)
    def test_a_large_draw(self):
        if EXACT:
            self.skipTest("this is that subprocess")
        self.assertEqual(_subprocess(self, "large"), _expected())


if __name__ == "__main__":
    unittest.main()
