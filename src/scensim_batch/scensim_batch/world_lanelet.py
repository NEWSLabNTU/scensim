"""The batch's world adapter on a Lanelet2 map (roadmap 092 K2.6): the map queries
scensim_batch makes (compile, npc, storyboard), answered as SSv2's traffic simulator answers
them, from the map's export (map_export.py), with no lanelet2 at run time:

    world = LaneletWorld.load("town01_map.json", map_dir=<the map in use>)   # digest checked
    world = LaneletWorld.from_polylines({1: [[x, y], ...]}, following={1: [1]})   # a track

The geometry is SSv2's, ported: a lanelet's centreline is a Catmull-Rom spline of Hermite
curves through its centre points (math::geometry::CatmullRomSpline, HermiteCurve), each
curve's length its 100-step sum, s mapped to the curve's parameter linearly (s / length, as
SSv2 does); the tangent is the raw derivative in that parameter, not a unit vector; a point's
lanelet pose is SSv2's toLaneletPose (the lanelets within 0.1 m of the point, the nearest five,
crosswalks excluded, in order of distance; the first whose spline the pose's ±1 m normal
crosses, within 45 degrees of its heading either way); a route is SSv2's followingLanelets
(straight first, else the first follower), its points on one spline through the lanelets'
centre points joined (SSv2's centerPoints(ids), consecutive duplicates removed).

The interface (what the stand-in worlds of the tests offer, so a polyline world, P2's oval
track, is the same object):

- `lane_pose(lanes, s, offset)` -> (x, y, yaw) [N]
- `route(x, y, yaw, length, points)` -> [..., points, 2], from each pose along its lanes
- `speed_limit(x, y)` -> [...] m/s
- `lanelet_pose(x, y, yaw)` -> (lane, s, offset) | None
- `along_lanelet(lane, s, distance)` -> (lane, s)
- `can_change_lane(frm, to)`, `adjacent_lane(lane, direction, shift)`
- `collision_s(lane, p0, p1)` -> s | None, `tangent(lane, s)` -> (tx, ty)

Differences from SSv2, named: the lanelet pose ignores the entity's bounding box (SSv2's
matchToLane runs first for an entity with one) and its altitude check (the batch is 2D).
"""
import heapq
import json
import math
from pathlib import Path

import torch

from . import map_export
# lanelet2's lane-change cost and SSv2's lane-change s (one copy: FollowTrajectory's, issue 230)
from .follow_trajectory import LANE_CHANGE_COST, _lane_change_s

from .catmull import (  # noqa: F401 - the spline geometry, torch-free (issue 166)
    TOL, EPS, MATCHING_DISTANCE, NEARBY_DISTANCE, NEARBY_COUNT, YAW_THRESHOLD, _approx, _filter,
    _linear, _quadratic, _monic_cubic, _cubic, Hermite, _catmull_curves, Spline, _seg_dist,
    _inside, _poly_dist, _wrap)


ROUTE_STEP = 0.25       # m: route_through's sampling along a centre line, before resampling
LANE_CHANGE_S = 10.0    # m: a lane change's projection onto the next lanelet (lanelet_wrapper's)


def _even(poly, points):
    """A polyline [[x, y], ...] as `points` points evenly spaced along its arc length."""
    cum = [0.0]
    for a, b in zip(poly, poly[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total, out, j = cum[-1], [], 0
    for i in range(points):
        want = total * i / max(points - 1, 1)
        while j < len(poly) - 2 and cum[j + 1] < want:
            j += 1
        seg = cum[j + 1] - cum[j]
        f = 0.0 if seg <= 0.0 else min(max((want - cum[j]) / seg, 0.0), 1.0)
        a, b = poly[j], poly[min(j + 1, len(poly) - 1)]
        out.append([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])])
    return out


# --- the world ---------------------------------------------------------------------------------

def signals_of(doc):
    """An export's traffic lights (v5: `light_ways`, `traffic_lights`), what
    traffic_signals.SignalState reads; None for an export older than v5, which has none."""
    if "traffic_lights" not in doc:
        return None
    return {"light_ways": doc.get("light_ways", []), "traffic_lights": doc["traffic_lights"]}


class LaneletWorld:
    def __init__(self, lanelets, name="", sha256=None, signals=None):
        self.lanelets = {int(k): v for k, v in lanelets.items()}
        self.name, self.sha256 = name, sha256
        # the map's traffic lights (signals_of), None where the export has none (before v5)
        self.signals = signals
        self._splines = {}
        self._polys = {}
        self._boxes = []     # (xmin, ymin, xmax, ymax, id): the nearby search's prefilter
        for k, v in self.lanelets.items():
            if "left_bound" in v and "right_bound" in v:
                poly = ([tuple(p[:2]) for p in v["left_bound"]]
                        + [tuple(p[:2]) for p in reversed(v["right_bound"])])
                self._polys[k] = poly
                xs, ys = [p[0] for p in poly], [p[1] for p in poly]
                self._boxes.append((min(xs), min(ys), max(xs), max(ys), k))

    @classmethod
    def load(cls, path, map_dir=None, map_sha256=None):
        """The export at `path`, refused unless its digest is the map's in use (`map_dir`, or
        the digest `map_sha256`) when either is given, and refused for another format."""
        doc = json.loads(Path(path).read_text())
        if doc.get("format") != map_export.FORMAT:
            raise ValueError(f"{path}: not a {map_export.FORMAT} export")
        if doc.get("version") in (1, 2):
            raise ValueError(f"{path}: exported with lanelet2's centreline (v{doc['version']}); "
                             "SSv2 uses its own 2 m line (issue 194): export it again "
                             "(python3 -m scensim_batch.map_export)")
        if (doc.get("version") not in (3, 4, map_export.VERSION)
                or doc.get("centerline") != map_export.LINE
                or doc.get("use_custom_centerline") != map_export.USE_CUSTOM_CENTERLINE):
            raise ValueError(f"{path}: a v{doc.get('version')} export with centre line "
                             f"{doc.get('centerline')!r} (use_custom_centerline "
                             f"{doc.get('use_custom_centerline')}), not v3, v4 or "
                             f"v{map_export.VERSION} {map_export.LINE!r} "
                             f"({map_export.USE_CUSTOM_CENTERLINE}): export it again "
                             "(python3 -m scensim_batch.map_export)")
        want = map_sha256 or (map_export.map_digest(map_dir) if map_dir is not None else None)
        if want is not None and doc["map_sha256"] != want:
            raise ValueError(f"{path}: exported from map {doc['map']} {doc['map_sha256'][:12]}, "
                             f"not the map in use ({want[:12]}): export it again "
                             "(python3 -m scensim_batch.map_export)")
        return cls(doc["lanelets"], doc["map"], doc["map_sha256"], signals=signals_of(doc))

    @classmethod
    def from_polylines(cls, centerlines, following=None, speed_limit=30.0, width=None):
        """A world of polylines only (a track): `centerlines` {id: [[x, y], ...]}, `following`
        {id: [ids]} (a closed loop follows itself), every lanelet a road at `speed_limit`;
        `width` (m) gives each its bounds, for lanelet_pose's nearby search."""
        lanelets = {}
        for k, pts in centerlines.items():
            pts = [list(p)[:2] + [0.0] for p in pts]
            if len(pts) == 2:
                pts.insert(1, [(pts[0][i] + pts[1][i]) / 2 for i in range(3)])
            v = {"centerline": pts, "subtype": "road", "turn_direction": "else",
                 "following": list((following or {}).get(k, [])), "previous": [],
                 "left": None, "right": None, "adjacent_left": None, "adjacent_right": None,
                 "speed_limit": float(speed_limit), "speed_limit_tagged": True}
            if width is not None:
                sp = Spline(pts)
                n = max(2, int(sp.length / 0.5) + 1)
                ss = [sp.length * i / (n - 1) for i in range(n)]
                v["left_bound"] = [list(sp.point(s, width / 2)[:2]) for s in ss]
                v["right_bound"] = [list(sp.point(s, -width / 2)[:2]) for s in ss]
            lanelets[k] = v
        for k, v in lanelets.items():
            for f in v["following"]:
                lanelets[f]["previous"].append(k)
        return cls(lanelets, "polylines")

    # --- splines --------------------------------------------------------------------------

    def spline(self, lane):
        lane = int(lane)
        sp = self._splines.get(lane)
        if sp is None:
            sp = self._splines[lane] = Spline(self.lanelets[lane]["centerline"])
        return sp

    def length(self, lane):
        return self.spline(lane).length

    def routing_length(self, lane):
        """lanelet2's routing cost of `lane` (approximatedLength2d), which a route to a goal is
        the shortest path by: the export's `routing_length` (v4). A v3 export has none, and a
        route is refused by name rather than taken on the centre points' length, which differs
        by up to 200 m on Town01."""
        v = self.lanelets[int(lane)].get("routing_length")
        if v is None:
            raise ValueError(f"lanelet {int(lane)} has no routing_length (lanelet2's routing "
                             "cost, map_export v4): a route to a goal needs it; export it again "
                             "(python3 -m scensim_batch.map_export)")
        return float(v)

    def lane_path(self, from_lane, to_lane):
        """SSv2's route to a goal: lanelet2's shortest path from `from_lane` to `to_lane`
        without lane changes (route_planner.cpp 106-136, lanelet_wrapper.hpp 80-106:
        getRoute(from, to, routing cost 0, allow_lane_change false).shortestPath()), over the
        followers, each lanelet costing its routing_length (lanelet2's approximatedLength2d);
        [] when there is none, [from_lane] when they are the same."""
        a, b = int(from_lane), int(to_lane)
        if a == b:
            return [a]
        dist, prev, todo = {a: 0.0}, {}, [(0.0, a)]
        while todo:
            d, u = heapq.heappop(todo)
            if u == b:
                break
            if d > dist[u]:
                continue
            for v in self.lanelets[u].get("following") or []:
                nd = d + self.routing_length(u)
                if v not in dist or nd < dist[v]:
                    dist[v], prev[v] = nd, u
                    heapq.heappush(todo, (nd, v))
        if b not in dist:
            return []
        path = [b]
        while path[-1] != a:
            path.append(prev[path[-1]])
        return path[::-1]

    # --- the lane graph with lane changes (092 K2.3, RelativeClearanceCondition) ---------

    def route_lc(self, from_lane, to_lane):
        """lanelet2's shortest path with lane changes, as SSv2's getRoute(from, to, routing
        cost 0, allow_lane_change true) (lanelet_wrapper.hpp:85-103): cost 0 of lanelet2's
        defaultRoutingCosts is RoutingCostDistance(10.) (RoutingCost.h:122-124), a following
        step costing (length(from) + length(to)) / 2 (approximatedLength2d, the export's
        routing_length) and a lane change (to the export's left or right, lanelet2's
        lane-changeable neighbour) LANE_CHANGE_COST. [] when there is none, [from_lane] when
        they are the same. Cached: the map is fixed."""
        a, b = int(from_lane), int(to_lane)
        if a == b:
            return [a]
        key = (a, b)
        cache = self.__dict__.setdefault("_routes_lc", {})
        if key in cache:
            return list(cache[key])
        dist, prev, todo = {a: 0.0}, {}, [(0.0, a)]
        while todo:
            d, u = heapq.heappop(todo)
            if u == b:
                break
            if d > dist[u]:
                continue
            v = self.lanelets[u]
            steps = [(f, (self.routing_length(u) + self.routing_length(f)) / 2.0)
                     for f in v.get("following") or []]
            steps += [(n, LANE_CHANGE_COST) for n in (v.get("left"), v.get("right"))
                      if n is not None]
            for n, c in steps:
                nd = d + c
                if n not in dist or nd < dist[n]:
                    dist[n], prev[n] = nd, u
                    heapq.heappush(todo, (nd, n))
        path = []
        if b in dist:
            path = [b]
            while path[-1] != a:
                path.append(prev[path[-1]])
            path.reverse()
        cache[key] = tuple(path)
        return path

    def lane_changes(self, from_lane, to_lane):
        """SSv2's countLaneChanges (lane_change.cpp:75-102): (left, right) along route_lc, a
        step to a follower counting neither; None when there is no route."""
        route = self.route_lc(from_lane, to_lane)
        if not route:
            return None
        left = right = 0
        for p, c in zip(route, route[1:]):
            v = self.lanelets[p]
            if c in (v.get("following") or []):
                continue
            if c == v.get("left"):
                left += 1
            elif c == v.get("right"):
                right += 1
        return left, right

    def longitudinal_distance(self, from_pose, to_pose):
        """SSv2's lanelet_wrapper::distance::longitudinalDistance (distance.cpp:67-136) with
        lane changes allowed, one way: `from_pose` and `to_pose` are (lane, s); the route's
        lanelet lengths (SSv2's centre line) less from.s plus to.s, a lane-change step adding
        the s where one lanelet's start (else its middle) matches the other within 10 m
        instead of a length; None when there is no route, no match, or the total is
        negative."""
        (fa, fs), (ta, ts) = from_pose, to_pose
        route = self.route_lc(fa, ta)
        if not route:
            return None
        acc = 0.0
        for cur, nxt in zip(route, route[1:]):
            if nxt in (self.lanelets[cur].get("following") or []):
                acc += self.length(cur)
                continue
            step = _lane_change_s(self, cur, nxt)
            if step is None:
                return None
            acc += step
        d = acc - float(fs) + float(ts)
        return d if d >= 0.0 else None

    def relative_s(self, from_pose, to_pose):
        """SSv2's utils::distance::longitudinalDistance (utils/distance.cpp:54-84, no adjacent
        lanelet, no opposite lanes): forward and backward, the smaller magnitude, signed
        (negative when backward wins); NaN when neither. SSv2 first moves `to` to an
        alternative lanelet pose on the shortest route when it has one (a pose past a
        lanelet's end); a pose from lanelet_pose is within its lanelet and has none."""
        f = self.longitudinal_distance(from_pose, to_pose)
        b = self.longitudinal_distance(to_pose, from_pose)
        if f is not None and b is not None:
            return -b if f > b else f
        if f is not None:
            return f
        if b is not None:
            return -b
        return math.nan

    def following(self, lane, distance, include_self=True):
        """SSv2's followingLanelets(lane, distance): the straight follower first, else the
        first."""
        out = [int(lane)] if include_self else []
        total, ref = 0.0, int(lane)
        while total < distance:
            nxt = self.lanelets[ref]["following"]
            straight = [f for f in nxt if self.lanelets[f]["turn_direction"] == "straight"]
            pick = straight[0] if straight else (nxt[0] if nxt else None)
            if pick is None:
                break
            total += self.length(pick)
            out.append(pick)
            ref = pick
        return out

    # --- the interface ----------------------------------------------------------------------

    def lane_pose(self, lanes, s, offset):
        s = torch.as_tensor(s, dtype=torch.float64).reshape(-1)
        offset = torch.as_tensor(offset, dtype=torch.float64).reshape(-1)
        lanes = [int(v) for v in (lanes.tolist() if torch.is_tensor(lanes) else lanes)]
        out = [self._pose(ln, float(si), float(oi)) for ln, si, oi in zip(lanes, s, offset)]
        x, y, h = zip(*out) if out else ((), (), ())
        t = lambda v: torch.tensor(v, dtype=torch.float64)   # noqa: E731
        return t(x), t(y), t(h)

    def _pose(self, lane, s, offset):
        sp = self.spline(lane)
        x, y, _ = sp.point(s, offset)
        return x, y, sp.yaw(s)

    def nearby(self, x, y, include_crosswalk=False):
        """SSv2's nearbyLaneletIds(point, 0.1, include_crosswalk, 5)."""
        # only a lanelet whose box is within the threshold can be (lanelet2's findNearest of
        # the five nearest, then those within it: the same set once no others are near)
        cand = [k for x0, y0, x1, y1, k in self._boxes
                if x0 - NEARBY_DISTANCE <= x <= x1 + NEARBY_DISTANCE
                and y0 - NEARBY_DISTANCE <= y <= y1 + NEARBY_DISTANCE]
        d = sorted((_poly_dist(x, y, self._polys[k]), k) for k in cand)[:NEARBY_COUNT]
        if not include_crosswalk:   # SSv2 keeps only lanelets with a subtype, not crosswalks
            d = [(dist, k) for dist, k in d
                 if self.lanelets[k].get("subtype") not in (None, "crosswalk")]
        return [k for dist, k in d if dist <= NEARBY_DISTANCE]

    def lanelet_pose(self, x, y, yaw, matching_distance=MATCHING_DISTANCE, lanes=None):
        """(lane, s, offset) of a pose, or None (SSv2's toLaneletPose)."""
        x, y, yaw = float(x), float(y), float(yaw)
        for lane in (self.nearby(x, y) if lanes is None else lanes):
            sp = self.spline(lane)
            s = sp.s_value(x, y, yaw, matching_distance)
            if s is None:
                continue
            rel = _wrap(yaw - sp.yaw(s))
            if YAW_THRESHOLD < abs(rel) < math.pi - YAW_THRESHOLD:
                continue
            px, py, _ = sp.point(s)
            tx, ty, _ = sp.tangent(s)
            dx, dy = x - px, y - py
            off = math.sqrt(dx * dx + dy * dy)   # sqrt(getSquaredDistanceIn2D), pose.cpp 105
            if (-ty) * dx + tx * dy < 0:   # the normal's side
                off = -off
            return lane, s, off
        return None

    def route(self, x, y, yaw, length, points):
        x = torch.as_tensor(x, dtype=torch.float64)
        y = torch.as_tensor(y, dtype=torch.float64)
        yaw = torch.as_tensor(yaw, dtype=torch.float64)
        shape = x.shape
        out = []
        for xi, yi, hi in zip(x.reshape(-1).tolist(), y.reshape(-1).tolist(),
                              yaw.reshape(-1).tolist()):
            out.append(self._route(xi, yi, hi, float(length), int(points)))
        return torch.tensor(out, dtype=torch.float64).reshape(*shape, int(points), 2)

    def route_chain(self, x, y, yaw, length, points, lanes=None, ids=None):
        """One pose's route as `route`'s ([points, 2], a list) and the lanelets it follows.
        `lanes`: match the pose only on these (a route's own lanelets: SSv2 canonicalizes an
        entity's pose against its route's lanelets, so a pose where junction lanelets overlap
        stays on the one it is driving). `ids`: the lanelets to follow from the pose's (a
        planned route, scensim_batch.route_planner), else the default followers."""
        return self._route(float(x), float(y), float(yaw), float(length), int(points),
                           lanes=lanes, chain=True, ids=ids)

    def _route(self, x, y, yaw, length, points, lanes=None, chain=False, ids=None):
        lp = self.lanelet_pose(x, y, yaw, lanes=lanes)
        if lp is None:
            raise ValueError(f"({x:.2f}, {y:.2f}, yaw {yaw:.3f}) is on no lanelet: no route")
        lane, s0, _ = lp
        if ids is None or not ids or ids[0] != lane:
            ids = self.following(lane, s0 + length)
        pts = []
        for k in ids:
            for q in self.lanelets[k]["centerline"]:
                q = tuple(q)
                if not pts or pts[-1] != q:
                    pts.append(q)
        sp = Spline(pts)
        # where the pose is on the joined spline, as SSv2 projects an entity onto its route's
        # (the joined spline is not the lanelet's near the joints)
        sj = sp.s_value(x, y, yaw, MATCHING_DISTANCE)
        s0 = s0 if sj is None else sj
        pts = [list(sp.point(s0 + length * i / max(points - 1, 1))[:2]) for i in range(points)]
        return (pts, ids) if chain else pts

    def route_through(self, x, y, yaw, waypoints, points):
        """The ego's route along the lanes (092 K2.3, docs/roadmap/092-k23/route-through.md):
        per slot, from the pose (x, y, yaw) [N] through `waypoints` [N, W, 3] (x, y, heading),
        `points` points evenly spaced by arc length [N, points, 2]. Each leg's lanelets are
        lanelet2's shortest path with lane changes (follow_trajectory.lanelet_route); the
        route runs on their centre lines from the ego's s to the last waypoint's, and at a
        lane change moves across to the next lanelet where it is. Where a junction's lanelets
        overlap, a stop matches each of them: the stops are matched jointly, the shortest
        whole route over every stop's matches. A slot whose ego or waypoint is on no lanelet,
        or that has no route through its matches (none between two lanelets, a leg backwards
        along one lanelet, a lane change that misses), gets the chords through the pose and
        the waypoints, as a world without route_through does."""
        x = torch.as_tensor(x, dtype=torch.float64).reshape(-1)
        y = torch.as_tensor(y, dtype=torch.float64).reshape(-1)
        yaw = torch.as_tensor(yaw, dtype=torch.float64).reshape(-1)
        wp = torch.as_tensor(waypoints, dtype=torch.float64)
        out = []
        for k in range(x.shape[0]):
            stops = [(float(x[k]), float(y[k]), float(yaw[k]))]
            stops += [tuple(float(v) for v in w[:3]) for w in wp[k]]
            poly = self._lane_polyline(stops)
            if poly is None:
                poly = [list(s[:2]) for s in stops]
            out.append(_even(poly, int(points)))
        return torch.tensor(out, dtype=torch.float64).reshape(x.shape[0], int(points), 2)

    def _matches(self, stop):
        """Every lanelet pose of a stop (x, y, yaw), one per lanelet it matches."""
        out = []
        for k in self.nearby(stop[0], stop[1]):
            p = self.lanelet_pose(*stop, lanes=[k])
            if p is not None:
                out.append(p)
        return out

    def _leg(self, a, b):
        """The centre-line pieces [(lane, s from, s to)] from lanelet pose `a` to `b` along
        lanelet_route, and their length (the distance driven: a lane change adds none), or
        None."""
        from .follow_trajectory import lanelet_route
        ids = lanelet_route(self, a[0], b[0])
        if not ids:
            return None
        segs, s = [], a[1]
        for cur, step in zip(ids, ids[1:]):
            if step in (self.lanelets[cur].get("following") or []):
                segs.append((cur, s, self.length(cur)))
                s = 0.0
                continue
            # a lane change: across to `step` where the route is
            px, py, _ = self.spline(cur).point(s)
            m = self.spline(step).s_value(px, py, self.spline(cur).yaw(s), LANE_CHANGE_S)
            if m is None:
                return None
            segs.append((cur, s, s))       # the point the route leaves `cur` from
            s = m
        if b[1] < s - 1e-9:          # backwards along one lanelet: no route of its own
            return None
        segs.append((b[0], s, b[1]))
        return segs, sum(hi - lo for _, lo, hi in segs)

    def _lane_polyline(self, stops):
        """The centre-line polyline through `stops` [(x, y, yaw)], or None (route_through):
        the shortest whole route over each stop's matches, by dynamic programming over the
        legs. Matched one leg at a time, a waypoint early in a junction lanelet tied between
        it and its sibling, and the next leg went round the block (139's review of #282)."""
        layers = [self._matches(st) for st in stops]
        if any(not ms for ms in layers):
            return None
        best = [(0.0, []) for _ in layers[0]]          # per match: (cost, pieces) to it
        for prev, cur in zip(layers, layers[1:]):
            nxt = []
            for b in cur:
                pick = None
                for a, (cost, segs) in zip(prev, best):
                    if segs is None:
                        continue
                    leg = self._leg(a, b)
                    if leg is not None and (pick is None or cost + leg[1] < pick[0]):
                        pick = (cost + leg[1], segs + leg[0])
                nxt.append(pick if pick is not None else (math.inf, None))
            best = nxt
        done = [b for b in best if b[1] is not None]
        if not done:
            return None
        segs = min(done, key=lambda b: b[0])[1]
        pts = []
        for ln, a, b in segs:
            sp = self.spline(ln)
            n = max(2, int(math.ceil((b - a) / ROUTE_STEP)) + 1)
            for i in range(n):
                q = list(sp.point(a + (b - a) * i / (n - 1))[:2])
                if not pts or math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) > 1e-9:
                    pts.append(q)
        return pts if len(pts) >= 2 else None

    def speed_limit(self, x, y):
        x = torch.as_tensor(x, dtype=torch.float64)
        y = torch.as_tensor(y, dtype=torch.float64)
        out = []
        for xi, yi in zip(x.reshape(-1).tolist(), y.reshape(-1).tolist()):
            near = self.nearby(xi, yi)
            out.append(self.lanelets[near[0]]["speed_limit"] if near else math.nan)
        return torch.tensor(out, dtype=torch.float64).reshape(x.shape)

    def along_lanelet(self, lane, s, distance):
        """The lanelet and s `distance` on along the following lanelets (SSv2's
        moveAlongLaneletPose on followingLanelets)."""
        lane, s = int(lane), float(s) + float(distance)
        while s > self.length(lane):
            nxt = self.following(lane, 1e-9, include_self=False)
            if not nxt:
                break
            s -= self.length(lane)
            lane = nxt[0]
        return lane, s

    def can_change_lane(self, frm, to):
        v = self.lanelets[int(frm)]
        return int(to) in (v["left"], v["right"])

    def adjacent_lane(self, lane, direction, shift):
        """The lane `shift` lane changes `direction` ("left" | "right") away, or None."""
        lane = int(lane)
        for _ in range(int(shift)):
            lane = self.lanelets[lane][direction]
            if lane is None:
                return None
        return lane

    def collision_s(self, lane, p0, p1):
        return self.spline(lane).collision_s([p0, p1])

    def tangent(self, lane, s):
        tx, ty, _ = self.spline(lane).tangent(float(s))
        return tx, ty
