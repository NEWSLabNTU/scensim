"""FollowTrajectoryAction's lanelet distance in torch (092 K2.3 part b): SSv2's
distance_along_lanelet (follow_trajectory.cpp 172-216) as the scalar port computes it
(follow_trajectory.lanelet_distance), over B rows on the device, with no host read.

The scalar port's route-dependent sums depend only on the two lanelets, so they are tables, built
once per map on the host (RouteTables): one Dijkstra per source over lanelet_route's costs.
A full Dijkstra pops the same nodes in the same order as the scalar's search stopped at its
target, and a popped node's predecessor never changes after, so every target's route is the
scalar's; and since the scalar sums a route's steps in its order, a target's sum is its
predecessor's plus the last step, the same additions in the same order.
"""
import heapq
import math

import torch

from . import follow_trajectory as fta

F64 = torch.float64


class RouteTables:
    """Per pair of lanelets (a, b), indexed by `index[lanelet id]`:

    lon[a, b]: the sum of the route's steps from a to b (a follower's centre-line length, a lane
      change's _lane_change_s), NaN when there is no route or a lane change's s matches nothing;
    lat[a, b]: the sum of its lane changes' offsets (_lane_change_offset), NaN likewise;
    changes[a, b]: whether the route changes lanes (for the tests).
    On the CPU; `to(device)` gives a copy there."""

    def __init__(self, world):
        self.ids = sorted(int(k) for k in world.lanelets)
        self.index = {k: i for i, k in enumerate(self.ids)}
        n = len(self.ids)
        lon = [[math.nan] * n for _ in range(n)]
        lat = [[math.nan] * n for _ in range(n)]
        changes = [[False] * n for _ in range(n)]
        step_s, step_off = {}, {}

        def lane_change(cur, nxt):
            if (cur, nxt) not in step_s:
                step_s[(cur, nxt)] = fta._lane_change_s(world, cur, nxt)
                step_off[(cur, nxt)] = fta._lane_change_offset(world, cur, nxt)
            return step_s[(cur, nxt)], step_off[(cur, nxt)]

        costs = _costs(world)
        for a in self.ids:
            prev, order = _dijkstra(costs, a)
            i = self.index[a]
            sums = {a: (0.0, 0.0, False)}
            for b in order:            # popped order: a predecessor's sums come first
                if b == a:
                    continue
                p = prev[b]
                plon, plat, pch = sums[p]
                if b in (world.lanelets[p].get("following") or []):
                    sums[b] = (plon + world.length(p) if plon is not None else None, plat, pch)
                else:
                    s, o = lane_change(p, b)
                    sums[b] = (None if (plon is None or s is None) else plon + s,
                               None if (plat is None or o is None) else plat + o, True)
            for b, (vlon, vlat, ch) in sums.items():
                j = self.index[b]
                lon[i][j] = math.nan if vlon is None else vlon
                lat[i][j] = math.nan if vlat is None else vlat
                changes[i][j] = ch
        self.lon = torch.tensor(lon, dtype=F64)
        self.lat = torch.tensor(lat, dtype=F64)
        self.changes = torch.tensor(changes)

    @classmethod
    def of(cls, world):
        """The world's tables, built on first use and kept with it: the map is fixed."""
        t = world.__dict__.get("_route_tables")
        if t is None:
            t = world.__dict__["_route_tables"] = cls(world)
        return t


def _costs(world):
    """lanelet_route's graph: per lanelet, its steps [(next, cost)] in the scalar's order
    (followers, then left, then right); route_lc's costs on a map with lanelet2's lengths, the
    centre lines' on a polyline world."""
    lengths = all(v.get("routing_length") is not None for v in world.lanelets.values())
    out = {}
    for k, v in world.lanelets.items():
        k = int(k)
        if lengths:
            steps = [(int(f), (world.routing_length(k) + world.routing_length(f)) / 2.0)
                     for f in v.get("following") or []]
        else:
            steps = [(int(f), (world.length(k) + world.length(f)) / 2.0)
                     for f in v.get("following") or []]
        steps += [(int(n), fta.LANE_CHANGE_COST) for n in (v.get("left"), v.get("right"))
                  if n is not None]
        out[k] = steps
    return out


def _dijkstra(costs, a):
    """The scalar's search from `a` (route_lc's on a map with lanelet2's lengths: `<` relaxes,
    the heap orders by (cost, lanelet)), run to the end: (predecessors, popped order)."""
    dist, prev, todo, order, done = {a: 0.0}, {}, [(0.0, a)], [], set()
    while todo:
        d, u = heapq.heappop(todo)
        if d > dist[u] or u in done:
            continue
        done.add(u)
        order.append(u)
        for n, c in costs[u]:
            nd = d + c
            if n not in dist or nd < dist[n]:
                dist[n], prev[n] = nd, u
                heapq.heappush(todo, (nd, n))
    return prev, order


# --- the match: nearbyLaneletIds and toLaneletPose as world_lanelet computes them ---------------

from .catmull import (EPS, MATCHING_DISTANCE, NEARBY_COUNT, NEARBY_DISTANCE, TOL,  # noqa: E402
                      YAW_THRESHOLD, _inside)

CELL = 4.0                      # m: the candidate grid's cell
REACH = NEARBY_DISTANCE + 1e-6  # m: a cell's candidates reach this far past it (exact superset)
_T27 = 134217729.0              # ldexp(1, 27) + 1: Python's hypot splits with it
_TWO_PI = 2 * math.pi
_YAW_HI = math.pi - YAW_THRESHOLD
_HALF_ROOT3 = 0.5 * math.sqrt(3.0)


def _split(x):
    t = x * _T27
    hi = t - (t - x)
    return hi, x - hi


def py_hypot(x, y):
    """Python 3.10's math.hypot(x, y) (mathmodule.c's vector_norm of two, the scaled sum of
    squares with its compensation and one correction step), which world_lanelet's offset and
    distances call; finite arguments (a lanelet's geometry)."""
    ax, ay = x.abs(), y.abs()
    mx = torch.maximum(ax, ay)
    e = ((mx.view(torch.int64) >> 52) & 0x7ff) - 1022            # frexp's exponent
    scale = ((1023 - e) << 52).view(F64)                          # ldexp(1, -e)
    csum = torch.ones_like(mx)
    f1, f2, f3 = torch.zeros_like(mx), torch.zeros_like(mx), torch.zeros_like(mx)
    for v in (ax, ay):
        hi, lo = _split(v * scale)
        w = hi * hi
        old, csum = csum, csum + w
        f1 = f1 + ((old - csum) + w)
        w = 2.0 * hi * lo
        old, csum = csum, csum + w
        f2 = f2 + ((old - csum) + w)
        f3 = f3 + lo * lo
    h = torch.sqrt(csum - 1.0 + (f1 + f2 + f3))
    hi, lo = _split(h)
    for w, which in ((-hi * hi, 1), (-2.0 * hi * lo, 2), (-lo * lo, 3)):
        old, csum = csum, csum + w
        if which == 1:
            f1 = f1 + ((old - csum) + w)
        elif which == 2:
            f2 = f2 + ((old - csum) + w)
        else:
            f3 = f3 + ((old - csum) + w)
    w = csum - 1.0 + (f1 + f2 + f3)
    out = (h + w / (2.0 * h)) / scale
    return torch.where(mx == 0.0, mx, out)


def _pow(x, p):
    """Python's float ** p (C's pow), which torch.pow matches only with a tensor exponent (a
    scalar 3 is x * x * x)."""
    return torch.pow(x, torch.full_like(x, p))


def _wrap(a):
    """catmull._wrap: (a + pi) % (2 pi) - pi with Python's %."""
    v = a + math.pi
    m = torch.fmod(v, _TWO_PI)
    m = torch.where((m != 0.0) & (m < 0.0), m + _TWO_PI, m)
    return m - math.pi


class Geometry:
    """A map's lanelets packed for the device, built once per map (`of`):

    curves [K, C, 2, 4]: each centre line's Hermite coefficients (x and y: a, b, c, d), padded
      (valid `curve_ok`), `clen` their lengths, `acc` the running sum before each (the scalar's
      order), `length` the spline's, `last_base` length less the last curve's;
    cells [nx * ny, M]: per grid cell, the lanelets (indices, ascending, -1 padded) that can be
      within NEARBY_DISTANCE of a point in it: a lanelet near its edges or containing its centre;
      pair [nx * ny, M] each one's (cell, lanelet) pair, whose near edges `near` [P, Mn, 2, 2]
      and right-hand parity (`brk` [P, Mb], `base` [P]) _poly_dist reads;
    crosswalk [K], no_subtype [K]: nearby's filters."""

    def __init__(self, world, tables=None):
        t = tables or RouteTables.of(world)
        self.ids, self.index = t.ids, t.index
        K = len(self.ids)
        polys = [world._polys.get(k) for k in self.ids]
        splines = [world.spline(k) for k in self.ids]
        C = max(len(sp.curves) for sp in splines)
        curves = [[[[0.0] * 4, [0.0] * 4]] * C for _ in range(K)]
        clen = [[1.0] * C for _ in range(K)]
        acc = [[math.inf] * C for _ in range(K)]
        curve_ok = [[False] * C for _ in range(K)]
        length, last_base, ncurves = [], [], []
        for i, sp in enumerate(splines):
            a = 0.0
            for j, c in enumerate(sp.curves):
                curves[i][j] = [list(c.c[0]), list(c.c[1])]
                clen[i][j] = c.length
                acc[i][j] = a
                curve_ok[i][j] = True
                a += c.length
            length.append(sp.length)
            last_base.append(sp.length - sp.lengths[-1])
            ncurves.append(len(sp.curves))
        self.curves = torch.tensor(curves, dtype=F64)
        self.clen = torch.tensor(clen, dtype=F64)
        self.acc = torch.tensor(acc, dtype=F64)
        self.curve_ok = torch.tensor(curve_ok)
        self.length = torch.tensor(length, dtype=F64)
        self.last_base = torch.tensor(last_base, dtype=F64)
        self.last = torch.tensor(ncurves) - 1
        sub = [world.lanelets[k].get("subtype") for k in self.ids]
        self.crosswalk = torch.tensor([s == "crosswalk" for s in sub])
        self.no_subtype = torch.tensor([s is None for s in sub])
        self._cells(polys)

    def _cells(self, polys):
        boxes = [(min(x for x, _ in p), min(y for _, y in p), max(x for x, _ in p),
                  max(y for _, y in p)) for p in polys if p]
        if not boxes:
            self.x0 = self.y0 = 0.0
            self.nx = self.ny = 1
            self.cells = torch.full((1, 1), -1, dtype=torch.int64)
            self.pair = self.cells.clone()
            self.near = torch.zeros(1, 1, 2, 2, dtype=F64)
            self.near_ok = torch.zeros(1, 1, dtype=torch.bool)
            self.brk = torch.full((1, 1), -math.inf, dtype=F64)
            self.base = torch.zeros(1, dtype=torch.int64)
            return
        self.x0 = min(b[0] for b in boxes) - 2 * CELL
        self.y0 = min(b[1] for b in boxes) - 2 * CELL
        self.nx = int(math.ceil((max(b[2] for b in boxes) + 2 * CELL - self.x0) / CELL)) + 1
        self.ny = int(math.ceil((max(b[3] for b in boxes) + 2 * CELL - self.y0) / CELL)) + 1
        lists = [[] for _ in range(self.nx * self.ny)]
        for i, p in enumerate(polys):
            if not p:
                continue
            hit = set()
            for a, b in zip(p, p[1:] + p[:1]):       # cells near an edge: its box, widened
                cx0 = int(math.floor((min(a[0], b[0]) - REACH - self.x0) / CELL))
                cx1 = int(math.floor((max(a[0], b[0]) + REACH - self.x0) / CELL))
                cy0 = int(math.floor((min(a[1], b[1]) - REACH - self.y0) / CELL))
                cy1 = int(math.floor((max(a[1], b[1]) + REACH - self.y0) / CELL))
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        hit.add((cx, cy))
            xs, ys = [q[0] for q in p], [q[1] for q in p]
            for cx in range(int((min(xs) - self.x0) // CELL), int((max(xs) - self.x0) // CELL) + 1):
                for cy in range(int((min(ys) - self.y0) // CELL),
                                int((max(ys) - self.y0) // CELL) + 1):
                    if (cx, cy) not in hit and _inside(self.x0 + (cx + 0.5) * CELL,
                                                       self.y0 + (cy + 0.5) * CELL, p):
                        hit.add((cx, cy))        # a cell no edge comes near: all inside
            for cx, cy in hit:
                if 0 <= cx < self.nx and 0 <= cy < self.ny:
                    lists[cx * self.ny + cy].append(i)
        M = max(1, max(len(v) for v in lists))
        self.cells = torch.tensor([sorted(v) + [-1] * (M - len(v)) for v in lists])
        # per (cell, lanelet) pair: the edges near the cell (their box within REACH), whose
        # crossings and distances are computed; the parity of the crossings of the edges wholly
        # right of it is the parity of their endpoints above the point (an edge straddles y iff
        # one endpoint is above): those above the cell's band (`base`), and the y values of odd
        # multiplicity within it (`brk`), exact comparisons only
        pair = torch.full(self.cells.shape, -1, dtype=torch.int64)
        near, brk, base = [], [], []
        for cell, ids in enumerate(self.cells.tolist()):
            cx, cy = divmod(cell, self.ny)
            X0, Y0 = self.x0 + cx * CELL, self.y0 + cy * CELL
            X1, Y1 = X0 + CELL, Y0 + CELL
            for m, i in enumerate(ids):
                if i < 0:
                    continue
                p = polys[i]
                ne, ys = [], {}
                for a, b in zip(p, p[1:] + p[:1]):
                    if (max(a[0], b[0]) >= X0 - REACH and min(a[0], b[0]) <= X1 + REACH
                            and max(a[1], b[1]) >= Y0 - REACH and min(a[1], b[1]) <= Y1 + REACH):
                        ne.append([list(a), list(b)])
                    elif min(a[0], b[0]) > X1 + REACH:
                        ys[a[1]] = ys.get(a[1], 0) + 1
                        ys[b[1]] = ys.get(b[1], 0) + 1
                odd = [y for y, k in ys.items() if k % 2]
                pair[cell, m] = len(near)
                near.append(ne)
                brk.append([y for y in odd if Y0 - REACH <= y <= Y1 + REACH])
                base.append(sum(1 for y in odd if y > Y1 + REACH) % 2)
        Mn = max(1, max((len(v) for v in near), default=1))
        Mb = max(1, max((len(v) for v in brk), default=1))
        z = [[0.0, 0.0], [0.0, 0.0]]
        self.pair = pair
        self.near = torch.tensor([v + [z] * (Mn - len(v)) for v in near] or [[z]], dtype=F64)
        self.near_ok = torch.tensor([[True] * len(v) + [False] * (Mn - len(v)) for v in near]
                                    or [[False]])
        self.brk = torch.tensor([v + [-math.inf] * (Mb - len(v)) for v in brk] or [[-math.inf]],
                                dtype=F64)
        self.base = torch.tensor(base or [0], dtype=torch.int64)

    @classmethod
    def of(cls, world):
        g = world.__dict__.get("_ldt_geometry")
        if g is None:
            g = world.__dict__["_ldt_geometry"] = cls(world)
        return g

    def to(self, device):
        """The tensors on `device` (a shallow copy)."""
        out = object.__new__(Geometry)
        for k, v in self.__dict__.items():
            setattr(out, k, v.to(device) if isinstance(v, torch.Tensor) else v)
        return out


def _poly_dist(g, pairs, px, py):
    """catmull._poly_dist of points [Q] to the lanelets of their cell's `pairs` [Q, M] (-1:
    none, inf), where it can be at most NEARBY_DISTANCE: 0 inside the polygon (the ray cast's
    parity), else the nearest edge's _seg_dist; a distance above REACH may come out as inf."""
    ok = pairs >= 0
    pi = pairs.clamp(min=0)
    e = g.near[pi]                                     # [Q, M, Mn, 2, 2]
    eok = g.near_ok[pi] & ok[..., None]
    ax, ay, bx, by = e[..., 0, 0], e[..., 0, 1], e[..., 1, 0], e[..., 1, 1]
    X, Y = px[:, None, None], py[:, None, None]
    straddle = (ay > Y) != (by > Y)
    den = torch.where(straddle, by - ay, torch.ones_like(by))
    cross = straddle & (X < ax + (Y - ay) * (bx - ax) / den) & eok
    right = (g.brk[pi] > Y).sum(-1) + g.base[pi]
    inside = ((cross.sum(-1) + right) % 2) == 1
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    pos = L2 > 0
    t = torch.where(pos, (((X - ax) * dx + (Y - ay) * dy)
                          / torch.where(pos, L2, torch.ones_like(L2))).clamp(0.0, 1.0),
                    torch.zeros_like(L2))
    d = py_hypot(X - ax - t * dx, Y - ay - t * dy)
    d = torch.where(eok, d, torch.full_like(d, math.inf)).min(-1).values
    d = torch.where(inside, torch.zeros_like(d), d)
    return torch.where(ok, d, torch.full_like(d, math.inf))


def nearby(g, px, py, crosswalk):
    """LaneletWorld.nearby of points [Q] (crosswalk [Q]: include crosswalks): the up to
    NEARBY_COUNT lanelets, in the scalar's order, as [Q, NEARBY_COUNT] indices (-1: none). The
    five nearest by (distance, id) among the cell's candidates, those of a filtered subtype
    dropped after the cut (they take a place), then those within NEARBY_DISTANCE."""
    cx = torch.floor((px - g.x0) / CELL).long()
    cy = torch.floor((py - g.y0) / CELL).long()
    inside = (cx >= 0) & (cx < g.nx) & (cy >= 0) & (cy < g.ny)
    cell = torch.where(inside, cx * g.ny + cy, torch.zeros_like(cx))
    lanes = g.cells[cell]                                       # [Q, M], ascending ids
    lanes = torch.where(inside[:, None], lanes, torch.full_like(lanes, -1))
    pairs = torch.where(inside[:, None], g.pair[cell], torch.full_like(lanes, -1))
    d = _poly_dist(g, pairs, px, py)
    M = lanes.shape[1]
    # rank by (distance, id): the candidates ascend by id, so a tie goes to the earlier column
    di, dj = d[:, :, None], d[:, None, :]
    col = torch.arange(M, device=px.device)
    before = (dj < di) | ((dj == di) & (col[None, None, :] < col[None, :, None]))
    rank = before.sum(-1)                                       # [Q, M]
    near = d <= NEARBY_DISTANCE                                 # inf (no candidate) is never
    keep = near & (rank < NEARBY_COUNT)
    li = lanes.clamp(min=0)
    drop = (g.crosswalk[li] & ~crosswalk[:, None]) | g.no_subtype[li]
    keep = keep & ~drop
    out = torch.full((px.shape[0], NEARBY_COUNT + 1), -1, dtype=torch.int64, device=px.device)
    slot = torch.where(keep, rank, torch.full_like(rank, NEARBY_COUNT))
    out.scatter_(1, slot, torch.where(keep, lanes, torch.full_like(lanes, -1)))
    return out[:, :NEARBY_COUNT]


def _filter01(v, ok):
    """catmull._filter(values, 0, 1) of one candidate root: (value, kept)."""
    inr = (0.0 <= v) & (v <= 1.0)
    hi = ~inr & ((v - 1.0).abs() <= TOL)
    lo = ~inr & ~hi & ((v - 0.0).abs() <= TOL)
    out = torch.where(hi, torch.ones_like(v), torch.where(lo, torch.zeros_like(v), v))
    return out, ok & (inr | hi | lo)


def _approx0(a):
    return (a - 0.0).abs() <= TOL


def _roots(a, b, c, d):
    """catmull's collisions roots: _cubic(a, b, c, d, 0, 1), or [0.0] when all four are 0
    (within TOL): three candidates [..., 3] and whether each is a root."""
    one = torch.ones_like(a)
    allz = _approx0(a) & _approx0(b) & _approx0(c) & _approx0(d)
    quad = ~allz & _approx0(a)
    # _quadratic(b, c, d): _linear(c, d) when b ~ 0
    lin = quad & _approx0(b)
    lin_ok = lin & ~_approx0(c)
    r_lin = -d / torch.where(lin_ok, c, one)
    q_ok = quad & ~lin
    bq = torch.where(q_ok, b, one)
    disc = c * c - 4 * b * d
    d0 = q_ok & _approx0(disc)
    d2 = q_ok & ~_approx0(disc) & ~(disc < 0)
    r = torch.sqrt(torch.where(d2, disc, torch.zeros_like(disc)))
    r_d0 = -c / (2 * bq)
    r_q1 = (-c - r) / (2 * bq)
    r_q2 = (-c + r) / (2 * bq)
    # _monic_cubic(b / a, c / a, d / a)
    cub = ~allz & ~quad
    aa = torch.where(cub, a, one)
    A0, B0, C0 = b / aa, c / aa, d / aa
    q = (A0 * A0 - 3 * B0) / 9
    rr = (A0 * (2 * A0 * A0 - 9 * B0) + 27 * C0) / 54
    q3 = q * q * q
    trig = cub & (rr * rr <= q3 + TOL)
    trig_ok = trig & ~(q3 <= 0)
    q3s = torch.where(trig_ok, q3, one)
    th = torch.acos((rr / torch.sqrt(q3s)).clamp(-1.0, 1.0))
    sq = torch.sqrt(torch.where(trig_ok, q, one))
    t1 = -2 * sq * torch.cos(th / 3) - A0 / 3
    t2 = -2 * sq * torch.cos((th + _TWO_PI) / 3) - A0 / 3
    t3 = -2 * sq * torch.cos((th - _TWO_PI) / 3) - A0 / 3
    card = cub & ~trig
    disc3 = torch.where(card, rr * rr - q3, torch.zeros_like(q3))
    real = -_pow(rr.abs() + torch.sqrt(disc3), 1.0 / 3.0)
    A = torch.where(rr < 0, -real, real)
    Bc = torch.where(_approx0(A), torch.zeros_like(A), q / torch.where(_approx0(A), one, A))
    imag = _HALF_ROOT3 * (A - Bc)
    two = card & _approx0(imag)
    c1 = (A + Bc) - A0 / 3
    c2 = -0.5 * (A + Bc) - A0 / 3
    zero = torch.zeros_like(a)
    v1 = torch.where(allz, zero, torch.where(lin, r_lin, torch.where(
        d0, r_d0, torch.where(q_ok, r_q1, torch.where(trig, t1, c1)))))
    k1 = allz | lin_ok | d0 | d2 | trig_ok | card
    v2 = torch.where(q_ok, r_q2, torch.where(trig, t2, c2))
    k2 = d2 | trig_ok | two
    v3 = t3
    k3 = trig_ok
    out, kept = [], []
    for v, k in ((v1, k1), (v2, k2), (v3, k3)):    # all zero: the root 0.0, which the filter keeps
        fv, fk = _filter01(v, k)
        out.append(fv)
        kept.append(fk)
    return torch.stack(out, -1), torch.stack(kept, -1)


def _with_nan(num, den):
    """catmull.collisions' num / den, inf or NaN as it writes them when den is 0."""
    safe = torch.where(den != 0, den, torch.ones_like(den))
    alt = torch.where(num != 0, torch.copysign(torch.full_like(num, math.inf), num),
                      torch.full_like(num, math.nan))
    return torch.where(den != 0, num / safe, alt)


def _cubic_at(k, t):
    """Hermite's a t**3 + b t t + c t + d of coefficients k [..., 4] at t."""
    return k[..., 0] * _pow(t, 3.0) + k[..., 1] * t * t + k[..., 2] * t + k[..., 3]


def s_value(g, lanes, x, y, yaw, threshold=MATCHING_DISTANCE):
    """Spline.s_value(x, y, yaw, threshold) on lanelets `lanes` [Q, L] (x, y, yaw [Q]): s
    [Q, L] and whether there is one. The first curve whose collisions are not empty, its
    smallest parameter, as acc + t * length."""
    li = lanes.clamp(min=0)
    ey0, ey1 = -torch.sin(yaw), torch.cos(yaw)
    p0x, p0y = x + threshold * ey0, y + threshold * ey1
    p1x, p1y = x - threshold * ey0, y - threshold * ey1
    ex, ey = (p1x - p0x)[:, None, None], (p1y - p0y)[:, None, None]
    fx, fy = p0x[:, None, None], p0y[:, None, None]
    cv = g.curves[li]                                   # [Q, L, C, 2, 4]
    kx, ky = cv[..., 0, :], cv[..., 1, :]
    a = ky[..., 0] * ex - kx[..., 0] * ey
    b = ky[..., 1] * ex - kx[..., 1] * ey
    c = ky[..., 2] * ex - kx[..., 2] * ey
    d = ky[..., 3] * ex - kx[..., 3] * ey - ex * fy + ey * fx
    ts, ok = _roots(a, b, c, d)                         # [Q, L, C, 3]
    px = _cubic_at(kx[..., None, :], ts)
    py = _cubic_at(ky[..., None, :], ts)
    tx = _with_nan(px - fx[..., None], ex[..., None])
    ty = _with_nan(py - fy[..., None], ey[..., None])
    inx, iny = (0 <= tx) & (tx <= 1), (0 <= ty) & (ty <= 1)
    loose = ((tx - ty).abs() > EPS) | torch.isnan(tx) | torch.isnan(ty)
    hit = ok & torch.where(loose, inx | iny, inx & iny)
    tmin = torch.where(hit, ts, torch.full_like(ts, math.inf)).min(-1).values   # [Q, L, C]
    any_c = hit.any(-1) & g.curve_ok[li] & (lanes >= 0)[..., None]
    C = any_c.shape[-1]
    col = torch.arange(C, device=x.device)
    first = torch.where(any_c, col, torch.full_like(col, C)).min(-1).values     # [Q, L]
    found = first < C
    j = first.clamp(max=C - 1)[..., None]
    s = g.acc[li].gather(-1, j)[..., 0] + tmin.gather(-1, j)[..., 0] * g.clen[li].gather(-1, j)[..., 0]
    return s, found


def _curve_t(g, li, s):
    """Spline._t(s) on lanelets li: (curve index, t)."""
    L, base, last = g.length[li], g.last_base[li], g.last[li]
    acc, clen = g.acc[li], g.clen[li]                    # [..., C]
    within = (acc <= s[..., None]) & (s[..., None] < acc + clen) & g.curve_ok[li]
    C = acc.shape[-1]
    col = torch.arange(C, device=s.device)
    first = torch.where(within, col, torch.full_like(col, C)).min(-1).values
    neg, past = s < 0, s >= L
    loop = ~neg & ~past & (first < C)
    i = torch.where(neg, torch.zeros_like(last), torch.where(loop, first, last))
    a_i = acc.gather(-1, first.clamp(max=C - 1)[..., None])[..., 0]
    local = torch.where(neg, s, torch.where(loop, s - a_i, s - base))
    return i, local / clen.gather(-1, i[..., None])[..., 0]


def lanelet_pose(g, lanes, x, y, yaw, threshold=MATCHING_DISTANCE):
    """LaneletWorld.lanelet_pose(x, y, yaw, threshold, lanes) for points [Q] and their lanelets
    [Q, L] in order: (found, lanelet index, s, offset) [Q], the first lanelet that matches."""
    s, found = s_value(g, lanes, x, y, yaw, threshold)
    li = lanes.clamp(min=0)
    s0 = torch.where(found, s, torch.zeros_like(s))
    i, t = _curve_t(g, li, s0)
    cv = g.curves[li].gather(2, i[..., None, None, None].expand(*i.shape, 1, 2, 4))[:, :, 0]
    kx, ky = cv[..., 0, :], cv[..., 1, :]
    tgx = 3 * kx[..., 0] * t * t + 2 * kx[..., 1] * t + kx[..., 2]
    tgy = 3 * ky[..., 0] * t * t + 2 * ky[..., 1] * t + ky[..., 2]
    px, py = _cubic_at(kx, t), _cubic_at(ky, t)
    X, Y, W = x[:, None], y[:, None], yaw[:, None]
    rel = _wrap(W - torch.atan2(tgy, tgx)).abs()
    gate = (YAW_THRESHOLD < rel) & (rel < _YAW_HI)
    ok = found & ~gate
    off = py_hypot(X - px, Y - py)
    off = torch.where((-tgy) * (X - px) + tgx * (Y - py) < 0, -off, off)
    L = ok.shape[1]
    col = torch.arange(L, device=x.device)
    first = torch.where(ok, col, torch.full_like(col, L)).min(-1).values
    hit = first < L
    j = first.clamp(max=L - 1)[:, None]
    return (hit, lanes.gather(1, j)[:, 0], s.gather(1, j)[:, 0], off.gather(1, j)[:, 0])


def match(g, x, y, yaw, crosswalk, chunk=1024):
    """follow_trajectory.lanelet_distance's match(p, yaw) for points [Q]: nearby, then
    lanelet_pose over them; in chunks of `chunk` points (the curves' tensors are [Q, 5, C, 3])."""
    outs = []
    for k in range(0, x.shape[0], chunk):
        sl = slice(k, k + chunk)
        lanes = nearby(g, x[sl], y[sl], crosswalk[sl])
        outs.append(lanelet_pose(g, lanes, x[sl], y[sl], yaw[sl]))
    if not outs:
        e = torch.zeros(0, dtype=F64, device=x.device)
        return e.bool(), e.long(), e, e
    return tuple(torch.cat(c) for c in zip(*outs))


class LaneletDistance:
    """follow_trajectory.lanelet_distance in torch, a Rows `distance`: per row its kind's
    crosswalk flag (`set(r, kind)`); `hypot` the last step's: the scalar port's math.hypot
    (py_hypot), so both engines and the scalar port agree bit for bit. SSv2 calls std::hypot
    (glibc's, torch.hypot), 1 ulp off math.hypot for about 0.2 % of arguments; which form both
    take is pending the user's decision (133, 2026-12-11)."""

    def __init__(self, world, b, device=None, hypot=None):
        self.tables = RouteTables.of(world)
        self.geometry = Geometry.of(world)
        self.device = device
        self.crosswalk = torch.zeros(b, dtype=torch.bool, device=device)
        self.hypot = hypot or py_hypot
        self._dev = {}

    def set(self, r, kind):
        self.crosswalk[r] = kind in ("pedestrian", "misc_object")

    def _on(self, device):
        key = str(device)
        if key not in self._dev:
            self._dev[key] = (self.geometry.to(device), self.tables.lon.to(device),
                              self.tables.lat.to(device))
        return self._dev[key]

    def __call__(self, pos, verts, rows=None):
        B, V = verts.shape[0], verts.shape[1]
        return self.pairs(pos[:, None, :].expand(B, V, 3), verts,
                          self.crosswalk.to(pos.device)[:, None].expand(B, V))

    def pairs(self, a, b, crosswalk):
        """The distance from points a to points b ([..., 3] each; crosswalk [...])."""
        from .follow_trajectory_torch import hypot3
        g, lon_t, lat_t = self._on(a.device)
        shape = a.shape[:-1]
        a, b, cw = a.reshape(-1, 3), b.reshape(-1, 3), crosswalk.reshape(-1)
        yaw = torch.atan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0])
        fh, fl, fs, fo = match(g, a[:, 0], a[:, 1], yaw, cw)
        th, tl, ts, to = match(g, b[:, 0], b[:, 1], yaw, cw)
        fl, tl = fl.clamp(min=0), tl.clamp(min=0)
        fwd = (lon_t[fl, tl] - fs) + ts
        bwd = (lon_t[tl, fl] - ts) + fs
        fok, bok = fwd >= 0.0, bwd >= 0.0
        lon = torch.where(fok & bok, torch.where(fwd > bwd, -bwd, fwd),
                          torch.where(fok, fwd, -bwd))
        lat = (to - fo) + lat_t[fl, tl]
        good = fh & th & (fok | bok) & ~(lon < 0.0) & ~torch.isnan(lat)
        d = b - a
        euclid = hypot3(d[:, 0], d[:, 1], d[:, 2])
        out = torch.where(good, self.hypot(torch.where(good, lon, euclid),
                                           torch.where(good, lat, euclid)), euclid)
        return out.reshape(shape)
