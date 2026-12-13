"""A default pedestrian's lane following in torch (scensim issue 308; roadmap 092): ped_lane's
match and step over rows [Q] on the device, for the torch engines (trajectories
TorchTrajectories). ped_lane is the reference; its docstring cites SSv2.

The map's part is tables built once per map on the host (`LaneTables`), indexed by the lanelet
index of lanelet_distance_torch.Geometry (its `ids` order), which the match returns:

- `chain` [K, M], `before` [K, M]: followingLanelets(lane, 100, true) as LaneletWorld.following
  builds it (the lanelet, then each pick), and the running total the loop compared with the
  distance before it took each pick (-inf for the lanelet itself). following(lane, h) for h <= 100
  is the chain's first entries whose `before` is below h, as the loop's own test;
- `followers` [K, F]: each lanelet's following ids in the map's order (alongLaneletPose's
  canonicalization walks them), -1 padded;
- `length` [K] (LaneletWorld.length), `speed_limit` [K], `last` [K]: no pick (a one-entry
  following, isAtEndOfLanelets' first test).

A step's walk along the route is a loop (canonicalizeLaneletPose's): the eager engine leaves it
when no row is left in it (a host read), the sync-free one runs it to its bound (the chain's
width, the most route lanelets a move can enter) and sets `overflow` past it.
"""
import math

import torch

from . import lanelet_distance_torch as ldt
from . import npc
from . import ped_lane

F64 = torch.float64


class LaneTables:
    def __init__(self, world, geometry=None):
        g = geometry or ldt.Geometry.of(world)
        self.ids, self.index = g.ids, g.index
        idx = self.index
        chains, befores = [], []
        for k in self.ids:
            out, bef = [idx[k]], [-math.inf]
            total, ref = 0.0, int(k)
            while total < ped_lane.ROUTE_HORIZON:       # LaneletWorld.following, line for line
                nxt = world.lanelets[ref]["following"]
                straight = [f for f in nxt if world.lanelets[f]["turn_direction"] == "straight"]
                pick = straight[0] if straight else (nxt[0] if nxt else None)
                if pick is None:
                    break
                bef.append(total)
                total += world.length(pick)
                out.append(idx[pick])
                ref = pick
            chains.append(out)
            befores.append(bef)
        M = max(len(c) for c in chains)
        self.chain = torch.tensor([c + [-1] * (M - len(c)) for c in chains], dtype=torch.int64)
        self.before = torch.tensor([b + [math.inf] * (M - len(b)) for b in befores], dtype=F64)
        self.last = torch.tensor([len(c) == 1 for c in chains])
        fol = [[idx[f] for f in (world.lanelets[k]["following"] or [])] for k in self.ids]
        F = max(1, max(len(f) for f in fol))
        self.followers = torch.tensor([f + [-1] * (F - len(f)) for f in fol], dtype=torch.int64)
        self.length = torch.tensor([float(world.length(k)) for k in self.ids], dtype=F64)
        self.speed_limit = torch.tensor([float(world.lanelets[k]["speed_limit"])
                                         for k in self.ids], dtype=F64)
        self._dev = {}

    @classmethod
    def of(cls, world):
        t = world.__dict__.get("_ped_lane_tables")
        if t is None:
            t = world.__dict__["_ped_lane_tables"] = cls(world)
        return t

    def on(self, device):
        """The tables on `device` (a shallow copy, kept)."""
        key = str(device)
        if key not in self._dev:
            out = object.__new__(LaneTables)
            for k, v in self.__dict__.items():
                if k != "_dev":
                    setattr(out, k, v.to(device) if isinstance(v, torch.Tensor) else v)
            self._dev[key] = out
        return self._dev[key]


def _tangent_point(g, lane, s):
    """Spline.point(s) and Spline.tangent(s) of lanelets `lane` [Q] (indices): (x, y, tx, ty)."""
    i, t = ldt._curve_t(g, lane, s)
    cv = g.curves[lane, i]                               # [Q, 2, 4]
    kx, ky = cv[:, 0, :], cv[:, 1, :]
    x, y = ldt._cubic_at(kx, t), ldt._cubic_at(ky, t)
    tx = 3 * kx[:, 0] * t * t + 2 * kx[:, 1] * t + kx[:, 2]
    ty = 3 * ky[:, 0] * t * t + 2 * ky[:, 1] * t + ky[:, 2]
    return x, y, tx, ty


def match(g, x, y, yaw):
    """ped_lane.match for points [Q]: (on a lanelet, lanelet index, s, offset, rel) [Q]."""
    cw = torch.ones_like(x, dtype=torch.bool)
    hit, lane, s, off = ldt.match(g, x, y, yaw, cw)
    lane = torch.where(hit, lane, torch.zeros_like(lane))
    s = torch.where(hit, s, torch.zeros_like(s))
    _, _, tx, ty = _tangent_point(g, lane, s)
    a = yaw - torch.atan2(ty, tx)
    rel = torch.atan2(torch.sin(a), torch.cos(a))        # ped_lane._wrap
    return hit, lane, s, off, rel


class Step:
    """One ped_lane.step on rows [Q]; `overflow` [] whether a sync-free walk ran past its
    bound."""

    def __init__(self, tables, geometry, device):
        self.t = tables
        self.g = geometry
        self.overflow = torch.zeros((), dtype=torch.bool, device=device)

    def target(self, lane, v, target):
        """ped_lane.target_speed: `target` where not NaN, else the lowest speed limit of
        following(lane, clamp(5 v, 20, 50))."""
        t = self.t
        h = torch.minimum(torch.maximum(v * ped_lane.HORIZON_GAIN,
                                        torch.full_like(v, ped_lane.HORIZON_MIN)),
                          torch.full_like(v, ped_lane.HORIZON_MAX))
        chain = t.chain[lane]                            # [Q, M]
        inc = (chain >= 0) & (t.before[lane] < h[:, None])
        lim = torch.where(inc, t.speed_limit[chain.clamp(min=0)],
                          torch.full_like(t.before[lane], math.inf)).min(1).values
        return torch.where(torch.isnan(target), lim, target)

    def along(self, lane, s, eager):
        """ped_lane.along_route on route following(lane, 100): (lanelet, s)."""
        t = self.t
        route = t.chain[lane]                            # [Q, M]
        cur = lane.clone()
        active = s > t.length[cur]
        bound = route.shape[1] + 1
        for _ in range(bound):
            if eager and not bool(active.any()):
                break
            base = cur.clone()
            found = torch.zeros_like(active)
            for f in range(t.followers.shape[1]):
                nxt = t.followers[base, f]
                inr = active & (nxt >= 0) & (route == nxt[:, None]).any(1)
                s = torch.where(inr, s - t.length[cur], s)
                cur = torch.where(inr, nxt, cur)
                found = found | inr
            end = active & ~found                        # the end of the road: s clamped
            s = torch.where(end, t.length[cur], s)
            active = active & found & (s > t.length[cur])
        self.overflow = self.overflow | active.any()
        return cur, s

    def __call__(self, lane, s, off, rel, v, a, target, cons, dt, eager=True):
        """`cons` [5, Q] (ped_speed.KEYS' order). Returns (lane, s, x, y, yaw, v, a, stopped)."""
        goal = self.target(lane, v, target)
        c = npc.Constraints(*cons.unbind(0))
        v1, a1, _ = npc.dynamic_states(goal, c, v, a, dt)
        d = (v1 + v) / 2.0 * dt
        lane1, s1 = self.along(lane, s + d, eager)
        x, y, tx, ty = _tangent_point(self.g, lane1, s1)
        th = torch.atan2(tx, -ty)                        # the normal: the tangent turned +90
        x = torch.where(off != 0, x + off * torch.cos(th), x)
        y = torch.where(off != 0, y + off * torch.sin(th), y)
        yaw = torch.atan2(ty, tx) + rel
        stopped = self.t.last[lane1] & (self.t.length[lane1] <= s1)
        v1 = torch.where(stopped, torch.zeros_like(v1), v1)
        a1 = torch.where(stopped, torch.zeros_like(a1), a1)
        return lane1, s1, x, y, yaw, v1, a1, stopped
