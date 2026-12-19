"""The batch's lidar (scensim #225): the seats car's ray-cast lidar, cast in torch against the
entities' boxes and the ground, so a batch policy brakes on the evidence seats' pilot brakes on
(`scensim_agent.adapters.aeb_ttc.lidar_gap`), not on another entity's true box.

- `LidarSpec`: the beam grid (channel elevations, columns per turn), the range and the mount
  (base_link <- sensor), from the car's spec (sim_vehicle_spec: `channels`, `vertical_fov`,
  `range`, `rate_hz`, CARLA's `points_per_second`; the sensor kit's mount chain). CARLA's
  ray-cast lidar spreads its points evenly over the turn: points_per_second / rate_hz /
  channels columns, each channel a fixed elevation from vertical_fov's low end to its high end.
- `Lidar.sweep(ego, boxes, valid)`: one sweep per slot. The rays start at the car's TRUE mount
  pose (physics: the sensor rides on the car, whatever the pilot believes) and each keeps its
  nearest hit within range, on any entity's box (its own excluded by the caller) or the flat
  ground (z = 0, as seats' lidar_gap assumes). The points come back in the SENSOR frame, as a
  seats cloud does; a pilot moves them into base_link by the fixed mount (`to_base_link`), and
  into the world, if it needs that, by its own sensed pose (#204), never the true one.
- `corridor_gap`: lidar_gap in torch, per slot; `side_edges`: aeb_ttc.side_edges in torch, per
  slot (predict: crossing, scensim #354).

The sensor knows no walker: a box is a box (a lead car is one more, #227). Seats' lidar has no
noise and no dropoff, so by default neither has this; `range_sigma_m`, `dropout_p` (per point)
and `beam_dropout_p` (per channel and sweep) add them, drawn per slot from a torch Generator
seeded from the slot's seed and the stream "lidar" (as #204's GNSS model), reseeded by
`reset`.

Boxes are [x, y, yaw, cx, cy, length, width, height] per entity: its pose (the entity's, the
batch's state), the box centre's offset from it in its own frame, its size; it stands on the
ground.
"""
import math
from dataclasses import dataclass

import torch

CORRIDOR_MARGIN = 0.1      # m: aeb_ttc.CORRIDOR_MARGIN
GROUND_BAND = 0.2          # m: aeb_ttc.GROUND_BAND
ZONE, REACH = 3.0, 30.0    # m: aeb_ttc.ZONE, aeb_ttc.REACH (predict: crossing)
STREAM = 0x6C696461        # "lida": the lidar's stream id in its slots' keys (seeding.slot_key)


@dataclass(frozen=True)
class LidarSpec:
    elevations_deg: tuple      # per channel, low to high
    columns: int               # per turn
    range_m: float
    mount: tuple               # base_link <- sensor: ((x, y, z), (w, x, y, z))
    azimuth0_rad: float = 0.0  # column 0's azimuth in the sensor frame

    @classmethod
    def from_vehicle(cls, path, name):
        """The spec of sensor `name` of the car at `path` (a sim_vehicle_spec vehicle file)."""
        from sim_vehicle_spec import spec as S
        s = S.sensors(S.load(path))[name]
        if s.get("type") != "lidar":
            raise ValueError(f"{path}: sensor {name!r} is a {s.get('type')}, not a lidar")
        channels = int(s["channels"])
        lo, hi = (float(v) for v in s["vertical_fov"])
        elev = tuple(lo + (hi - lo) * i / (channels - 1) for i in range(channels - 1)) + (hi,)
        pps = float(((s.get("carla") or {}).get("attributes") or {})["points_per_second"])
        columns = pps / float(s["rate_hz"]) / channels
        if abs(columns - round(columns)) > 1e-9:
            raise ValueError(f"{path}: {name}: {pps:g} points/s at {s['rate_hz']} Hz over "
                             f"{channels} channels is {columns:g} columns, not a whole number")
        t, q = s["base_link"]
        return cls(elev, int(round(columns)), float(s["range"]),
                   (tuple(float(v) for v in t), tuple(float(v) for v in q)))


def _rotation(q, dtype, device):
    w, x, y, z = q
    return torch.tensor([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]],
                        dtype=dtype, device=device)


def to_base_link(points, mount):
    """[..., 3] points in the sensor frame moved into base_link by the mount."""
    t, q = mount
    r = _rotation(q, points.dtype, points.device)
    return points @ r.T + torch.tensor(t, dtype=points.dtype, device=points.device)


def corridor_gap(points, hit, cx, length, width, height, margin=CORRIDOR_MARGIN,
                 band=GROUND_BAND):
    """aeb_ttc.lidar_gap per slot: the along-distance (m) from the front bumper to the nearest
    hit ahead of it in the corridor (the width plus `margin` each side) between the ground
    band and the roof, inf where there is none. `points` [N, R, 3] in base_link, `hit` [N, R]."""
    front = cx + length / 2
    half = width / 2 + margin
    x, y, z = points[..., 0], points[..., 1], points[..., 2]
    m = hit & (x > front) & (y.abs() <= half) & (z >= band) & (z <= height)
    inf = torch.full_like(x, math.inf)
    return torch.where(m, x - front, inf).min(dim=-1).values


def side_edges(points, hit, cx, length, width, height, margin=CORRIDOR_MARGIN,
               band=GROUND_BAND, zone=ZONE, reach=REACH):
    """aeb_ttc.side_edges per slot: for the left (column 0) and right (column 1) side, the hit
    beside the corridor nearest its edge within `zone` of it and `reach` ahead: (d, gap, x, y)
    as [N, 2] each, d and gap inf where a side has none. `points` [N, R, 3] in base_link."""
    front = cx + length / 2
    half = width / 2 + margin
    x, y, z = points[..., 0], points[..., 1], points[..., 2]
    base = hit & (x > front) & (x - front <= reach) & (z >= band) & (z <= height)
    out = []
    for side in (1.0, -1.0):
        d = side * y - half
        m = base & (d > 0) & (d <= zone)
        dm = torch.where(m, d, torch.full_like(d, math.inf))
        dv, i = dm.min(dim=-1)
        g = lambda t: t.gather(-1, i[:, None])[:, 0]   # noqa: E731
        none = torch.isinf(dv)
        gap = torch.where(none, torch.full_like(dv, math.inf), g(x) - front)
        out.append((dv, gap, g(x), g(y)))
    return tuple(torch.stack([a[k] for a in out], -1) for k in range(4))


class Lidar:
    """One lidar per slot, all slots at once."""

    def __init__(self, spec, n, dtype=torch.float32, device="cpu", seeds=None, corridor=None,
                 range_sigma_m=0.0, dropout_p=0.0, beam_dropout_p=0.0):
        """`corridor` (cx, length, width, height): cast only the rays that can reach that
        corridor (lidar_gap's) within range; None casts the whole turn."""
        self.spec, self.n, self.dtype, self.device = spec, int(n), dtype, torch.device(device)
        self.sigma, self.dropout, self.beam_dropout = (float(range_sigma_m), float(dropout_p),
                                                       float(beam_dropout_p))
        elev = torch.tensor(spec.elevations_deg, dtype=torch.float64).deg2rad()
        az = spec.azimuth0_rad + torch.arange(spec.columns, dtype=torch.float64) * (
            2 * math.pi / spec.columns)
        e = elev[:, None].expand(len(elev), len(az))             # [C, K] (no meshgrid
        a = az[None, :].expand(len(elev), len(az))               # indexing= in torch 1.8)
        d = torch.stack([e.cos() * a.cos(), e.cos() * a.sin(), e.sin()], -1).reshape(-1, 3)
        channel = torch.arange(len(elev)).repeat_interleave(spec.columns)
        rm = _rotation(spec.mount[1], torch.float64, "cpu")
        if corridor is not None:
            keep = self._reaches(d @ rm.T, corridor)
            d, channel = d[keep], channel[keep]
        self.d_sensor = d.to(dtype=dtype, device=self.device)               # [R, 3]
        self.d_base = (d @ rm.T).to(dtype=dtype, device=self.device)        # [R, 3]
        self.channel = channel.to(self.device)
        self.t_base = torch.tensor(spec.mount[0], dtype=dtype, device=self.device)
        self.seeds = list(seeds) if seeds is not None else list(range(self.n))
        if len(self.seeds) != self.n:
            raise ValueError(f"{len(self.seeds)} seeds for {self.n} slots")
        self.gens: list = [None] * self.n
        self.reset()

    def _reaches(self, d_base, corridor):
        """The rays (directions in base_link) that can end in the corridor within range: those
        pointing at or below the roof's height and within the corridor's azimuths, one column
        of slack each side."""
        cx, length, width, height = (float(v) for v in corridor)
        tx, ty, tz = self.spec.mount[0]
        front, half = cx + length / 2, width / 2 + CORRIDOR_MARGIN
        down = d_base[:, 2] * self.spec.range_m <= height - tz
        reach = (front - tx) if front > tx else 1e-9
        lim = math.atan2(half + abs(ty), reach) + 2 * math.pi / self.spec.columns
        ang = torch.atan2(d_base[:, 1], d_base[:, 0])
        return down & (ang.abs() <= lim) & (d_base[:, 0] > 0)

    @property
    def noisy(self):
        return self.sigma > 0 or self.dropout > 0 or self.beam_dropout > 0

    def reset(self, mask=None, seeds=None):
        """Reseed the slots in `mask` (all when None); `seeds` [n], when given, their new keys (a
        new episode: scensim_batch.seeding.slot_key with STREAM). A slot's generator starts at
        its key's uint64 value."""
        from scensim_batch.seeding import generator_seed
        idx = range(self.n) if mask is None else [i for i, m in enumerate(mask.tolist()) if m]
        if seeds is not None:
            if len(seeds) != self.n:
                raise ValueError(f"{len(seeds)} seeds for {self.n} slots")
            for i in idx:
                self.seeds[i] = int(seeds[i])
        for i in idx:
            g = torch.Generator(device=self.device)
            g.manual_seed(generator_seed(self.seeds[i]))
            self.gens[i] = g

    def sweep(self, ego, boxes, valid):
        """`ego` [N, 3]: base_link's true (x, y, yaw); `boxes` [N, E, 8]; `valid` [N, E].
        Returns (points [N, R, 3] in the sensor frame, hit [N, R])."""
        dt, dev = self.dtype, self.device
        ego, boxes = ego.to(dtype=dt, device=dev), boxes.to(dtype=dt, device=dev)
        valid = valid.to(device=dev)
        c, s = ego[:, 2].cos()[:, None], ego[:, 2].sin()[:, None]               # [N, 1]
        db = self.d_base                                                         # [R, 3]
        dw = torch.stack([c * db[:, 0] - s * db[:, 1], s * db[:, 0] + c * db[:, 1],
                          db[:, 2].expand(len(ego), -1)], -1)                    # [N, R, 3]
        tb = self.t_base
        o = torch.stack([ego[:, 0] + c[:, 0] * tb[0] - s[:, 0] * tb[1],
                         ego[:, 1] + s[:, 0] * tb[0] + c[:, 0] * tb[1],
                         torch.full_like(ego[:, 0], float(tb[2]))], -1)          # [N, 3]
        inf = torch.tensor(math.inf, dtype=dt, device=dev)
        # the ground
        dz = dw[..., 2]
        t_best = torch.where(dz < 0, -o[:, 2:3] / dz.clamp(max=-1e-30), inf)    # [N, R]
        # the boxes, in each box's frame: slabs along its three axes
        bx, by, byaw, bcx, bcy, bl, bw, bh = boxes.unbind(-1)                   # [N, E]
        bc, bs = byaw.cos(), byaw.sin()
        cxw, cyw = bx + bc * bcx - bs * bcy, by + bs * bcx + bc * bcy
        ox, oy = o[:, 0:1] - cxw, o[:, 1:2] - cyw                                # [N, E]
        olx, oly = bc * ox + bs * oy, -bs * ox + bc * oy
        olz = o[:, 2:3] - bh / 2
        dx, dy = dw[..., 0][:, None, :], dw[..., 1][:, None, :]                  # [N, 1, R]
        dlx = bc[..., None] * dx + bs[..., None] * dy                            # [N, E, R]
        dly = -bs[..., None] * dx + bc[..., None] * dy
        dlz = dz[:, None, :].expand_as(dlx)
        near = torch.full_like(dlx, -math.inf)
        far = torch.full_like(dlx, math.inf)
        for oo, dd, h in ((olx, dlx, bl / 2), (oly, dly, bw / 2), (olz, dlz, bh / 2)):
            oo, h = oo[..., None], h[..., None]
            zero = dd == 0
            safe = torch.where(zero, torch.ones_like(dd), dd)
            t1, t2 = (-h - oo) / safe, (h - oo) / safe
            lo, hi = torch.minimum(t1, t2), torch.maximum(t1, t2)
            outside = zero & (oo.abs() > h)
            lo = torch.where(zero, torch.where(outside, inf, -inf), lo)
            hi = torch.where(zero, torch.where(outside, -inf, inf), hi)
            near, far = torch.maximum(near, lo), torch.minimum(far, hi)
        box_hit = (near <= far) & (near > 0) & valid[..., None]
        t_box = torch.where(box_hit, near, inf).min(dim=1).values               # [N, R]
        t_best = torch.minimum(t_best, t_box)
        hit = t_best <= self.spec.range_m
        if self.noisy:
            t_best, hit = self._noise(t_best, hit)
        t = torch.where(hit, t_best, torch.zeros_like(t_best))
        return t[..., None] * self.d_sensor, hit

    def _noise(self, t, hit):
        t, hit = t.clone(), hit.clone()
        R, C = t.shape[1], int(self.channel.max()) + 1
        for i, g in enumerate(self.gens):
            if self.sigma > 0:
                t[i] = t[i] + self.sigma * torch.randn(R, generator=g, dtype=t.dtype,
                                                       device=self.device)
            if self.dropout > 0:
                hit[i] &= torch.rand(R, generator=g, device=self.device) >= self.dropout
            if self.beam_dropout > 0:
                up = torch.rand(C, generator=g, device=self.device) >= self.beam_dropout
                hit[i] &= up[self.channel]
        return t, hit


class CorridorGap:
    """A policy's obstacle sensor: per slot, the gap (m) ahead of the ego's bumper to the nearest
    lidar hit in its corridor (lidar_gap's), inf for none, as numpy. The sweep is cast from the
    ego's TRUE pose in the observation (`x`, `y`, `yaw`: physics, the sensor rides on the car)
    against every other entity's box; nothing else of the observation is read, and no pilot pose
    enters it (lidar_gap is in base_link).

    OPEN (#225): which world frame of the observation matches the cloud seats' pilot reads at
    the same step is not pinned yet; it waits for a seats lidar capture (town01_pedestrian with
    the lidar topic and the truth, GPU1's queue) and a test pinning it. Until then the sweep
    sees the observation's own frame."""

    def __init__(self, run, spec, dtype=torch.float32, device="cpu", seeds=None, predict=None,
                 **noise):
        """`predict` "crossing" (scensim #354): also casts the rays beside the corridor (ZONE
        each side) and keeps each sweep's side_edges in `edges` (numpy (d, gap, x, y), [N, 2]
        each) for AebTtc's crossing tracker."""
        c = run.c
        self.ego = run.ego
        e = c.entities[self.ego]
        self.corridor = (float(e.cx), float(e.length), float(e.width), float(e.height))
        if predict not in (None, "crossing"):
            raise ValueError(f"predict {predict!r}: crossing, or None")
        self.predict, self.edges = predict, None
        cast = self.corridor if predict is None else (
            self.corridor[0], self.corridor[1], self.corridor[2] + 2 * ZONE, self.corridor[3])
        self.others = [i for i in range(len(c.entities)) if i != self.ego]
        self.dims = torch.tensor([[float(getattr(c.entities[i], "cx", 0.0)),
                                   float(getattr(c.entities[i], "cy", 0.0)),
                                   float(c.entities[i].length), float(c.entities[i].width),
                                   float(c.entities[i].height)] for i in self.others],
                                 dtype=dtype)
        self.spec = spec
        self.lidar = Lidar(spec, c.n, dtype=dtype, device=device, seeds=seeds,
                           corridor=cast, **noise)

    def reset(self, mask=None, seeds=None):
        self.lidar.reset(None if mask is None else torch.as_tensor(mask, dtype=torch.bool),
                         seeds)

    def __call__(self, obs):
        dt, dev = self.lidar.dtype, self.lidar.device
        col = lambda k: obs[k].detach().to(dtype=dt, device=dev)   # noqa: E731
        x, y, yaw = col("x"), col("y"), col("yaw")
        ego = torch.stack([x[:, self.ego], y[:, self.ego], yaw[:, self.ego]], -1)
        o = self.others
        n = len(ego)
        d = self.dims.to(device=dev).expand(n, len(o), 5)
        boxes = torch.cat([torch.stack([x[:, o], y[:, o], yaw[:, o]], -1), d], -1)
        pts, hit = self.lidar.sweep(ego, boxes, torch.ones(n, len(o), dtype=torch.bool))
        pb = to_base_link(pts, self.spec.mount)
        gap = corridor_gap(pb, hit, *self.corridor)
        if self.predict is not None:
            self.edges = tuple(t.detach().cpu().numpy().astype(float)
                               for t in side_edges(pb, hit, *self.corridor))
        return gap.detach().cpu().numpy().astype(float)
