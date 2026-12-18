"""A CPU ego for the batch (roadmap 092, "K11c's spec, completed"): a point mass, its component,
and `aeb_ttc`, the invented emergency-braking ego K11c's search runs against.

- `PointMass` (a backend): a mass along its heading, its wheels at one radius, no steering, no
  tyres; the batch tests' stand-in, promoted. It is neither engine A (aib's PhysX vehicle) nor B
  (the articulation), and results run on it say so. On a scenario's road condition (its
  RoadCondition, `scensim_batch.road`) its force is capped by the road's friction: braking at
  mu m g, drive at mu m g times the driven rear axle's static share (scensim #53, doc-255), so a
  slippery road lengthens a stop. The cap is physics only: the pilot asks as before and finds
  out through what it observes. Without a road condition the force is as asked, as before.
- `Accel` (a component, sim_vehicle_ecu's load_batch resolves its `batch`): the requested
  acceleration as rear-wheel torque, so the point mass accelerates exactly as asked.
- `AebTtc`: holds the ego's initial speed (acceleration 0) until its time to collision with the
  walker falls below `ttc` (1.5 s), then brakes at `decel` (6 m/s^2) to a stop, and keeps
  braking. The time to collision is the box-to-box gap along the ego's heading over its speed,
  counted while the walker's box overlaps the ego's corridor (its width); the walker's own
  motion is not predicted. INVENTED: both numbers are ours, not a fitted or a standard
  system's. The poses it reads are the entities' (the batch's own state, issue 130's frame),
  the ego's unless it is given another (`ego_pose`: its sensors', issue 204). The walker's is
  always the truth: a debug pilot, `aeb_ttc (truth_debug)`, until issue 225.
  `predict="crossing"` (scensim #354, opt-in) is seats' aeb_ttc `predict: crossing`: an
  obstacle beside the corridor moving into it in time counts too (`CrossingBatch`), from the
  lidar's side points or, on the truth, the walker's box.
"""
import math

import numpy as np
import torch
from sim_vehicle_ecu.calibration import G

RADIUS, MASS = 0.35, 1800.0       # the point mass's wheel radius (m) and mass (kg)
TTC, DECEL = 1.5, 6.0             # aeb_ttc's threshold (s) and braking (m/s^2): invented
# predict: crossing (scensim #354), aeb_ttc.py's: invented
CORRIDOR_MARGIN, ZONE = 0.1, 3.0  # m beside the ego's width; m beside that, watched
VLAT_MIN, TRACK_N, TRACK_JUMP = 0.3, 3, 0.5   # m/s toward the corridor; sweeps; m
# the driven rear axle's static share of the load: 1 - the Model 3 RWD spec's com_front_fraction
# (sim_vehicle_spec vehicles/tesla_model3.yaml, 0.47; drive_axle rear, one rear motor)
REAR_SHARE = 1.0 - 0.47


class PointMass:
    """The backend: N point masses (x, y, yaw, v), each along its heading."""

    applies_road = True   # BatchRun hands it each slot's road friction (`road_friction`)
    # the friction its tyres have on the road class table's reference ground, dry: None takes
    # the table's own (asphalt, measured on the Model 3: scensim issue 013)
    tire_friction = None

    def __init__(self, n):
        z = torch.zeros(n, dtype=torch.float64)
        self.x, self.y, self.yaw, self.v, self.ax = (z.clone() for _ in range(5))
        self.force = z.clone()
        self.mu = None        # each slot's road friction; None: no road condition, no cap

    def road_friction(self, mu):
        """Each slot's friction [N] for the next step (None: no road condition)."""
        self.mu = None if mu is None else torch.as_tensor(mu, dtype=torch.float64)

    def reset(self, mask, x, y, yaw, speed):
        for name, val in (("x", x), ("y", y), ("yaw", yaw), ("v", speed)):
            setattr(self, name, torch.where(mask, val, getattr(self, name)))
        self.ax = torch.where(mask, torch.zeros_like(self.ax), self.ax)

    def apply(self, act, velocity=None, gear=None):
        drive = torch.as_tensor(act["drive"], dtype=torch.float64).sum(-1)
        brake = torch.as_tensor(act["brake"], dtype=torch.float64).sum(-1)
        self.force = (drive - brake * torch.sign(self.v)) / RADIUS
        if self.mu is not None:   # what the tyres can carry on this road
            grip = self.mu * MASS * G
            # elementwise bounds (torch 1.8, the gate's apt torch, has no tensor clamp)
            self.force = torch.maximum(torch.minimum(self.force, grip * REAR_SHARE), -grip)

    def advance(self, dt):
        self.ax = self.force / MASS
        self.v = torch.clamp(self.v + self.ax * dt, min=0.0)
        self.x = self.x + self.v * torch.cos(self.yaw) * dt
        self.y = self.y + self.v * torch.sin(self.yaw) * dt

    def state(self):
        w = (self.v / RADIUS)[:, None].expand(-1, 4)
        z = torch.zeros_like(self.v)
        return {"x": self.x, "y": self.y, "yaw": self.yaw, "v": self.v, "yaw_rate": z,
                "accel_x": self.ax, "accel_y": z, "wheel_speeds": w}


class AccelBatch:
    """The component: the requested acceleration as rear-wheel torque (drive or brake)."""
    commands = "autoware"
    truth = ()

    def __init__(self, vehicle, params, seeds):
        self.n = len(seeds)

    def reset_batch(self, mask):
        pass

    def step_batch(self, c, s, dt):
        a = np.where(c["valid"], c["acceleration"], 0.0)
        torque = a * MASS * RADIUS
        drive = np.zeros((self.n, 4))
        brake = np.zeros((self.n, 4))
        drive[:, 2] = drive[:, 3] = np.where(torque > 0, torque / 2, 0.0)
        brake[:, 2] = brake[:, 3] = np.where(torque < 0, -torque / 2, 0.0)
        return {"drive": drive, "brake": brake, "tire_angle": np.zeros(self.n)}


class Accel:   # what load_batch resolves: a class declaring its batch
    batch = AccelBatch


def commands(acceleration):
    """The component's command dict for accelerations [N]."""
    a = np.asarray(acceleration, dtype=float)
    n = len(a)
    return {"acceleration": a, "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.full(n, 2, dtype=np.int64), "valid": np.ones(n, bool)}


def ttc(ego, walker, v):
    """The time to collision (s) of each slot, inf where the walker is not in the ego's
    corridor or is behind its front, 0 where the boxes already overlap along the corridor.
    `ego`, `walker`: (x, y, yaw, cx, length, width) arrays [N]; `v` the ego's speed [N]."""
    ex, ey, eyaw, ecx, el, ew = ego
    wx, wy, wyaw, wcx, wl, ww = walker
    hx, hy = np.cos(eyaw), np.sin(eyaw)
    # the boxes' centres
    ecx_w, ecy_w = ex + ecx * hx, ey + ecx * hy
    wcx_w, wcy_w = wx + wcx * np.cos(wyaw), wy + wcx * np.sin(wyaw)
    dx, dy = wcx_w - ecx_w, wcy_w - ecy_w
    along, across = dx * hx + dy * hy, -dx * hy + dy * hx
    d = wyaw - eyaw
    # the walker box's half extents along and across the ego's heading
    w_along = np.abs(wl / 2 * np.cos(d)) + np.abs(ww / 2 * np.sin(d))
    w_across = np.abs(wl / 2 * np.sin(d)) + np.abs(ww / 2 * np.cos(d))
    in_corridor = np.abs(across) <= ew / 2 + w_across
    gap = along - el / 2 - w_along
    behind = along + w_along < -el / 2
    out = np.full(len(v), math.inf)
    moving = v > 1e-9
    hit = in_corridor & ~behind
    out = np.where(hit & (gap <= 0), 0.0, out)
    ahead = hit & (gap > 0) & moving
    out = np.where(ahead, gap / np.where(moving, v, 1.0), out)
    return out


class CrossingBatch:
    """aeb_ttc.Crossing per slot: each side's nearest-edge point over the last TRACK_N steps in
    the map frame, and the time to collision of one moving into the corridor in time."""

    def __init__(self, n):
        self.n = int(n)
        self.hist = np.zeros((self.n, 2, TRACK_N, 3))   # (t, map x, map y), oldest first
        self.count = np.zeros((self.n, 2), int)
        self.last = np.full((self.n, 2, 2), math.inf)    # (d, gap)

    def reset(self, mask=None):
        mask = np.ones(self.n, bool) if mask is None else np.asarray(mask, bool)
        self.count[mask] = 0
        self.last[mask] = math.inf

    def update(self, t, edges, pose):
        """`t` [N] the step's time, `edges` (d, gap, bx, by) [N, 2] each (inf: none),
        `pose` (x, y, yaw) [N] each: base_link in the map frame."""
        d, gap, bx, by = (np.asarray(a, float) for a in edges)
        px, py, yaw = (np.asarray(a, float)[:, None] for a in pose)
        c, s = np.cos(yaw), np.sin(yaw)
        mx, my = px + bx * c - by * s, py + bx * s + by * c
        none = ~np.isfinite(d)
        prev = self.hist[:, :, -1, 1:]
        jump = (self.count > 0) & (np.hypot(mx - prev[..., 0], my - prev[..., 1]) > TRACK_JUMP)
        self.count[none | jump] = 0
        self.hist = np.roll(self.hist, -1, axis=2)
        tt = np.broadcast_to(np.asarray(t, float)[:, None], d.shape)
        self.hist[:, :, -1] = np.stack([tt, np.where(none, 0.0, mx), np.where(none, 0.0, my)], -1)
        self.count = np.where(none, 0, np.minimum(self.count + 1, TRACK_N))
        self.last = np.stack([d, gap], -1)

    def ttc(self, pose, v):
        """[N]: the smallest time to reach a side's point moving into the corridor in time."""
        v = np.asarray(v, float)[:, None]
        yaw = np.asarray(pose[2], float)[:, None]
        h = self.hist
        dt = h[:, :, -1, 0] - h[:, :, 0, 0]
        ok = (self.count >= TRACK_N) & (dt > 0) & (v > 1e-9)
        with np.errstate(divide="ignore", invalid="ignore"):
            vx = (h[:, :, -1, 1] - h[:, :, 0, 1]) / dt
            vy = (h[:, :, -1, 2] - h[:, :, 0, 2]) / dt
            side = np.array([1.0, -1.0])[None, :]
            vlat = -side * (-vx * np.sin(yaw) + vy * np.cos(yaw))
            d, gap = self.last[..., 0], self.last[..., 1]
            t_reach = gap / v
            hit = ok & (vlat >= VLAT_MIN) & (d / vlat <= t_reach)
        return np.where(hit, t_reach, math.inf).min(axis=1)


def walker_edges(ego, walker):
    """The truth's side_edges: the walker's box as the one obstacle, (d, gap, bx, by) [N, 2]
    (inf where it is not beside the corridor within ZONE, or not ahead). `ego`, `walker` as
    ttc's."""
    ex, ey, eyaw, ecx, el, ew = ego
    wx, wy, wyaw, wcx, wl, ww = walker
    hx, hy = np.cos(eyaw), np.sin(eyaw)
    cx_w, cy_w = wx + wcx * np.cos(wyaw), wy + wcx * np.sin(wyaw)
    dx, dy = cx_w - ex, cy_w - ey                       # from base_link
    bx, by = dx * hx + dy * hy, -dx * hy + dy * hx
    rel = wyaw - eyaw
    w_along = np.abs(wl / 2 * np.cos(rel)) + np.abs(ww / 2 * np.sin(rel))
    w_across = np.abs(wl / 2 * np.sin(rel)) + np.abs(ww / 2 * np.cos(rel))
    half = ew / 2 + CORRIDOR_MARGIN
    gap = bx - w_along - (ecx + el / 2)
    n = len(ex)
    out = [np.full((n, 2), math.inf) for _ in range(2)] + [np.zeros((n, 2)) for _ in range(2)]
    for k, side in enumerate((1.0, -1.0)):
        d = side * by - w_across - half
        m = (d > 0) & (d <= ZONE) & (gap > 0)
        out[0][:, k] = np.where(m, d, math.inf)
        out[1][:, k] = np.where(m, gap, math.inf)
        out[2][:, k] = bx
        out[3][:, k] = by - side * w_across             # the box's near edge
    return tuple(out)


class AebTtc:
    """aeb_ttc over a BatchRun's observation: one acceleration per slot a step."""

    name = "aeb_ttc"
    # the sensors it perceives the walker through (scensim #198): while the run masks `top`
    # (obs["sensor_ok"]["top"] False) it keeps its last decision and starts no new one
    sensors = ("top",)

    def __init__(self, run, walker, ttc_s=TTC, decel=DECEL, ego_pose=None, gap=None,
                 predict=None):
        from .faults import check_policy
        check_policy(run, self.name, self.sensors)
        c = run.c
        self.run, self.ego, self.walker = run, run.ego, walker
        # issue 204: the ego's pose, (x, y, yaw, valid) per slot from the observation (numpy),
        # e.g. its sensors' (search_exec's SensedEgo); None: the batch's own state, the truth
        self.ego_pose = ego_pose
        # issue 225: the obstacle source, a callable obs -> gap (m) ahead per slot (numpy, inf for
        # none), e.g. lidar.CorridorGap, seats' lidar_gap; None: the walker's true box
        self.gap = gap
        self.ttc_s, self.decel = ttc_s, decel
        e, w = c.entities[run.ego], c.entities[walker]
        self.ebox = (e.cx, e.length, e.width)
        self.wbox = (w.cx, w.length, w.width)
        self.braking = np.zeros(c.n, bool)
        # scensim #354: predict "crossing", seats' aeb_ttc predict: crossing; a lidar gap source
        # must be cast with it (CorridorGap(predict="crossing")) to give the side points
        if predict not in (None, "crossing"):
            raise ValueError(f"aeb_ttc predict {predict!r}: crossing, or None")
        if predict is not None and gap is not None and getattr(gap, "predict", None) != predict:
            raise ValueError("aeb_ttc predict crossing on the lidar: its CorridorGap needs "
                             "predict='crossing' too")
        self.predict = predict
        self.crossing = CrossingBatch(c.n) if predict else None

    def reset(self, mask=None):
        mask = np.ones(len(self.braking), bool) if mask is None else np.asarray(mask, bool)
        self.braking[mask] = False
        if self.crossing is not None:
            self.crossing.reset(mask)

    def __call__(self, obs):
        col = lambda k, i: obs[k][:, i].detach().cpu().numpy().astype(float)   # noqa: E731
        n = len(self.braking)
        v = col("v", self.ego)
        if self.ego_pose is None:
            ex, ey, eyaw, valid = (col("x", self.ego), col("y", self.ego), col("yaw", self.ego),
                                   np.ones(n, bool))
        else:     # no pose yet (the filter not started): no new decision on that slot
            ex, ey, eyaw, valid = self.ego_pose(obs)
        if self.gap is not None:     # seats' aeb_ttc: the lidar gap over the speed, no pose
            g = np.asarray(self.gap(obs), float)
            with np.errstate(divide="ignore", invalid="ignore"):
                t = np.where(np.isinf(g), np.inf,
                             np.where(g <= 0, 0.0, np.where(v > 1e-9, g / v, np.inf)))
        else:
            ego = (ex, ey, eyaw, *(np.full(n, float(b)) for b in self.ebox))
            walker = (col("x", self.walker), col("y", self.walker), col("yaw", self.walker),
                      *(np.full(n, float(b)) for b in self.wbox))
            t = ttc(ego, walker, v)
        if self.crossing is not None:
            if self.gap is not None:
                edges = self.gap.edges
            else:
                edges = walker_edges(
                    (ex, ey, eyaw, *(np.full(n, float(b)) for b in self.ebox)),
                    (col("x", self.walker), col("y", self.walker), col("yaw", self.walker),
                     *(np.full(n, float(b)) for b in self.wbox)))
            now = self.run.ctx.t
            now = (now.detach().cpu().numpy().astype(float) if hasattr(now, "detach")
                   else np.full(n, float(now)))
            self.crossing.update(now, edges, (ex, ey, eyaw))
            t = np.minimum(t, self.crossing.ttc((ex, ey, eyaw), v))
        ok = (obs.get("sensor_ok") or {}).get("top")
        seen = (np.ones(n, bool) if ok is None
                else np.asarray(ok.detach().cpu().numpy() if hasattr(ok, "detach") else ok,
                                bool))
        self.braking |= valid & (t < self.ttc_s) & seen
        a = np.where(self.braking & (v > 0), -self.decel, 0.0)
        return commands(a)
