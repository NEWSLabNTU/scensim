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
"""
import math

import numpy as np
import torch
from sim_vehicle_ecu.calibration import G

RADIUS, MASS = 0.35, 1800.0       # the point mass's wheel radius (m) and mass (kg)
TTC, DECEL = 1.5, 6.0             # aeb_ttc's threshold (s) and braking (m/s^2): invented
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


class AebTtc:
    """aeb_ttc over a BatchRun's observation: one acceleration per slot a step."""

    name = "aeb_ttc"
    # the sensors it perceives the walker through (scensim #198): while the run masks `top`
    # (obs["sensor_ok"]["top"] False) it keeps its last decision and starts no new one
    sensors = ("top",)

    def __init__(self, run, walker, ttc_s=TTC, decel=DECEL, ego_pose=None, gap=None):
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

    def reset(self, mask=None):
        mask = np.ones(len(self.braking), bool) if mask is None else np.asarray(mask, bool)
        self.braking[mask] = False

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
        ok = (obs.get("sensor_ok") or {}).get("top")
        seen = (np.ones(n, bool) if ok is None
                else np.asarray(ok.detach().cpu().numpy() if hasattr(ok, "detach") else ok,
                                bool))
        self.braking |= valid & (t < self.ttc_s) & seen
        a = np.where(self.braking & (v > 0), -self.decel, 0.0)
        return commands(a)
