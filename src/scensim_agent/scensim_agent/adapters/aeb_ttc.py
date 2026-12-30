"""aeb_ttc on seats (092 E1b row 2): the batch's invented emergency-braking ego as a law that
simple_pilot runs on a seat, so a batch failure (K11c's search) can be replayed against the
same driver.

The batch's `scensim_batch.pointmass.AebTtc`, as written there, holds the ego's initial speed
(acceleration 0) until its time to collision with the walker falls below 1.5 s, then brakes at
6 m/s^2 to a stop and keeps braking. The time to collision is the box-to-box gap along the ego's
heading over its speed, counted while the walker's box overlaps the ego's corridor; the
walker's motion is not predicted. INVENTED: both numbers are the batch's own, not a fitted or
a standard system's. This module is that law, with the same numbers, in pure Python:

- `ttc(ego, walker, v)` is `pointmass.ttc` for one pair of boxes (a test holds them equal);
- `lidar_gap(points, ...)` is the obstacle source a pilot on a seat has: the nearest lidar
  point ahead of the front bumper inside the ego's corridor (its width plus a margin) and
  between a ground band and the roof, in base_link. No truth about the other road users. It
  sees what the car's sensor sees, so a walker behind a van counts only once it leaves the
  van's shadow, where the batch's, reading the walker's pose, counts it at once. Flat ground at
  the ego's wheels is assumed (Town01; a sloped map is an open item);
- `Law` is the longitudinal law: a speed hold toward a target (the record's speed), the brake
  latched at TTC < 1.5 s, then -6 m/s^2 until rest and a hold there;
- `pre_roll_distance(v)`: how far upstream a car from rest must start to be at v when it
  reaches the record's pose (the replay's `--pre-roll` moves the ego's start back by it, since
  a seat spawns every car at rest: issue 175, the spawn velocity an open item).

`predict: crossing` (scensim #354, opt-in; off, the law is the batch's as above) adds what the
corridor alone cannot see: an obstacle beside the corridor that is moving into it. Per side, the
lidar point nearest the corridor's edge within `ZONE` of it and `REACH` ahead (`side_edges`) is
tracked in the map frame over the last sweeps (`Crossing`); one moving toward the corridor at
`VLAT_MIN` or more, whose entry time is within the ego's time to reach it, counts at its gap, so
the latch can close at TTC 1.5 s before the walker steps in. A parked car beside the road does
not move, and is not counted. INVENTED numbers, as the law's.

A truth source (the walker's box from `/scensim/truth/entities`, the batch's own input) is the
debug variant, named `aeb_ttc (truth_debug)` everywhere it appears; it isolates the world and
the car from perception and is refused in an evaluation suite.
"""
import math

TTC, DECEL = 1.5, 6.0         # the batch's (pointmass.TTC, DECEL): s, m/s^2; invented
HOLD = 1.0                    # m/s^2: the brake held at rest, as simple_pilot's HOLD_DECEL
ACCEL_MAX = 2.0               # m/s^2: the speed hold's (and the pre-roll's) most
KP = 2.0                      # (m/s^2) per (m/s): the speed hold's gain
CORRIDOR_MARGIN = 0.1         # m beside the ego's width on each side
GROUND_BAND = 0.2             # m: points below this over the ego's ground plane are ground
PRE_ROLL_MARGIN = 15.0        # m: past v^2 / (2 ACCEL_MAX), for the hold to settle within 0.05
# predict: crossing (scensim #354): invented
PREDICTS = ("crossing",)
ZONE = 3.0                    # m beside the corridor's edge (each side) that is watched
REACH = 30.0                  # m ahead of the front bumper that is watched
VLAT_MIN = 0.3                # m/s toward the corridor: slower is not crossing (a parked car)
TRACK_N = 3                   # sweeps a side's track needs before it counts (0.1 s at 20 Hz)
TRACK_WINDOW = 0.35           # s: the track's span; older samples are dropped
TRACK_JUMP = 0.5              # m: a nearest point that moves more between sweeps is another object


def ttc(ego, walker, v):
    """The time to collision (s): inf where the walker is not in the ego's corridor or is behind
    its front or the ego is at rest, 0 where the boxes already overlap along the corridor.
    `ego`, `walker`: (x, y, yaw, cx, length, width); `v` the ego's speed. pointmass.ttc's."""
    ex, ey, eyaw, ecx, el, ew = ego
    wx, wy, wyaw, wcx, wl, ww = walker
    hx, hy = math.cos(eyaw), math.sin(eyaw)
    ecx_w, ecy_w = ex + ecx * hx, ey + ecx * hy
    wcx_w, wcy_w = wx + wcx * math.cos(wyaw), wy + wcx * math.sin(wyaw)
    dx, dy = wcx_w - ecx_w, wcy_w - ecy_w
    along, across = dx * hx + dy * hy, -dx * hy + dy * hx
    d = wyaw - eyaw
    w_along = abs(wl / 2 * math.cos(d)) + abs(ww / 2 * math.sin(d))
    w_across = abs(wl / 2 * math.sin(d)) + abs(ww / 2 * math.cos(d))
    in_corridor = abs(across) <= ew / 2 + w_across
    gap = along - el / 2 - w_along
    behind = along + w_along < -el / 2
    if not in_corridor or behind:
        return math.inf
    if gap <= 0:
        return 0.0
    if v > 1e-9:
        return gap / v
    return math.inf


def lidar_gap(points, cx, length, width, height, margin=CORRIDOR_MARGIN, band=GROUND_BAND):
    """The along-distance (m) from the ego's front bumper to the nearest point ahead of it in
    its corridor, inf when there is none. `points`: (x, y, z) in base_link (x forward, z up
    from the ground at the rear axle), any iterable or an [N, 3] array."""
    front = cx + length / 2
    half = width / 2 + margin
    best = math.inf
    try:                                    # an [N, 3] numpy array: vectorised
        import numpy as np
        if isinstance(points, np.ndarray):
            if not len(points):
                return math.inf
            x, y, z = points[:, 0], points[:, 1], points[:, 2]
            m = (x > front) & (np.abs(y) <= half) & (z >= band) & (z <= height)
            return float((x[m] - front).min()) if m.any() else math.inf
    except ImportError:
        pass
    for x, y, z in points:
        if x > front and abs(y) <= half and band <= z <= height:
            best = min(best, x - front)
    return best


def cloud_xyz(msg):
    """[N, 3] float x, y, z of a PointCloud2, NaN rows dropped, whatever its other fields
    (acb's semantic lidar mixes float32 with integer fields, which read_points_numpy refuses)."""
    import numpy as np
    from sensor_msgs_py import point_cloud2
    pts = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
    if len(pts) == 0:
        return np.zeros((0, 3))
    return np.stack([np.asarray(pts[k], dtype=float) for k in ("x", "y", "z")], axis=1)


def to_base_link(points, translation, quaternion):
    """An [N, 3] cloud in a sensor's frame moved into base_link by the sensor's mount (TF's
    base_link <- sensor: translation (x, y, z), rotation quaternion (x, y, z, w))."""
    import numpy as np
    x, y, z, w = quaternion
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return np.asarray(points, dtype=float) @ r.T + np.asarray(translation, dtype=float)


def ttc_from_gap(gap, v):
    """The time to collision for a gap ahead at speed v, as `ttc` counts it."""
    if math.isinf(gap):
        return math.inf
    if gap <= 0:
        return 0.0
    return gap / v if v > 1e-9 else math.inf


def side_edges(points, cx, length, width, height, margin=CORRIDOR_MARGIN, band=GROUND_BAND,
               zone=ZONE, reach=REACH):
    """Per side (+1 left, -1 right), the point beside the corridor nearest its edge: (d, gap, x,
    y), `d` its distance (m) from the corridor's edge, `gap` its along-distance from the front
    bumper, (x, y) the point in base_link; a side with no point within `zone` of the edge and
    `reach` ahead, between the ground band and the roof, is absent. `points` as lidar_gap's."""
    import numpy as np
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    front = cx + length / 2
    half = width / 2 + margin
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    base = (x > front) & (x - front <= reach) & (z >= band) & (z <= height)
    out = {}
    for side in (1, -1):
        d = side * y - half
        m = base & (d > 0) & (d <= zone)
        if m.any():
            i = int(np.flatnonzero(m)[np.argmin(d[m])])
            out[side] = (float(d[i]), float(x[i] - front), float(x[i]), float(y[i]))
    return out


class Crossing:
    """predict: crossing's tracker: per side, the nearest-edge point (side_edges') over the last
    sweeps, in the map frame (so the ego's own turning does not look like a crossing), and the
    time to collision it implies."""

    def __init__(self):
        self.tracks = {1: [], -1: []}   # side -> [(t, map x, map y)]
        self.last = {}                  # side -> (d, gap) of the latest sweep
        self.stamp = None

    def reset(self):
        self.__init__()

    def update(self, stamp, edges, pose):
        """One sweep: `stamp` (s) its time (a sweep already seen is ignored), `edges`
        side_edges', `pose` (x, y, yaw) of base_link in the map frame."""
        if stamp is not None and stamp == self.stamp:
            return
        self.stamp = stamp
        px, py, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for side in (1, -1):
            e = edges.get(side)
            tr = self.tracks[side]
            if e is None:
                tr.clear()
                self.last.pop(side, None)
                continue
            d, gap, bx, by = e
            mx, my = px + bx * c - by * s, py + bx * s + by * c
            if tr and math.hypot(mx - tr[-1][1], my - tr[-1][2]) > TRACK_JUMP:
                tr.clear()
            tr.append((stamp, mx, my))
            while tr and stamp - tr[0][0] > TRACK_WINDOW:
                tr.pop(0)
            self.last[side] = (d, gap)

    def vlat(self, side, yaw):
        """A side's track's speed toward the corridor (m/s), None until it holds TRACK_N
        sweeps over a positive span."""
        tr = self.tracks[side]
        if len(tr) < TRACK_N or side not in self.last:
            return None
        dt = tr[-1][0] - tr[0][0]
        if dt <= 0:
            return None
        vx, vy = (tr[-1][1] - tr[0][1]) / dt, (tr[-1][2] - tr[0][2]) / dt
        # toward the corridor: against the side's lateral axis in the map frame
        return -side * (-vx * math.sin(yaw) + vy * math.cos(yaw))

    def ttc(self, pose, v):
        """(ttc, gap): the smallest time to reach a side's point that is moving into the corridor
        in time, (inf, None) for none."""
        best = (math.inf, None)
        if v <= 1e-9:
            return best
        yaw = pose[2]
        for side in self.tracks:
            vlat = self.vlat(side, yaw)
            if vlat is None or vlat < VLAT_MIN:
                continue
            d, gap = self.last[side]
            t_reach = gap / v
            if d / vlat <= t_reach and t_reach < best[0]:
                best = (t_reach, gap)
        return best


class Law:
    """The longitudinal law: hold `target`, then the brake latched below TTC."""

    def __init__(self, target, ttc_s=TTC, decel=DECEL):
        self.target, self.ttc_s, self.decel = float(target), float(ttc_s), float(decel)
        self.braking = False

    def reset(self):
        self.braking = False

    def accel(self, ttc_now, v):
        """The commanded acceleration (m/s^2) for the TTC now and the speed v."""
        self.braking = self.braking or ttc_now < self.ttc_s
        if self.braking:
            return -self.decel if v > 0 else -HOLD
        return max(-self.decel, min(ACCEL_MAX, KP * (self.target - v)))


def pre_roll_distance(v):
    """How far before the record's pose a car from rest starts, to be at v there (m)."""
    return v * v / (2 * ACCEL_MAX) + PRE_ROLL_MARGIN if v > 0 else 0.0


def pre_roll_time(v, dt=1.0 / 30):
    """How long the law's hold takes from rest over pre_roll_distance(v) (s): a point mass at
    the law's own acceleration, stepped at simple_pilot's rate. The replay shifts every
    SimulationTimeCondition by it."""
    d = pre_roll_distance(v)
    law, x, s, t = Law(target=v), 0.0, 0.0, 0.0
    while x < d:
        s = max(s + law.accel(math.inf, s) * dt, 0.0)
        x += s * dt
        t += dt
    return t


# --- the mode simple_pilot runs (its config's `aeb_ttc:` block) -----------------------------

SOURCES = ("lidar", "truth_debug")
# the Tesla Model 3's spec (sim_vehicle_spec), base_link at the rear axle: what a pilot without
# its spec uses, as simple_pilot's FALLBACK geometry
FALLBACK_GEOMETRY = {"wheel_base": 2.875, "wheel_tread": 1.580, "front_overhang": 0.841,
                     "rear_overhang": 0.977, "left_overhang": 0.254, "right_overhang": 0.254,
                     "vehicle_height": 1.443}


def box_of(geometry):
    """(cx, length, width, height) of the car's box in base_link from a spec's `geometry`, as
    Autoware's vehicle_info derives them."""
    g = {**FALLBACK_GEOMETRY, **{k: v for k, v in (geometry or {}).items() if v is not None}}
    length = g["rear_overhang"] + g["wheel_base"] + g["front_overhang"]
    front = g["wheel_base"] + g["front_overhang"]
    width = g["wheel_tread"] + g["left_overhang"] + g["right_overhang"]
    return (front - length / 2, length, width, g["vehicle_height"])


class Mode:
    """simple_pilot's aeb_ttc mode: the law over the source's time to collision; the pilot keeps
    its route and steering. `events` records each brake onset (time, gap, ttc, speed)."""

    def __init__(self, cfg, geometry=None):
        cfg = dict(cfg or {})
        self.source = cfg.get("source", "lidar")
        if self.source not in SOURCES:
            raise ValueError(f"aeb_ttc source {self.source!r}: lidar or truth_debug (v2x is not "
                             f"built)")
        self.label = f"aeb_ttc ({self.source})"
        self.truth_domain = cfg.get("truth_domain")
        if self.truth_domain is not None and self.source != "truth_debug":
            raise ValueError(f"aeb_ttc truth_domain is for source truth_debug only (a debug "
                             f"pilot), not {self.source}")
        self.predict = cfg.get("predict")
        if self.predict is not None and self.predict not in PREDICTS:
            raise ValueError(f"aeb_ttc predict {self.predict!r}: crossing, or leave it out")
        if self.predict is not None and self.source != "lidar":
            raise ValueError(f"aeb_ttc predict {self.predict} is built for source lidar only, "
                             f"not {self.source}")
        if self.predict is not None:
            self.label = f"aeb_ttc ({self.source}, predict {self.predict})"
        self.crossing = Crossing() if self.predict == "crossing" else None
        self.target_spec = cfg.get("target_speed", "$ego_speed")
        self.ttc_s = float(cfg.get("ttc_s", TTC))
        self.decel = float(cfg.get("decel", DECEL))
        self.walker = cfg.get("walker", "walker")
        # acb's lidar on CARLA, in the sensor's frame (moved into base_link by TF's mount)
        self.lidar_topic = cfg.get("lidar_topic", "/sensing/lidar/top/pointcloud_before_sync")
        self.box = box_of(geometry)
        self.law = Law(0.0, self.ttc_s, self.decel)
        self.events = []
        self.corridor_gap = math.inf    # the last sweep's lidar_gap (diagnostics, #411)
        self.yaw = None                 # the last sweep's heading (the crossing track's speed)

    @property
    def braking(self):
        return self.law.braking

    def target(self, parameters, run_dir=None):
        """The hold's speed: a number, or `$name` from the episode's parameters, else from the
        run's <run_dir>/resolved.yaml (scenario.parameters), since the relay's reset carries
        the pose only; a `lifetime: run` pilot has the run's directory."""
        t = self.target_spec
        if not (isinstance(t, str) and t.startswith("$")):
            return float(t)
        name = t[1:]
        if name in (parameters or {}):
            return float(parameters[name])
        where = "the episode's parameters"
        if run_dir:
            import os
            import yaml
            path = os.path.join(run_dir, "resolved.yaml")
            where += f" and {path}"
            try:
                with open(path) as f:
                    params = ((yaml.safe_load(f) or {}).get("scenario") or {}).get(
                        "parameters") or {}
            except OSError:
                params = {}
            if name in params:
                return float(params[name])
        raise KeyError(f"aeb_ttc target_speed {t}: no parameter {name} in {where} (a "
                       f"`lifetime: run` pilot reads the run's resolved.yaml)")

    def reset(self, parameters, run_dir=None):
        self.law = Law(self.target(parameters, run_dir), self.ttc_s, self.decel)
        self.events = []
        self.corridor_gap, self.yaw = math.inf, None
        if self.crossing is not None:
            self.crossing.reset()

    def lidar_ttc(self, points, stamp, pose, v):
        """The lidar source's (ttc, gap): the corridor's nearest point (lidar_gap's), and with
        predict: crossing the sides' crossing points too, whichever comes first. `points` in
        base_link, `stamp` the sweep's time, `pose` base_link's (x, y, yaw) in the map frame."""
        gap = lidar_gap(points, *self.box)
        self.corridor_gap = gap
        self.yaw = None if pose is None else pose[2]
        best = (ttc_from_gap(gap, v), gap)
        if self.crossing is not None and pose is not None:
            self.crossing.update(stamp, side_edges(points, *self.box), pose)
            t, g = self.crossing.ttc(pose, v)
            if t < best[0]:
                best = (t, g)
        return best

    def diagnostics(self, ttc_now, gap):
        """What the law saw this frame, for the lockstep log (scensim #411): the source's time
        to collision and gap, the corridor's own gap (lidar), the latch, and with predict:
        crossing each side's track (`d` from the corridor's edge, `gap` ahead, `n` sweeps held,
        `vlat` toward the corridor, null until it holds TRACK_N). An infinite value is null,
        so the line stays strict JSON."""
        def num(x):
            return None if x is None or not math.isfinite(x) else round(float(x), 4)
        out = {"ttc": num(ttc_now), "gap": num(gap), "braking": bool(self.law.braking)}
        if self.source == "lidar":
            out["corridor_gap"] = num(self.corridor_gap)
        if self.crossing is not None:
            sides = {}
            for side, name in ((1, "left"), (-1, "right")):
                last = self.crossing.last.get(side)
                if last is None:
                    sides[name] = None
                    continue
                vlat = None if self.yaw is None else self.crossing.vlat(side, self.yaw)
                sides[name] = {"d": num(last[0]), "gap": num(last[1]),
                               "n": len(self.crossing.tracks[side]), "vlat": num(vlat)}
            out["crossing"] = sides
        return out

    def accel(self, now, v, ttc_now, gap=None):
        """The commanded acceleration for the source's time to collision (s, inf: nothing in
        the corridor); `gap` (m), when the source has one, goes into the brake's record."""
        was = self.law.braking
        a = self.law.accel(ttc_now, v)
        if self.law.braking and not was:
            self.events.append({"t": round(now, 3),
                                "gap_m": None if gap is None else round(gap, 3),
                                "ttc_s": round(ttc_now, 3), "v": round(v, 3)})
        return a


def truth_ttc(entities, frame, ego, walker, v):
    """truth_debug's time to collision from the truth stream: `entities` {name: (cx, length,
    width)} (TruthEntities' declared boxes), `frame` {name: (x, y, yaw)} (a TruthFrame's poses,
    the map frame); inf when either is missing from the frame. pointmass.ttc's inputs exactly:
    the entities' own poses and boxes, as the batch's aeb_ttc reads them."""
    if ego not in frame or walker not in frame or ego not in entities or walker not in entities:
        return math.inf
    return ttc((*frame[ego], *entities[ego]), (*frame[walker], *entities[walker]), v)
