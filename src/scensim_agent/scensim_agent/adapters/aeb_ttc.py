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


def ttc_from_gap(gap, v):
    """The time to collision for a gap ahead at speed v, as `ttc` counts it."""
    if math.isinf(gap):
        return math.inf
    if gap <= 0:
        return 0.0
    return gap / v if v > 1e-9 else math.inf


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
