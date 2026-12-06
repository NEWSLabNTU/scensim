"""The simple pilot's pose from the car's own sensors (issue 202): no ground truth.

A small extended Kalman filter on base_link's (x, y, yaw) in the map frame, fed what a car with
an RTK receiver has:

- the car's velocity report (`/vehicle/status/velocity_status`: longitudinal and lateral speed,
  heading rate), the prediction's input, held until the next report;
- the GNSS fix: the antenna's (gnss_link's) map position, from the fix's lat/lon through the
  map's projector (gnss_projector), moved back to base_link along the mount (the lever);
- the receiver's heading (`/autoware_orientation`, the dual-antenna GnssInsOrientation): gnss_link's
  yaw, less the mount's yaw.

Every input carries its own stamp (the simulation time of its measurement) and is applied at
it: the filter keeps the last `history_s` of inputs and replays them when one arrives out of
order, so a fix that reaches the pilot a frame late is fused where it was measured. Older than
that, it is dropped and counted.

The start needs no truth. The first fix with a heading within `HEADING_PAIR_S` of it sets the
pose; without a heading, the antenna's own track does, once the car has covered
`motion_init_m` above `motion_init_speed`. Until then there is no pose, and the pilot holds.
A fix more than `jump_m` from the estimate starts the filter again (a teleport: the scenario's
reset). Without a fix for `fix_stale_s` there is no pose either.
"""

import math
from dataclasses import dataclass

HEADING_PAIR_S = 0.2   # s: a heading this close to a fix starts the filter with it
NS = 1_000_000_000
# Every stamp is kept as integer nanoseconds (#201's rule; #218: a float made as sec + ns * 1e-9
# and one made as (sec * 1e9 + ns) * 1e-9 differ in the last bit for about a third of frame
# stamps). The *_ns methods take a ROS stamp's exact ns; the others take seconds, rounded.


def _ns(t):
    return int(round(float(t) * NS))
# inputs with the same stamp apply in this order, whatever order they arrived in (#218)
RANK = {"velocity": 0, "heading": 1, "fix": 2}


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Estimate:
    x: float
    y: float
    z: float
    yaw: float
    v: float
    stamp: float      # s: the newest input the estimate includes
    sigma_xy: float   # m: the position's 1-sigma (the larger axis' variance's root)
    sigma_yaw: float  # rad
    fix_stamp: float = None      # s: the newest fix folded in
    heading_stamp: float = None  # s: the newest heading folded in
    fix_stamp_ns: int = None
    heading_stamp_ns: int = None


class _State:
    """Everything the filter knows at time `t`; copied to replay."""

    __slots__ = ("t", "X", "P", "u", "z", "init", "init_source", "heading", "track",
                 "last_fix", "restarts")

    def __init__(self):
        self.t = None
        self.X = [0.0, 0.0, 0.0]
        self.P = [[0.0] * 3 for _ in range(3)]
        self.u = (0.0, 0.0, 0.0)      # (v, v_lat, yaw_rate)
        self.z = 0.0
        self.init = False
        self.init_source = None
        self.heading = None           # the last (t, yaw of base_link, var)
        self.track = []               # (t, antenna x, y) before a start from motion
        self.last_fix = None
        self.restarts = 0

    def copy(self):
        s = _State()
        s.t, s.X, s.P, s.u, s.z = self.t, list(self.X), [list(r) for r in self.P], self.u, self.z
        s.init, s.init_source, s.heading = self.init, self.init_source, self.heading
        s.track, s.last_fix, s.restarts = list(self.track), self.last_fix, self.restarts
        return s


def _key(ev):
    """Stamp order; at one stamp velocity, then heading, then fix (RANK); then arrival."""
    return (ev[0], RANK[ev[2]], ev[1])


class PoseFilter:
    def __init__(self, lever=(0.0, 0.0, 0.0), mount_yaw=0.0, history_s=1.0, fix_stale_s=1.0,
                 q_xy=0.05 ** 2, q_yaw=0.01 ** 2, motion_init_m=2.0, motion_init_speed=1.0,
                 jump_m=3.0):
        self.lever, self.mount_yaw = tuple(float(v) for v in lever), float(mount_yaw)
        self.history_ns, self.fix_stale_ns = _ns(history_s), _ns(fix_stale_s)
        self.q_xy, self.q_yaw = float(q_xy), float(q_yaw)
        self.motion_init_m, self.motion_init_speed = float(motion_init_m), float(motion_init_speed)
        self.jump_m = float(jump_m)
        self.dropped = 0      # inputs older than the history, not used
        self.replays = 0      # inputs that arrived before a newer one: replayed in order
        self.reset()

    def reset(self):
        """Forget the pose (a new episode): the next fix and heading start it again."""
        self._anchor = _State()
        self._events = []     # (t, seq, kind, data), sorted, all at or after the anchor's t
        self._seq = 0
        self._cache = None

    def set_lever(self, lever, mount_yaw=0.0):
        """base_link -> gnss_link (x, y, z) and its yaw, once known (TF)."""
        self.lever, self.mount_yaw = tuple(float(v) for v in lever), float(mount_yaw)
        self._cache = None

    # -- inputs ----------------------------------------------------------------------------
    def velocity(self, t, v, v_lat, yaw_rate):
        self.velocity_ns(_ns(t), v, v_lat, yaw_rate)

    def fix(self, t, x, y, z, var_xy):
        """The antenna's map position (gnss_projector) and its horizontal variance (m^2)."""
        self.fix_ns(_ns(t), x, y, z, var_xy)

    def heading(self, t, yaw, var):
        """gnss_link's yaw in the map and its variance (rad^2)."""
        self.heading_ns(_ns(t), yaw, var)

    def velocity_ns(self, t_ns, v, v_lat, yaw_rate):
        self._add(t_ns, "velocity", (float(v), float(v_lat), float(yaw_rate)))

    def fix_ns(self, t_ns, x, y, z, var_xy):
        self._add(t_ns, "fix", (float(x), float(y), float(z), max(float(var_xy), 1e-8)))

    def heading_ns(self, t_ns, yaw, var):
        self._add(t_ns, "heading", (float(yaw), max(float(var), 1e-10)))

    def _add(self, t, kind, data):
        t = int(t)
        if self._anchor.t is not None and t < self._anchor.t:
            self.dropped += 1
            return
        ev = (t, self._seq, kind, data)
        self._seq += 1
        if self._events and _key(ev) < _key(self._events[-1]):
            self.replays += 1
            self._events.append(ev)
            self._events.sort(key=_key)
            self._cache = None
        else:
            self._events.append(ev)
            if self._cache is not None:
                self._apply(self._cache, ev)
        newest = self._events[-1][0]
        while self._events and self._events[0][0] < newest - self.history_ns:
            self._apply(self._anchor, self._events.pop(0))

    # -- the estimate ----------------------------------------------------------------------
    @property
    def initialized(self):
        return self._current().init

    @property
    def init_source(self):
        return self._current().init_source

    @property
    def restarts(self):
        return self._current().restarts

    def estimate(self, t):
        """The pose at time `t` in seconds (the last velocity held from the newest input), or
        None: not started yet, or no fix for fix_stale_s."""
        return self.estimate_ns(_ns(t))

    def estimate_ns(self, t):
        s = self._current()
        if not s.init or s.last_fix is None or t - s.last_fix > self.fix_stale_ns:
            return None
        return self._estimate(s.copy(), t)

    def estimate_frame(self, t):
        """estimate_frame_ns of a time in seconds."""
        return self.estimate_frame_ns(_ns(t))

    def estimate_frame_ns(self, t):
        """Under lockstep (#218), frame t's pose: the velocity reports stamped up to t and the
        fixes and headings stamped before t, in stamp order, whatever order they arrived in, so
        that a frame computed before or after its own fix arrived gives the same pose. None as
        estimate() gives it."""
        s = self._anchor.copy()
        for ev in self._events:
            if ev[0] > t or (ev[0] == t and ev[2] != "velocity"):
                continue
            self._apply(s, ev)
        if not s.init or s.last_fix is None or t - s.last_fix > self.fix_stale_ns:
            return None
        return self._estimate(s, t)

    def _estimate(self, s, t):
        if s.t is not None and t > s.t:
            self._predict(s, t)
        h = None if s.heading is None else s.heading[0]
        return Estimate(s.X[0], s.X[1], s.z, s.X[2], s.u[0], s.t / NS,
                        math.sqrt(max(s.P[0][0], s.P[1][1])), math.sqrt(s.P[2][2]),
                        None if s.last_fix is None else s.last_fix / NS,
                        None if h is None else h / NS, s.last_fix, h)

    def _current(self):
        if self._cache is None:
            s = self._anchor.copy()
            for ev in self._events:
                self._apply(s, ev)
            self._cache = s
        return self._cache

    # -- the filter --------------------------------------------------------------------------
    def _apply(self, s, ev):
        t, _, kind, data = ev
        if s.t is not None and t > s.t:
            self._predict(s, t)
        s.t = t if s.t is None else max(s.t, t)
        if kind == "velocity":
            s.u = data
        elif kind == "heading":
            yaw = _wrap(data[0] - self.mount_yaw)
            s.heading = (t, yaw, data[1])
            if s.init:
                self._update_heading(s, yaw, data[1])
        else:
            self._on_fix(s, t, *data)

    def _predict(self, s, t):
        dt = (t - s.t) / NS
        if dt <= 0:
            return
        v, vl, w = s.u
        x, y, yaw = s.X
        c, sn = math.cos(yaw), math.sin(yaw)
        if s.init:
            s.X = [x + (v * c - vl * sn) * dt, y + (v * sn + vl * c) * dt, _wrap(yaw + w * dt)]
            # F = I + dt * d(motion)/d(yaw) in the yaw column
            f02, f12 = (-v * sn - vl * c) * dt, (v * c - vl * sn) * dt
            P = s.P
            # P <- F P F^T + Q
            r0 = [P[0][j] + f02 * P[2][j] for j in range(3)]
            r1 = [P[1][j] + f12 * P[2][j] for j in range(3)]
            r2 = list(P[2])
            rows = [r0, r1, r2]
            P2 = [[rows[i][0] + rows[i][2] * f02, rows[i][1] + rows[i][2] * f12, rows[i][2]]
                  for i in range(3)]
            P2[0][0] += self.q_xy * dt
            P2[1][1] += self.q_xy * dt
            P2[2][2] += self.q_yaw * dt
            s.P = P2
        s.t = t

    def _antenna(self, X):
        lx, ly, _ = self.lever
        c, sn = math.cos(X[2]), math.sin(X[2])
        return X[0] + c * lx - sn * ly, X[1] + sn * lx + c * ly

    def _start(self, s, t, ax, ay, az, yaw, var_xy, var_yaw, source):
        lx, ly, lz = self.lever
        c, sn = math.cos(yaw), math.sin(yaw)
        s.X = [ax - (c * lx - sn * ly), ay - (sn * lx + c * ly), yaw]
        s.P = [[var_xy, 0.0, 0.0], [0.0, var_xy, 0.0], [0.0, 0.0, var_yaw]]
        s.z = az - lz
        s.init, s.init_source, s.track = True, source, []
        s.last_fix = t

    def _on_fix(self, s, t, ax, ay, az, var):
        if s.init:
            px, py = self._antenna(s.X)
            if math.hypot(ax - px, ay - py) > self.jump_m:
                s.init, s.restarts, s.track = False, s.restarts + 1, []
        if not s.init:
            h = s.heading
            if h is not None and abs(t - h[0]) <= _ns(HEADING_PAIR_S):
                self._start(s, t, ax, ay, az, h[1], var, h[2], "ins")
                return
            s.track = [p for p in s.track if t - p[0] <= 3 * NS] + [(t, ax, ay)]
            t0, x0, y0 = s.track[0]
            if abs(s.u[0]) >= self.motion_init_speed and \
                    math.hypot(ax - x0, ay - y0) >= self.motion_init_m:
                yaw = math.atan2(ay - y0, ax - x0)
                if s.u[0] < 0:
                    yaw = _wrap(yaw + math.pi)
                spread = math.atan2(2 * math.sqrt(var), math.hypot(ax - x0, ay - y0))
                self._start(s, t, ax, ay, az, yaw, var, spread ** 2, "motion")
            return
        # the update: z = antenna (x, y); H = d antenna / d (x, y, yaw)
        lx, ly, lz = self.lever
        c, sn = math.cos(s.X[2]), math.sin(s.X[2])
        px, py = self._antenna(s.X)
        H = [[1.0, 0.0, -sn * lx - c * ly], [0.0, 1.0, c * lx - sn * ly]]
        r = [ax - px, ay - py]
        P = s.P
        PH = [[sum(P[i][k] * H[j][k] for k in range(3)) for j in range(2)] for i in range(3)]
        S = [[sum(H[i][k] * PH[k][j] for k in range(3)) + (var if i == j else 0.0)
              for j in range(2)] for i in range(2)]
        det = S[0][0] * S[1][1] - S[0][1] * S[1][0]
        Si = [[S[1][1] / det, -S[0][1] / det], [-S[1][0] / det, S[0][0] / det]]
        K = [[sum(PH[i][k] * Si[k][j] for k in range(2)) for j in range(2)] for i in range(3)]
        s.X = [s.X[i] + K[i][0] * r[0] + K[i][1] * r[1] for i in range(3)]
        s.X[2] = _wrap(s.X[2])
        KH = [[sum(K[i][k] * H[k][j] for k in range(2)) for j in range(3)] for i in range(3)]
        s.P = [[P[i][j] - sum(KH[i][k] * P[k][j] for k in range(3)) for j in range(3)]
               for i in range(3)]
        s.z = az - lz
        s.last_fix = t

    def _update_heading(self, s, yaw, var):
        r = _wrap(yaw - s.X[2])
        P = s.P
        S = P[2][2] + var
        K = [P[i][2] / S for i in range(3)]
        s.X = [s.X[i] + K[i] * r for i in range(3)]
        s.X[2] = _wrap(s.X[2])
        s.P = [[P[i][j] - K[i] * P[2][j] for j in range(3)] for i in range(3)]
