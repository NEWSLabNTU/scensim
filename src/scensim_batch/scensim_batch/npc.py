"""SSv2's default vehicle behaviour, batched over N slots of E vehicles each, in torch (roadmap
092 K2.1; docs/design/batch-executor.md section 2).

What a vehicle with no controller does in SSv2 (behavior_tree_plugin's
vehicle_entity_behavior.xml): it follows its lane at the target speed its SpeedActions set
(else the lane's speed limit), and when an entity is close ahead on its path it follows that
entity, slowing to its speed or stopping. Its speed comes from SSv2's jerk-limited planner
(traffic_simulator's LongitudinalSpeedPlanner). This module ports both:

- the planner (`plan_linear_jerk`, `dynamic_states`, `running_distance`), line for line;
- FollowLane's front-entity check and FollowFrontEntity's speed rule, with SSv2's constants
  (front_entity_stop_margin 5 m, front_entity_margin 5 m, speed_step 2 m/s, the horizon
  clamp(5 v, 20, 50) m, the +-90 degree front cone);
- the move: arc length advanced by the mean of the old and new speed times the step.

Not ported (yet): stop lines, traffic lights, crossing and conflicting entities, yield, right
of way, lane changes and moving backward. A route with any of them is outside this model, and
the executor's compile step refuses it until they are added (section 2 lists them).

The path is a piecewise-linear centreline per vehicle (SSv2 uses a Catmull-Rom spline through
the same lanelet centreline): positions and headings differ from SSv2's by the spline's
deviation from the chords, which the agreement measurement bounds.

Shapes: N slots, E vehicles, P route points, M other entities (the ego and anything not driven
here). Every tensor is float64 on one device; nothing loops over slots in Python.
"""
import math

import torch

FRONT_ENTITY_STOP_MARGIN = 5.0   # FollowLaneAction::front_entity_stop_margin
FRONT_ENTITY_MARGIN = 5.0        # FollowFrontEntityAction::front_entity_margin
SPEED_STEP = 2.0                 # FollowFrontEntityAction::speed_step
TWIST_TOLERANCE = 0.01           # LongitudinalSpeedPlanner::getRunningDistance
# traffic_simulator_msgs/DynamicConstraints defaults
DEFAULT_CONSTRAINTS = {"max_acceleration": 10.0, "max_acceleration_rate": 3.0,
                       "max_deceleration": 10.0, "max_deceleration_rate": 3.0, "max_speed": 50.0}


class Constraints:
    """DynamicConstraints per vehicle: five [N, E] tensors."""

    def __init__(self, max_acceleration, max_acceleration_rate, max_deceleration,
                 max_deceleration_rate, max_speed):
        self.max_acceleration = max_acceleration
        self.max_acceleration_rate = max_acceleration_rate
        self.max_deceleration = max_deceleration
        self.max_deceleration_rate = max_deceleration_rate
        self.max_speed = max_speed

    @classmethod
    def default(cls, shape, device=None):
        return cls(**{k: torch.full(shape, v, dtype=torch.float64, device=device)
                      for k, v in DEFAULT_CONSTRAINTS.items()})


# --- the planner: LongitudinalSpeedPlanner, vectorised ------------------------------------

def traffic_signals_stop_margin():
    """StopAtTrafficLight's hard-coded stop margin (traffic_signals.STOP_MARGIN, 1.0 m)."""
    from scensim_batch.traffic_signals import STOP_MARGIN
    return STOP_MARGIN


def plan_linear_jerk(target, v, a, c, dt):
    accelerating = v <= target
    down_lo = torch.maximum(-c.max_deceleration, (target - v) / dt)
    # std::clamp(x, lo, hi) as min(max(x, lo), hi), in that order
    up = torch.minimum(torch.maximum(a + dt * c.max_acceleration_rate, torch.zeros_like(a)),
                       torch.minimum(c.max_acceleration, (target - v) / dt))
    down = torch.minimum(torch.maximum(a - dt * c.max_deceleration_rate, down_lo),
                         torch.zeros_like(a))
    new = torch.where(accelerating, up, down)
    return (new - a) / dt


def dynamic_states(target, c, v, a, dt):
    """`(v, a, jerk)` after one step towards `target` (getDynamicStates)."""
    target = torch.minimum(target, c.max_speed)
    jerk = plan_linear_jerk(target, v, a, c, dt)
    a1 = torch.minimum(torch.maximum(a + dt * jerk, -c.max_deceleration), c.max_acceleration)
    v1 = torch.minimum(torch.maximum(v + a1 * dt, -c.max_speed), c.max_speed)
    a1 = (v1 - v) / dt
    jerk = (a1 - a) / dt
    return v1, a1, jerk


def running_distance(target, c, v, a, jerk, dt, max_steps=100000, active=None):
    """The distance to reach `target` (getRunningDistance): the planner stepped until every
    vehicle is within 0.01 m/s of it, each vehicle stopping its sum when it is. An inactive
    vehicle (padding, `active` False) counts as done from the start."""
    done = (target - v).abs() <= TWIST_TOLERANCE
    if active is not None:
        done = done | ~active
    out = torch.zeros_like(v)
    # on a device, every 8th step asks whether all are done (a host sync): the steps between
    # change nothing for a done vehicle, so the sum is the same
    every = 8 if v.device.type != "cpu" else 1
    for i in range(max_steps):
        if i % every == 0 and bool(done.all()):
            return out
        v1, a1, j1 = dynamic_states(target, c, v, a, dt)
        step = v1 * dt + a1 * dt * dt / 2.0 + j1 * dt * dt * dt / 6.0
        out = torch.where(done, out, out + step)
        v, a = torch.where(done, v, v1), torch.where(done, a, a1)
        done = done | ((target - v).abs() <= TWIST_TOLERANCE)
    raise RuntimeError(f"running_distance: not reached in {max_steps} steps")


# --- routes ---------------------------------------------------------------------------------

class Routes:
    """One centreline per vehicle: points [N, E, P, 2] (a short route repeats its last point),
    with cumulative arc length [N, E, P].

    `spacing`: the points are samples of a curve at that arc length apart (world.route's, of
    SSv2's spline), so `s` is the curve's arc length, not the chords' (a chord is short of
    its arc in a curve: 0.13 m over Town01's turn at 5 m samples), and a pose between two is
    on a cubic through them (Catmull-Rom), its yaw the cubic's tangent: a chord's heading is
    up to half its turn off (0.27 rad) and its middle a sagitta off the curve (092 K2.4).
    Without it, the chords and their headings, as for a polyline."""

    def __init__(self, points, spacing=None):
        self.points = points
        seg = (points[..., 1:, :] - points[..., :-1, :]).norm(dim=-1)
        self.smooth = spacing is not None
        if self.smooth:     # a repeated point (a short route's tail) adds nothing
            seg = torch.where(seg > 1e-9, torch.full_like(seg, float(spacing)),
                              torch.zeros_like(seg))
        self.spacing = spacing
        self.s = torch.cat([torch.zeros_like(seg[..., :1]), seg.cumsum(-1)], dim=-1)
        self.length = self.s[..., -1]

    def _at(self, i):
        return self.points.gather(-2, i[..., None, None].expand(*i.shape, 1, 2)).squeeze(-2)

    def pose(self, s):
        """`(x, y, yaw)` at arc length `s` [N, E] (clamped to the route)."""
        s = torch.minimum(torch.maximum(s, torch.zeros_like(s)), self.length)
        last = self.s.shape[-1] - 1
        i = torch.searchsorted(self.s, s.unsqueeze(-1), right=True).squeeze(-1) - 1
        i = i.clamp(0, last - 1)
        p0, p1 = self._at(i), self._at(i + 1)
        s0 = self.s.gather(-1, i[..., None]).squeeze(-1)
        s1 = self.s.gather(-1, (i + 1)[..., None]).squeeze(-1)
        span = (s1 - s0)
        f = torch.where(span > 0, (s - s0) / torch.where(span > 0, span, torch.ones_like(span)),
                        torch.zeros_like(span))
        d = p1 - p0
        chord_yaw = torch.atan2(d[..., 1], d[..., 0])
        if not self.smooth:
            xy = p0 + d * f[..., None]
            return xy[..., 0], xy[..., 1], chord_yaw
        # Catmull-Rom on the samples: tangents from the neighbours; at an end, the parabola's
        # through the three last (2 d minus the inner tangent)
        pm = self._at((i - 1).clamp(min=0))
        p2 = self._at((i + 1 + 1).clamp(max=last))
        inner0, inner1 = (p1 - pm) * 0.5, (p2 - p0) * 0.5
        m0 = torch.where((i > 0)[..., None], inner0, 2 * d - inner1)
        m1 = torch.where((i + 1 < last)[..., None], inner1, 2 * d - inner0)
        u = f[..., None]
        u2, u3 = u * u, u * u * u
        xy = ((2 * u3 - 3 * u2 + 1) * p0 + (u3 - 2 * u2 + u) * m0
              + (-2 * u3 + 3 * u2) * p1 + (u3 - u2) * m1)
        t = ((6 * u2 - 6 * u) * p0 + (3 * u2 - 4 * u + 1) * m0
             + (-6 * u2 + 6 * u) * p1 + (3 * u2 - 2 * u) * m1)
        tn = t.norm(dim=-1)
        yaw = torch.where(tn > 1e-9, torch.atan2(t[..., 1], t[..., 0]), chord_yaw)
        return xy[..., 0], xy[..., 1], yaw

    def project(self, xy):
        """Points [N, E, K, 2] onto each vehicle's own route: `(s, signed lateral distance)`
        [N, E, K], left of the route positive."""
        a, b = self.points[..., :-1, :], self.points[..., 1:, :]          # [N, E, P-1, 2]
        ab = b - a
        L2 = (ab * ab).sum(-1).clamp_min(1e-18)
        q = xy[..., :, None, :]                                           # [N, E, K, 1, 2]
        t = (((q - a[..., None, :, :]) * ab[..., None, :, :]).sum(-1) / L2[..., None, :]
             ).clamp(0, 1)                                                # [N, E, K, P-1]
        foot = a[..., None, :, :] + t[..., None] * ab[..., None, :, :]
        dist = (q - foot).norm(dim=-1)
        j = dist.argmin(-1)                                               # [N, E, K]
        s0 = self.s[..., :-1][..., None, :].expand_as(dist).gather(-1, j[..., None]).squeeze(-1)
        # the segment's own arc length: its chord, or the spacing of a sampled curve
        segs = self.s[..., 1:] - self.s[..., :-1]
        segl = segs[..., None, :].expand_as(dist).gather(-1, j[..., None]).squeeze(-1)
        tj = t.gather(-1, j[..., None]).squeeze(-1)
        abx = ab[..., 0][..., None, :].expand_as(dist).gather(-1, j[..., None]).squeeze(-1)
        aby = ab[..., 1][..., None, :].expand_as(dist).gather(-1, j[..., None]).squeeze(-1)
        fx = foot[..., 0].gather(-1, j[..., None]).squeeze(-1)
        fy = foot[..., 1].gather(-1, j[..., None]).squeeze(-1)
        cross = abx * (xy[..., 1] - fy) - aby * (xy[..., 0] - fx)
        sign = torch.where(cross < 0, -torch.ones_like(cross), torch.ones_like(cross))
        return s0 + tj * segl, sign * dist.gather(-1, j[..., None]).squeeze(-1)


def hermite_pose(coef, u):
    """HermiteCurve::getPose(u) at the normalized parameter u [...]: the point and the yaw of
    the tangent (coef [..., 4, 2]: a, b, c, d per axis)."""
    a, b, c, d = coef[..., 0, :], coef[..., 1, :], coef[..., 2, :], coef[..., 3, :]
    u_ = u[..., None]
    p = a * u_ ** 3 + b * u_ ** 2 + c * u_ + d
    t = 3 * a * u_ * u_ + 2 * b * u_ + c
    return p[..., 0], p[..., 1], torch.atan2(t[..., 1], t[..., 0])


def hermite_coefficients(p0, p1, v0, v1):
    """HermiteCurve(start, goal, start_vec, goal_vec): (a, b, c, d) [..., 4, 2]."""
    a = 2 * p0 - 2 * p1 + v0 + v1
    b = -3 * p0 + 3 * p1 - 2 * v0 - v1
    return torch.stack([a, b, v0, p0], -2)


def hermite_length(coef, num_points=100):
    """HermiteCurve::getLength(100): the tangent's norm at i/100, i = 0..99, times 1/100, summed
    in that order (z is 0 here)."""
    a, b, c = coef[..., 0, :], coef[..., 1, :], coef[..., 2, :]
    ds = 1.0 / num_points
    ret = torch.zeros(coef.shape[:-2], dtype=coef.dtype, device=coef.device)
    for i in range(num_points):
        s = i * ds
        dx = (3 * s * s) * a[..., 0] + 2 * s * b[..., 0] + c[..., 0]
        dy = (3 * s * s) * a[..., 1] + 2 * s * b[..., 1] + c[..., 1]
        ret = ret + torch.sqrt(dx * dx + dy * dy) * ds
    return ret


def box_corners(x, y, yaw, length, width, cx=None):
    """The four corners [..., 4, 2] of boxes centred at (x, y), or `cx` ahead of it along
    `yaw` (BoundingBox/Center.x in the entity's frame)."""
    c, s = torch.cos(yaw), torch.sin(yaw)
    if cx is not None:
        x, y = x + c * cx, y + s * cx
    hl, hw = length / 2, width / 2
    out = []
    for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        dx, dy = sl * hl, sw * hw
        out.append(torch.stack([x + c * dx - s * dy, y + s * dx + c * dy], -1))
    return torch.stack(out, -2)


# --- the behaviour --------------------------------------------------------------------------

class DefaultVehicles:
    """E vehicles per slot driven by SSv2's default behaviour (FollowLane, FollowFrontEntity).

    `routes`: Routes; `s0`, `v0` [N, E] start arc length and speed; `length`, `width` [N, E]
    their boxes; `speed_limit` [N, E] (the route's, used when no SpeedAction has set a target);
    `active` [N, E] bool (padding off). `constraints`: Constraints, default SSv2's."""

    def __init__(self, routes, s0, v0, length, width, speed_limit, active=None,
                 constraints=None, see_around=None, cx=None, offset=None):
        self.routes = routes
        # the lanelet pose's offset (left of the route, m): SSv2 keeps the Init pose's x and y
        # as a lanelet pose with an offset (traffic_simulator data_type/entity_status.cpp 28-41)
        # and FollowLane carries it (behavior_tree_plugin action_node.cpp 436-440,
        # lanelet_wrapper pose.cpp 302-319); its yaw is the lanelet's
        self.offset = torch.zeros_like(s0) if offset is None else offset.clone()
        # the box's centre ahead of the pose (BoundingBox/Center.x): SSv2 measures the gap
        # between box edges, the pose its lanelet position
        self.cx = torch.zeros_like(s0) if cx is None else cx
        self.s, self.v = s0.clone(), v0.clone()
        self.a, self.jerk = torch.zeros_like(s0), torch.zeros_like(s0)
        self.length, self.width, self.speed_limit = length, width, speed_limit
        self.active = torch.ones_like(s0, dtype=torch.bool) if active is None else active
        self.c = constraints or Constraints.default(s0.shape, s0.device)
        # the vehicle's Performance (inf where absent): SSv2's vehicle tree clamps every
        # constraint it is given to [0, performance] (behavior_tree_plugin vehicle/
        # behavior_tree.cpp 106-137, setBehaviorParameter); the planner reads limits()
        self.performance = None
        self.see_around = (torch.ones_like(self.active) if see_around is None else see_around)
        self.target = torch.full_like(s0, math.nan)   # NaN: no SpeedAction yet
        # 0 follow lane, 1 follow front, 2 move backward, 3 stop at a traffic light
        self.mode = torch.zeros_like(s0, dtype=torch.int8)
        # SSv2's LaneChange (behavior_tree_plugin LaneChangeAction, FORCE policy): a Hermite
        # curve per vehicle, its coefficients (a, b, c, d) x and y [N, E, 4, 2], its length
        # (HermiteCurve::getLength(100)), the arc travelled along it, the velocity forced on it,
        # and the target lanelet and s where it ends (lane_change.py builds it)
        z = torch.zeros_like(s0)
        self.lc = torch.zeros_like(self.active)
        self.lc_started = False      # a LaneChangeAction ever began (the host knows it)
        self.lazy = False            # BatchRun's: a step between its host checks
        self.lc_coef = torch.zeros(*s0.shape, 4, 2, dtype=s0.dtype, device=s0.device)
        self.lc_len, self.lc_s, self.lc_v, self.lc_to_s = z.clone(), z.clone(), z.clone(), z.clone()
        self.lc_to_lane = [[None] * s0.shape[1] for _ in range(s0.shape[0])]
        self.world, self.route_length, self.route_points = None, 300.0, 61
        # each route's lanelets [N][E] (a world with route_chain), else None: a re-plan
        # matches the vehicle's pose on them only
        self.chains = None
        # each vehicle's route plan [N][E] (scensim_batch.route_planner.Lookahead), None while
        # it drives the default followers: an AcquirePosition or AssignRoute gives one, and a
        # re-plan continues it (092 K2.3 part A)
        self.plans = None
        # off every lanelet: SSv2's FollowLane calls stopEntity and runs on (vehicle
        # follow_lane_action.cpp 90-95), so the vehicle stands at its pose at speed 0; its route
        # here is a straight line from that pose, never driven (scensim issue 51)
        self.held = torch.zeros_like(self.active)
        # 092 K2.3 signals: the slot's lights (traffic_signals.BatchSignals, BatchRun sets it),
        # None without signals; and each vehicle's stop lines along its route, rebuilt on the
        # host when the route is (light_distance)
        self.signals = None
        self._stop_for = None
        self._stop_s = self._stop_col = self._stop_blk = None

    def limits(self):
        """The constraints the planner uses: `c` clamped to [0, performance], as SSv2 stores
        them (std::clamp(x, 0, performance), in that order)."""
        if self.performance is None:
            return self.c
        z = torch.zeros_like(self.c.max_acceleration)
        return Constraints(**{k: torch.minimum(torch.maximum(getattr(self.c, k), z),
                                               getattr(self.performance, k))
                              for k in DEFAULT_CONSTRAINTS})

    def set_target_speed(self, speed, mask):
        """A SpeedAction with a step to its target: mask [N, E]."""
        self.target = torch.where(mask, speed, self.target)

    def poses(self):
        x, y, yaw = self.routes.pose(self.s)
        x, y = x - self.offset * torch.sin(yaw), y + self.offset * torch.cos(yaw)
        if self.lc_started and (self.lazy or bool(self.lc.any())):
            cx, cy, cyaw = hermite_pose(self.lc_coef, self.lc_s / torch.where(
                self.lc_len > 0, self.lc_len, torch.ones_like(self.lc_len)))
            x, y, yaw = (torch.where(self.lc, cx, x), torch.where(self.lc, cy, y),
                         torch.where(self.lc, cyaw, yaw))
        return x, y, yaw

    def _lane_change_step(self, dt):
        """LaneChangeAction::doAction under FORCE: the speed is the forced one, the
        acceleration 0, the curve's arc advanced by it; past the curve's end the vehicle is put
        on the target lanelet at s = (overshoot) + target s, offset 0, with a route from there."""
        if not self.lc_started:        # no lane change began: nothing to step, no sync
            return
        m = self.lc & self.active
        if not bool(m.any()):
            return
        self.v = torch.where(m, self.lc_v, self.v)
        self.a = torch.where(m, torch.zeros_like(self.a), self.a)
        self.jerk = torch.where(m, torch.zeros_like(self.jerk), self.jerk)
        self.lc_s = torch.where(m, self.lc_s + self.lc_v * dt, self.lc_s)
        done = m & (self.lc_s >= self.lc_len)
        if not bool(done.any()):
            return
        pts = self.routes.points.clone()
        for k, d in torch.nonzero(done).tolist():
            lane = self.lc_to_lane[k][d]
            s_new = float(self.lc_s[k, d] - self.lc_len[k, d] + self.lc_to_s[k, d])
            px, py, ph = self.world.lane_pose([lane], torch.tensor([s_new], dtype=torch.float64),
                                              torch.zeros(1, dtype=torch.float64))
            px, py, ph = (torch.as_tensor(q, dtype=torch.float64).reshape(1) for q in (px, py, ph))
            if self.chains is not None and hasattr(self.world, "route_chain"):
                route, ids = self._rebuild(k, d, float(px), float(py), float(ph), pts.shape[-2],
                                           lanes=[lane])
                self.chains[k][d] = ids
            else:
                route = self.world.route(px, py, ph, self.route_length, pts.shape[-2])
            pts[k, d] = torch.as_tensor(route, dtype=pts.dtype).reshape(pts.shape[-2], 2)
            self.s[k, d] = 0.0
            self.offset[k, d] = 0.0      # SSv2 puts it on the target lanelet at offset 0
        self.routes = Routes(pts, spacing=self.routes.spacing)   # world.route's samples again
        self.lc = self.lc & ~done

    # where a re-plan happens (m along the route); None: half the route. A test's knob, to put
    # re-plans inside a junction
    replan_s = None

    def _extend_routes(self):
        """SSv2's lane following has no horizon: each frame its route planner takes the
        lanelets following the entity's current one (traffic_simulator route_planner.cpp 40-64;
        with no route, lanelet_wrapper route.cpp 113-140: the first "straight" next lanelet,
        else the first, which world.route's `following` copies). A vehicle's route here is
        world.route's `route_length` from where it was planned, so a vehicle past half of it
        gets a new one from its current lanelet pose (offset 0, as the route is), s 0 on it:
        the same lanelets SSv2 takes from there. Checked on eager steps only (a lazy step makes
        no sync); half a route, 150 m, is more than a lazy stretch covers."""
        if self.world is None or self.lazy:
            return
        at = self.route_length / 2.0 if self.replan_s is None else self.replan_s
        far = self.active & ~self.lc & (self.s > at)
        if not bool(far.any()):
            return
        x, y, yaw = self.routes.pose(self.s)
        pts = self.routes.points.clone()
        for k, d in torch.nonzero(far).tolist():
            q = [float(v[k, d]) for v in (x, y, yaw)]
            if self.chains is not None and hasattr(self.world, "route_chain"):
                route, ids = self._rebuild(k, d, *q, pts.shape[-2], lanes=self.chains[k][d])
                self.chains[k][d] = ids
            else:
                route = self.world.route(*[torch.tensor([v], dtype=torch.float64) for v in q],
                                         self.route_length, pts.shape[-2])
            pts[k, d] = torch.as_tensor(route, dtype=pts.dtype).reshape(pts.shape[-2], 2)
            self.s[k, d] = 0.0
        self.routes = Routes(pts, spacing=self.routes.spacing)

    # --- the planned route (SSv2's RoutePlanner, scensim_batch.route_planner) ---------------

    def _plan_state(self, k, d, lane):
        """The planner's state as vehicle d of slot k is on `lane`: its plan's state on
        entering it, else (a lanelet the plan did not foresee: a lane change's target) the
        plan's state when it was made; None without a plan."""
        plan = self.plans[k][d] if self.plans is not None else None
        if plan is None:
            return None
        return plan.state_at(plan.ids.index(lane)) if lane in plan.ids else plan.state_at(0)

    def _rebuild(self, k, d, x, y, yaw, points, lanes=None):
        """world.route_chain from a pose, along the vehicle's planned route when it has one
        (the plan continued from the lanelet it is on), else the default followers."""
        from scensim_batch import route_planner as rp
        world = self.world
        lp = world.lanelet_pose(x, y, yaw, lanes=lanes) if lanes else None
        lp = lp if lp is not None else world.lanelet_pose(x, y, yaw)
        st = self._plan_state(k, d, lp[0]) if lp is not None else None
        if st is None or st.idle:
            if self.plans is not None:
                self.plans[k][d] = None
            return world.route_chain(x, y, yaw, self.route_length, points, lanes=lanes)
        plan = rp.lookahead(world, st, lp[0], lp[1], self.route_length)
        self.plans[k][d] = plan
        defaults = world.following(lp[0], lp[1] + self.route_length)
        n = min(len(defaults), len(plan.ids))
        if defaults[:n] == plan.ids[:n]:
            # the plan drives the default followers here: the same route, built as without one
            return world.route_chain(x, y, yaw, self.route_length, points, lanes=lanes)
        return world.route_chain(x, y, yaw, self.route_length, points, lanes=[lp[0]],
                                 ids=plan.ids)

    def assign(self, k, d, waypoints, x, y, yaw):
        """SSv2's setWaypoints on vehicle d of slot k (AcquirePosition: one waypoint;
        AssignRoute: its waypoints), (lanelet, s) each: the queue replaced, route_ kept, the
        route rebuilt from its pose now. A vehicle off every lanelet gets none
        (vehicle_entity.cpp 184-186, 205-206). Host-side."""
        from scensim_batch import route_planner as rp
        world = self.world
        lanes = self.chains[k][d] if self.chains is not None else None
        lp = world.lanelet_pose(x, y, yaw, lanes=lanes) if lanes else None
        lp = lp if lp is not None else world.lanelet_pose(x, y, yaw)
        if lp is None or bool(self.held[k, d]):
            return False
        if self.plans is None:
            self.plans = [[None] * self.s.shape[1] for _ in range(self.s.shape[0])]
        st = self._plan_state(k, d, lp[0]) or rp.RouteState()
        st.set_waypoints(waypoints)
        plan = rp.lookahead(world, st, lp[0], lp[1], self.route_length)
        chain = self.chains[k][d] if self.chains is not None else None
        if chain and lp[0] in chain:
            ahead = chain[chain.index(lp[0]):]
            n = min(len(ahead), len(plan.ids))
            if ahead[:n] == plan.ids[:n]:
                # the route it drives already: keep it as it is (SSv2 drives the same
                # lanelets, so the same poses), only the plan is new
                self.plans[k][d] = rp.Lookahead([lp[0]], [st])
                return True
        self.plans[k][d] = rp.Lookahead([lp[0]], [st])
        pts = self.routes.points.clone()
        route, ids = self._rebuild(k, d, x, y, yaw, pts.shape[-2], lanes=[lp[0]])
        pts[k, d] = torch.as_tensor(route, dtype=pts.dtype).reshape(pts.shape[-2], 2)
        self.routes = Routes(pts, spacing=self.routes.spacing)
        self.s[k, d] = 0.0
        if self.chains is not None:
            self.chains[k][d] = ids
        return True

    def route_ahead(self, k, d, horizon):
        """The lanelet ids of vehicle d's route in slot k from the lanelet it is on, out to
        `horizon` metres along it (SSv2's getRouteLanelets cut there; 139's StopAtTrafficLight
        reads it). [] off every lanelet or without a world with lanelets."""
        from scensim_batch import route_planner as rp
        if self.chains is None or self.world is None:
            return []
        x, y, yaw = (float(v[k, d]) for v in self.poses())
        chain = self.chains[k][d]
        lp = self.world.lanelet_pose(x, y, yaw, lanes=chain) if chain else None
        if lp is None:
            return []
        return rp.cut(self.world.length, chain, lp[0], lp[1], horizon)

    # --- StopAtTrafficLight (092 K2.3 signals) ---------------------------------------------

    def _segments(self, k, d):
        """Vehicle d's route in slot k as (s0, span, Hermite) per segment, the cubic
        Routes.pose interpolates between its samples (a chord without `spacing`)."""
        from scensim_batch.catmull import Hermite
        pts = self.routes.points[k, d].tolist()
        s_at = self.routes.s[k, d].tolist()
        last = len(pts) - 1
        out = []
        for i in range(last):
            span = s_at[i + 1] - s_at[i]
            if span <= 0:
                continue
            p0, p1 = pts[i], pts[i + 1]
            dd = [p1[j] - p0[j] for j in (0, 1)]
            if self.routes.smooth:
                pm, p2 = pts[max(i - 1, 0)], pts[min(i + 2, last)]
                in0 = [(p1[j] - pm[j]) * 0.5 for j in (0, 1)]
                in1 = [(p2[j] - p0[j]) * 0.5 for j in (0, 1)]
                m0 = in0 if i > 0 else [2 * dd[j] - in1[j] for j in (0, 1)]
                m1 = in1 if i + 1 < last else [2 * dd[j] - in0[j] for j in (0, 1)]
            else:
                m0 = m1 = dd
            c = [(2 * p0[j] + m0[j] - 2 * p1[j] + m1[j], -3 * p0[j] - 2 * m0[j] + 3 * p1[j] - m1[j],
                  m0[j], p0[j]) for j in (0, 1)]
            out.append((s_at[i], span, p0, p1, c))
        return out, Hermite

    def _crossings(self, segments, hermite, line):
        """Every s where the stop line (its closed polygon's edges) crosses the route
        (CatmullRomSpline::getCollisionPointsIn2D, traffic_signals._collisions)."""
        poly = [tuple(p[:2]) for p in line]
        edges = list(zip(poly, poly[1:])) + [(poly[-1], poly[0])]
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        out = set()
        for s0, span, p0, p1, c in segments:
            reach = span                 # a cubic between two samples stays within a span of them
            if (max(p0[0], p1[0]) + reach < min(xs) or min(p0[0], p1[0]) - reach > max(xs)
                    or max(p0[1], p1[1]) + reach < min(ys) or min(p0[1], p1[1]) - reach > max(ys)):
                continue
            h = hermite(c[0], c[1], (0.0, 0.0, 0.0, 0.0))
            for a, b in edges:
                out |= {s0 + u * span for u in h.collisions(a, b)}
        return sorted(out)

    def _stop_table(self):
        """Each vehicle's stop lines along its route, for the lights on it: entries of
        (s on the route, the light's column, its line's order); a host computation, made again
        only when the route is (a new Routes: a re-plan, a lane change's end, a reset)."""
        if self.routes is self._stop_for:
            return
        self._stop_for = self.routes
        sig = getattr(self.world, "signals", None) if self.world is not None else None
        n, e = self.s.shape
        if sig is None or self.chains is None or self.signals is None:
            self._stop_s = None
            return
        from scensim_batch import traffic_signals as T
        view = {"lanelets": {str(k): {"traffic_lights": v.get("traffic_lights", [])}
                             for k, v in self.world.lanelets.items()}, **sig}
        col = {light: i for i, light in enumerate(self.signals.lights)}
        rows = []
        for k in range(n):
            for d in range(e):
                chain = self.chains[k][d] or []
                lights = list(dict.fromkeys(T.lights_on_path(view, chain)))
                ent = []
                if lights:
                    segs, hermite = self._segments(k, d)
                    for light in lights:
                        for order, line in enumerate(T.stop_lines(view, light)):
                            for sc in self._crossings(segs, hermite, line):
                                ent.append((sc, col[light], order))
                rows.append(ent)
        m = max(1, max(len(r) for r in rows))
        S = torch.full((n * e, m), math.inf, dtype=torch.float64)
        C = torch.zeros((n * e, m), dtype=torch.int64)
        B = torch.zeros((n * e, m, m), dtype=torch.bool)
        for r, ent in enumerate(rows):
            for a, (sc, c, o) in enumerate(ent):
                S[r, a], C[r, a] = sc, c
                for b, (_, c2, o2) in enumerate(ent):
                    B[r, a, b] = c2 == c and o2 < o
        dev = self.s.device
        self._stop_s = S.reshape(n, e, m).to(dev)
        self._stop_col = C.reshape(n, e, m).to(dev)
        self._stop_blk = B.reshape(n, e, m, m).to(dev)

    def light_distance(self, horizon):
        """SSv2's getDistanceToActiveTrafficLightStopLine on the subspline [s, s + horizon]
        (traffic_signals.active_stop_line_distance) [N, E], inf where none: per light requiring
        a stop, its first stop line (in element order) the subspline crosses, that line's first
        crossing; the nearest over lights. No host read once the table is built."""
        self._stop_table()
        if self._stop_s is None:
            return torch.full_like(self.s, math.inf)
        n, e, m = self._stop_s.shape
        stop = self.signals.stop.gather(1, self._stop_col.reshape(n, e * m)).reshape(n, e, m)
        ahead = self._stop_s - self.s[:, :, None]
        inside = (ahead >= 0) & (ahead <= horizon[:, :, None])
        blocked = (self._stop_blk & inside[:, :, None, :]).any(-1)
        ok = inside & ~blocked & stop
        return torch.where(ok, ahead, torch.full_like(ahead, math.inf)).min(-1).values

    def front(self, others=None):
        """Distance to the front entity on each vehicle's path, inf where none: SSv2's
        getDistanceToFrontEntity (the cone, the horizon, splineDistanceToBoundingBox)."""
        x, y, yaw = self.poses()
        n, e = x.shape
        ents = [(x, y, yaw, self.length, self.width, self.active, self.cx)]
        if others is not None:
            ents.append((others["x"], others["y"], others["yaw"], others["length"],
                         others["width"], others.get("active",
                                                     torch.ones_like(others["x"], dtype=torch.bool)),
                         others.get("cx", torch.zeros_like(others["x"]))))
        X = torch.cat([t[0] for t in ents], 1)           # [N, K]
        Y = torch.cat([t[1] for t in ents], 1)
        YAW = torch.cat([t[2] for t in ents], 1)
        LEN = torch.cat([t[3] for t in ents], 1)
        WID = torch.cat([t[4] for t in ents], 1)
        ACT = torch.cat([t[5] for t in ents], 1)
        CX = torch.cat([t[6] for t in ents], 1)
        k = X.shape[1]
        # the cone: |angle of (other - self) against self's yaw| <= pi/2
        dx = X[:, None, :] - x[:, :, None]
        dy = Y[:, None, :] - y[:, :, None]
        vy = torch.atan2(dy, dx) - yaw[:, :, None]
        in_cone = torch.atan2(torch.sin(vy), torch.cos(vy)).abs() <= math.pi / 2
        self_mask = torch.eye(e, k, dtype=torch.bool, device=x.device).expand(n, e, k)
        # along own path: the other's centre, and its box's distance to the path
        centre = torch.stack([X, Y], -1)[:, None].expand(n, e, k, 2)
        s_other, _ = self.routes.project(centre)
        corners = box_corners(X, Y, YAW, LEN, WID, CX)           # [N, K, 4, 2]
        _, cd = self.routes.project(corners[:, None].expand(n, e, k, 4, 2).reshape(n, e, k * 4, 2))
        cd = cd.reshape(n, e, k, 4)
        # SSv2 sees the other when a corner is within half its own width of the path
        # (distanceToSpline), or else when the path crosses the box (getCollisionPointIn2D):
        # corners on both sides, a truck wider than the car centred on its path
        lateral = cd.abs().min(-1).values
        straddles = (cd.max(-1).values >= 0) & (cd.min(-1).values <= 0)
        horizon = torch.clamp(self.v * 5.0, 20.0, 50.0)
        stop = running_distance(torch.zeros_like(self.v), self.limits(), self.v, self.a, self.jerk,
                                self.dt, active=self.active)
        horizon = torch.maximum(horizon, stop)
        ds = s_other - self.s[:, :, None]
        # boundingBoxLaneLongitudinalDistance: less |own front edge| and |the other's rear
        # edge|, each from its pose (getDistancesFromCenterToEdge: centre.x -+ length / 2)
        gap = (ds - (self.cx + self.length / 2).abs()[:, :, None]
               - (CX - LEN / 2).abs()[:, None, :])
        dist = gap + self.length[:, :, None] / 2     # SSv2 adds half its own length back
        ok = (ACT[:, None, :] & self.active[:, :, None] & ~self_mask & in_cone & (ds > 0)
              # a negative gap (already overlapping) is no front entity in SSv2 either
              # (splineDistanceToBoundingBox returns none): contact is the collision's
              & (gap >= 0) & ((lateral <= self.width[:, :, None] / 2) | straddles)
              # the candidates: the map poses' Euclidean distance (EntityManager::
              # calculateEuclideanDistances, entity_manager.cpp 383-391) below the horizon,
              # max(the trajectory's length, the stop distance) (action_node.cpp 209-215); no
              # length added (until 2026-11-30 the along distance plus the other's length,
              # which found a front entity up to its length early: k23_speed_profile's pos,
              # 0.55 s before SSv2)
              & (torch.hypot(dx, dy) < horizon[:, :, None]))
        dist = torch.where(ok, dist, torch.full_like(dist, math.inf))
        best, idx = dist.min(-1)
        V = torch.cat([self.v] + ([others["v"]] if others is not None else []), 1)
        v_front = V.gather(1, idx.clamp(max=k - 1))
        return best, v_front, stop

    def step(self, dt, others=None):
        """One step of every vehicle. `others`: {x, y, yaw, length, width, v, active} [N, M]."""
        self.dt = dt
        target = torch.where(torch.isnan(self.target), self.speed_limit, self.target)
        d, v_front, stop = self.front(others)
        L = self.length
        # FollowLane fails, and FollowFrontEntity takes over, when the front entity is within
        # the stop distance plus its length plus 5 m (see_around only). Once FollowFrontEntity
        # runs it keeps running while it finds a front entity: BehaviorTree.CPP's Fallback is
        # not reactive, it resumes its RUNNING child without ticking FollowLane again, so the
        # hand-off is not re-tested while the stop distance shrinks under braking (seats'
        # k24_npc_stops_for_ego: re-testing it dropped the follower out for a step at step 11
        # and reset its deceleration, 0.90 m off)
        # StopAtTrafficLight (092 K2.3 signals): the active stop line within the horizon
        # clamp(5 v, 20, 50) (ActionNode::getHorizon). Running, it is resumed alone while it
        # finds one (BT.CPP's non-reactive Fallback; it reads no front entity); when it fails
        # the tree starts again at FollowLane, this frame. FollowLane fails on it after its
        # front-entity test, and FollowFrontEntity, before StopAtTrafficLight, then runs if any
        # front entity is on its trajectory (follow_front_entity_action.cpp 97-139).
        h_light = torch.clamp(self.v * 5.0, 20.0, 50.0)
        d_light = self.light_distance(h_light)
        # reversing, every one of them fails on its empty waypoints (MoveBackward's frame)
        light = self.see_around & (d_light <= h_light) & (self.v >= 0)
        stopping = (self.mode == 3) & light
        running = (self.mode == 1) & torch.isfinite(d)
        follow = ~stopping & self.see_around & torch.isfinite(d) & (
            running | (d <= stop + L + FRONT_ENTITY_STOP_MARGIN) | light)
        at_light = light & ~follow
        stable = stop + L + FRONT_ENTITY_MARGIN
        requested = torch.where(d <= stop, torch.zeros_like(d),
                                torch.where(d >= stable, v_front + SPEED_STEP, v_front))
        requested = torch.minimum(torch.maximum(requested, torch.zeros_like(d)), target)
        requested = torch.where(target <= v_front, target, requested)
        # Reversing (a negative speed at the frame's start): FollowLane's and
        # FollowFrontEntity's waypoints are empty for v < 0, so they fail without an update;
        # in follow_lane_behavior_selector the StopAt* nodes fail the same way, Yield (no
        # right of way needed) updates the status once at the target and then fails (its
        # waypoints empty too, yield_action.cpp), and MoveBackward updates it again and runs:
        # two planner steps in that frame. While MoveBackward runs, BT.CPP's Fallbacks resume
        # it alone, one step a frame at the target; once the speed is >= 0 it fails, the root
        # ends and VehicleBehaviorTree::update ticks the tree again (behavior_tree.cpp
        # 145-151): FollowLane's frame. Measured on seats (k23_speed_profile: pos and fol, the
        # first reverse frame a double step).
        lim = self.limits()
        backward = self.v < 0
        enter = backward & (self.mode != 2) & self.see_around
        local = torch.where(follow, requested, target)
        # StopAtTrafficLight's target (stop_at_traffic_light_action.cpp 73-139): 0 once the
        # rest distance d - (length / 2 + 1.0) is below the stop distance, else the current
        # speed; the smaller of that and the input target where a SpeedAction set one
        halt = at_light | stopping
        rest = d_light - (L * 0.5 + traffic_signals_stop_margin())
        t_light = torch.where(rest < stop, torch.zeros_like(self.v), self.v)
        t_light = torch.where(torch.isnan(self.target) | (self.target > t_light), t_light,
                              self.target)
        local = torch.where(halt, t_light, local)
        local = torch.where(backward, target, local)
        v1, a1, j1 = dynamic_states(local, lim, self.v, self.a, dt)
        ds = (v1 + self.v) / 2.0 * dt
        v2, a2, j2 = dynamic_states(target, lim, v1, a1, dt)        # MoveBackward, after Yield
        ds = torch.where(enter, ds + (v2 + v1) / 2.0 * dt, ds)
        v1, a1, j1 = (torch.where(enter, v2, v1), torch.where(enter, a2, a1),
                      torch.where(enter, j2, j1))
        on = self.active & ~self.lc      # a lane-changing vehicle runs LaneChange instead
        z = torch.zeros_like(self.v)
        self.v, self.a, self.jerk = (torch.where(self.held, z, self.v),
                                     torch.where(self.held, z, self.a),
                                     torch.where(self.held, z, self.jerk))
        on = on & ~self.held             # stopEntity: no step, no time written
        self._lane_change_step(dt)
        self.s = torch.where(on, self.s + ds, self.s)
        self._extend_routes()
        self.v, self.a, self.jerk = (torch.where(on, v1, self.v), torch.where(on, a1, self.a),
                                     torch.where(on, j1, self.jerk))
        # a lane change is the root's other branch: the tree starts over after it
        mode = torch.where(backward, torch.full_like(self.mode, 2),
                           torch.where(halt, torch.full_like(self.mode, 3), follow.to(torch.int8)))
        self.mode = torch.where(on, mode, torch.zeros_like(mode)).to(torch.int8)
        return self.poses()
