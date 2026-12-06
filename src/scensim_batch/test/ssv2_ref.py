"""SSv2's default vehicle behaviour for one vehicle, transcribed from the C++ (traffic_simulator's
longitudinal_speed_planning.cpp; behavior_tree_plugin's follow_lane_action.cpp and
follow_front_entity_action.cpp) in plain floats: the reference the batched form is tested
against. Only the speed logic: the distance to the front entity is an input."""

C = dict(max_acceleration=10.0, max_acceleration_rate=3.0, max_deceleration=10.0,
         max_deceleration_rate=3.0, max_speed=50.0)


def clamp(x, lo, hi):
    return min(max(x, lo), hi)


def plan_linear_jerk(target, v, a, c, dt):
    if v <= target:
        new = clamp(a + dt * c["max_acceleration_rate"], 0.0,
                    min(c["max_acceleration"], (target - v) / dt))
    else:
        new = clamp(a - dt * c["max_deceleration_rate"],
                    max(c["max_deceleration"] * -1, (target - v) / dt), 0.0)
    return (new - a) / dt


def dynamic_states(target, c, v, a, dt):
    if target > c["max_speed"]:
        target = c["max_speed"]
    jerk = plan_linear_jerk(target, v, a, c, dt)
    a1 = clamp(a + dt * jerk, c["max_deceleration"] * -1, c["max_acceleration"])
    v1 = clamp(v + a1 * dt, -1 * c["max_speed"], c["max_speed"])
    a1 = (v1 - v) / dt
    jerk = (a1 - a) / dt
    return v1, a1, jerk


def running_distance(target, c, v, a, jerk, dt):
    if abs(target - v) <= 0.01:
        return 0.0
    ret, state = 0.0, (v, a, jerk)
    while True:
        state = dynamic_states(target, c, state[0], state[1], dt)
        ret = ret + state[0] * dt + state[1] * dt * dt / 2.0 + state[2] * dt * dt * dt / 6.0
        if abs(target - state[0]) <= 0.01:
            return ret


def local_target(target, v, a, jerk, length, d_front, v_front, dt, c=C, see_around=True,
                 running=False):
    """`(speed, following)`: the speed the tree asks for this step, FollowLane's or
    FollowFrontEntity's, and whether FollowFrontEntity ran. `running`: it ran the step before
    and returned RUNNING. BehaviorTree.CPP's Fallback is not reactive: it resumes a RUNNING
    child and does not tick the ones before it, so FollowLane's hand-off test is not made again
    while a front entity is found (FollowFrontEntity fails without one)."""
    stop = running_distance(0.0, c, v, a, jerk, dt)
    if not see_around or d_front is None:
        return target, False
    if not running and d_front > stop + length + 5.0:
        return target, False
    if target <= v_front:
        return target, True
    stable = stop + length + 5.0
    requested = 0.0 if d_front <= stop else (v_front + 2.0 if d_front >= stable else v_front)
    return clamp(requested, 0.0, target), True


def front_distance(ds, gap_len_self, len_other, corner_laterals, width_self, cx_self=0.0,
                   cx_other=0.0):
    """splineDistanceToBoundingBox for a box ahead on a straight path: None when the bumper gap
    is negative; the gap plus half the own length when a corner is within half the own width
    of the path (distanceToSpline), or else when the path crosses the box
    (getCollisionPointIn2D: corners on both sides); else None."""
    # boundingBoxLaneLongitudinalDistance: the edges from each pose (centre.x -+ length / 2)
    gap = ds - abs(cx_self + gap_len_self / 2) - abs(cx_other - len_other / 2)
    if gap < 0:
        return None
    if min(abs(d) for d in corner_laterals) <= width_self / 2:
        return gap + gap_len_self / 2
    if min(corner_laterals) <= 0 <= max(corner_laterals):
        return gap + gap_len_self / 2
    return None


# --- RelativeClearanceCondition (092 K2.3) -----------------------------------------------------
# openscenario_interpreter src/syntax/relative_clearance_condition.cpp, transcribed per pair in
# plain floats over a world with SSv2's lane graph (world_lanelet.LaneletWorld): the reference
# the batch's branch is tested against. An entity is a dict {x, y, yaw, length, cx}; None is
# an entity not added (its pose is unknown: s is NaN, the pair is clear).

def _ref_wrap(a):
    import math
    return (a + math.pi) % (2 * math.pi) - math.pi


def clearance_blocks(world, trig, other, forward, backward, free_space, ranges):
    """Whether `other` blocks the triggering entity's clearance (cpp 85-141): both the lateral
    check (cpp 90-111) and the longitudinal one (cpp 113-136) hold."""
    import math
    tlp = world.lanelet_pose(trig["x"], trig["y"], trig["yaw"])
    olp = None if other is None else world.lanelet_pose(other["x"], other["y"], other["yaw"])
    # is_back (cpp 87-89): |the canonicalized lanelet pose's rpy.z| > pi/2; NaN without one
    rel = math.nan if tlp is None else _ref_wrap(trig["yaw"] - world.spline(tlp[0]).yaw(tlp[1]))
    is_back = abs(rel) > math.pi / 2
    # lateral: every lane without ranges; else countLaneChanges, any exception false
    if not ranges:
        lat = True
    elif tlp is None or olp is None:
        lat = False
    else:
        lc = world.lane_changes(tlp[0], olp[0])
        if lc is None:
            lat = False
        else:
            v = lc[0] - lc[1]
            if is_back:
                v = -v
            lat = any((lo is None or lo <= v) and (hi is None or hi >= v) for lo, hi in ranges)
    # longitudinal: the relative lane position's s, NaN when either has no lanelet pose
    if tlp is None or olp is None:
        s = math.nan
    else:
        s = world.relative_s((tlp[0], tlp[1]), (olp[0], olp[1]))
        if free_space and not math.isnan(s):
            front = lambda e: abs(e["cx"] + e["length"] / 2)   # noqa: E731
            rear = lambda e: abs(e["cx"] - e["length"] / 2)    # noqa: E731
            if s > 0:
                s -= front(trig) + rear(other)
            elif s < 0:
                s += rear(trig) + front(other)
    if is_back:
        s = -s
    lon = abs(s) <= backward if s < 0 else s <= forward
    return lat and lon


def relative_clearance(world, trig, others, forward, backward, free_space, ranges):
    """One triggering entity's clearance: no target blocks it (cpp 143-203, std::all_of)."""
    return all(not clearance_blocks(world, trig, o, forward, backward, free_space, ranges)
               for o in others)


# --- RoutePlanner (092 K2.3, AssignRouteAction / AcquirePositionAction on default vehicles) ----
# traffic_simulator src/behavior/route_planner.cpp, transcribed per tick over a world with
# SSv2's lane graph (LaneletWorld: lane_path is routeFromGraph without lane changes, following is
# the default followingLanelets, length the lanelet's): the reference the batch's lookahead is
# tested against. A waypoint and an entity pose are (lanelet, s).

class RoutePlannerRef:
    def __init__(self):
        self.queue = []          # waypoint_queue_
        self.route = None        # route_: None (nullopt) or a list of lanelet ids, maybe []

    def set_waypoints(self, waypoints):
        """setWaypoints (25-38): replaces the queue; route_ is kept."""
        self.queue = [(int(w[0]), float(w[1])) for w in waypoints]

    def _cancel_route(self):
        self.queue, self.route = [], None

    def _cancel_waypoint(self, pose):
        """cancelWaypoint (72-86): pop every front on the entity's lanelet; empty: cancelRoute."""
        while True:
            if not self.queue:
                self._cancel_route()
                return
            if self.queue[0][0] == pose[0]:
                self.queue.pop(0)
                continue
            return

    def _update_route(self, world, pose):
        """updateRoute (106-136)."""
        front = self.queue[0]
        if front[0] == pose[0] and front[1] <= pose[1]:      # LaneletPose operator<=
            self._cancel_waypoint(pose)
            if not self.queue:
                self._cancel_route()
                return
        if self.route is None or pose[0] not in self.route:
            self.route = world.lane_path(pose[0], self.queue[0][0])

    def route_lanelets(self, world, pose, horizon):
        """getRouteLanelets (40-64)."""
        if self.queue:
            self._update_route(world, pose)
        if self.route is None:
            return world.following(pose[0], horizon)
        if pose[0] in self.route:
            return _following_on_route(world, pose[0], self.route, horizon)
        self._cancel_waypoint(pose)
        return world.following(pose[0], horizon)


def _following_on_route(world, lane, route, horizon):
    """lanelet_wrapper route.cpp followingLanelets(current, route, horizon, include current): the
    route from `lane` on, lanelet by lanelet until past `horizon` (each one's length, the current
    one's not counted), then the default followers of the route's last lanelet for the rest."""
    out, total, found = [], 0.0, False
    for c in route:
        if found:
            out.append(c)
            total += world.length(c)
            if total > horizon:
                break
        elif c == lane:
            found = True
            out.append(c)
    if total <= horizon:
        out += world.following(route[-1], horizon - total, include_self=False)
    return out


def drive_lanelets(world, planner, pose, distance, ds=0.25, horizon=300.0):
    """The lanelets a vehicle on `pose` drives over `distance`, asking `planner` every tick of
    `ds` metres, as SSv2's FollowLane does each frame: the next lanelet at a lanelet's end is the
    one after it in the planner's route lanelets."""
    lane, s = int(pose[0]), float(pose[1])
    seen, travelled = [lane], 0.0
    while travelled < distance:
        route = planner.route_lanelets(world, (lane, s), horizon)
        s += ds
        travelled += ds
        if s >= world.length(lane):
            i = route.index(lane) if lane in route else -1
            if i < 0 or i + 1 >= len(route):
                break
            s -= world.length(lane)
            lane = route[i + 1]
            seen.append(lane)
    return seen
