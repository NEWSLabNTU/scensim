# Copyright 2015 TIER IV, Inc. All rights reserved.
# Copyright 2026 NEWSLabNTU (this translation).
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""SSv2's FollowTrajectoryAction for one entity, in scalar Python (roadmap 092 K2.3, M2).

A translation of tier4/scenario_simulator_v2 at bacd986517a1729e31d7542cef6dcf48209da742
(Apache-2.0; the notice above is theirs):

- traffic_simulator/src/behavior/follow_trajectory.cpp (makeUpdatedStatus);
- traffic_simulator/src/behavior/follow_waypoint_controller.cpp and
  include/traffic_simulator/behavior/follow_waypoint_controller.hpp (FollowWaypointController,
  PredictedEntityStatus with use_distance_along_lanelet = false, SSv2's default);
- what the interpreter does around them: the entity's pose at the action's start is prepended
  as vertices[0] with no time (openscenario_interpreter simulator_core.hpp 520-525), base_time
  is the simulation time at the action's start for relative timing and NaN for absolute
  (follow_trajectory_action.cpp 110-113), and the untimed target speed is the SpeedAction's
  target, else the current speed (behavior_tree_plugin follow_polyline_trajectory_action.cpp
  76-82).

What SSv2 does that a reader might not expect, kept here on purpose:

- relative time restarts at each timed vertex reached (follow_trajectory.cpp 703-725), so a
  vertex's time is the duration of its leg;
- the entity faces the direction from the previous vertex to the target vertex, not its
  velocity, and keeps its old orientation when that vector is no longer than the double epsilon
  (follow_trajectory.cpp 471-480). From an exact xosc start the start vertex equals the first
  vertex, so a waiting entity keeps its xosc yaw here; SSv2 turns on the 1e-8 m its spawn leaves
  (its lanelet pose taken back to a map pose; to atan2 of that offset): up to pi in yaw, on wait
  frames only. In the batch a default vehicle spawns on its lanelet pose with its offset as
  SSv2's does (npc.DefaultVehicles(offset=)), so it carries the same 1e-8 m and waits facing as
  SSv2's (k23's tracker: -0.000447 against -0.000444 rad);
- the dynamic constraints: a vehicle's are its controller's properties (defaults 10/3/10/3/50,
  simulator_core.hpp 371-380) clamped to its Performance (behavior_tree_plugin
  vehicle/behavior_tree.cpp 107-138); a pedestrian's are the properties unclamped
  (pedestrian/behavior_tree.hpp 52). The caller passes the result; None means the defaults.

Not ported: the lanelet distance (`distance_along_lanelet`, hypot of the longitudinal and
lateral distance on the lanelets, with a Euclidean fallback) is the `distance` argument,
Euclidean by default, which equals SSv2's on a straight lane and differs on a curve; the position
refinement at a lanelet boundary (`refine_position_for_lanelet_transition`); and
followingMode="follow" (SSv2 refuses it too).
"""
import heapq
import math
import sys

EPSILON = sys.float_info.epsilon
LOCAL_EPSILON = 1e-12                  # FollowWaypointController::local_epsilon
REMAINING_DISTANCE_TOLERANCE = 0.1     # ::remaining_distance_tolerance
STEP_TIME_TOLERANCE = 1e-6             # ::step_time_tolerance
PREDICTED_DISTANCE_TOLERANCE = 1.0     # ::predicted_distance_tolerance
NUMBER_OF_ACCELERATION_CANDIDATES = 30  # ::number_of_acceleration_candidates
SIZE_T_MAX = float(2 ** 64 - 1)
COMPLETION_STEPS = 1    # from nullopt to the storyboard's completeState (issue 226)

DEFAULT_CONSTRAINTS = {"max_acceleration": 10.0, "max_acceleration_rate": 3.0,
                       "max_deceleration": 10.0, "max_deceleration_rate": 3.0,
                       "max_speed": 50.0}


def _steps(x):
    """The step count roundTimeToFullStepsWithTolerance takes from a time in steps, as our SSv2
    fork computes it (NEWSLabNTU scenario_simulator_v2 b0fc6569, follow_waypoint_controller.cpp):
    clamped at zero before the conversion to std::size_t. getPredictedWaypointArrivalState hands
    it a negative constant-speed time whenever a candidate overshoots its waypoint; upstream
    converts that negative double to std::size_t, undefined behaviour that wraps on x86-64 gcc and
    made an entity at rest on its timed waypoint accelerate (scensim issue 225)."""
    return int(max(0.0, x))


class TrajectoryError(RuntimeError):
    """common::Error raised by makeUpdatedStatus: SSv2 ends the scenario with it."""


class ControllerError(TrajectoryError):
    """follow_trajectory::ControllerError."""


def lanelet_route(world, a, b):
    """lanelet2's shortestPath from lanelet a to b with lane changes, or None when there is none:
    LaneletWorld.route_lc, RoutingCostDistance on approximatedLength2d (the export's
    routing_length), the router RelativeClearanceCondition uses too (issue 188). A world without
    lanelet2's lengths (a polyline world, `from_polylines`) costs its centre lines instead: they
    are the only lengths it has."""
    a, b = int(a), int(b)
    if a == b:
        return [a]
    if all(v.get("routing_length") is not None for v in world.lanelets.values()):
        return world.route_lc(a, b) or None
    best, prev, todo = {a: 0.0}, {}, [(0.0, a)]
    while todo:
        cost, k = heapq.heappop(todo)
        if k == b:
            out = [b]
            while out[-1] != a:
                out.append(prev[out[-1]])
            return out[::-1]
        if cost > best.get(k, math.inf):
            continue
        v = world.lanelets[k]
        edges = [(n, (world.length(k) + world.length(n)) / 2.0)
                 for n in v.get("following") or []]
        edges += [(n, LANE_CHANGE_COST) for n in (v.get("left"), v.get("right"))
                  if n is not None]
        for n, step in edges:
            c = cost + step
            if c < best.get(n, math.inf):
                best[n], prev[n] = c, k
                heapq.heappush(todo, (c, n))
    return None


def lanelet_distance(world, kind="vehicle"):
    """SSv2's distance_along_lanelet (follow_trajectory.cpp 172-216) on a world with
    LaneletWorld's queries (world_lanelet.py): both ends matched to a lanelet with the direction
    from -> to as their orientation (a target off the centre is therefore matched on a tilted
    normal, which is where SSv2's distance exceeds the Euclidean one), then the hypot of the
    longitudinal and the lateral distance; the Euclidean distance when either match fails, when
    the longitudinal distance is missing or negative, or the lateral one is missing.

    The longitudinal distance is traffic_simulator's distance::longitudinalDistance without
    adjacent lanelets (forward and backward along the route, the shorter, negative backward),
    the lateral one lanelet_wrapper's lateralDistance, both on lanelet2's route with lane
    changes (allow_lane_change is true in FollowTrajectory, cpp 125; issue 230). The route is
    the shortest path over lanelet2's routing graph: a follower costs the mean of the two
    lengths, a lane change (left()/right() only, never adjacentLeft()/adjacentRight()) costs
    10 (RoutingCostDistance's defaults), on lanelet2's approximatedLength2d
    (`lanelet_route`, issue 188). lanelet_wrapper's longitudinal distance sums the route's
    lanelet lengths, or at a lane change the lanelets' mutual s (_lane_change_s), less from.s
    plus to.s, none below 0; its lateral distance is to.offset - from.offset plus each lane
    change's offset (_lane_change_offset). Not ported: the alternative lanelet poses of a pose
    at a lanelet's end (CanonicalizedLaneletPose's) and the entity's bounding box in the match
    (LaneletWorld's named difference). A pedestrian or misc object is matched to crosswalks too
    (should_include_crosswalk)."""
    crosswalk = kind in ("pedestrian", "misc_object")

    def match(p, yaw):
        lanes = world.nearby(p[0], p[1], include_crosswalk=crosswalk)
        return world.lanelet_pose(p[0], p[1], yaw, lanes=lanes)

    def route(a, b):
        return lanelet_route(world, a, b)

    def changes(cur, nxt):
        return nxt not in (world.lanelets[cur].get("following") or [])

    def wrapper_longitudinal(f, t):
        r = route(f[0], t[0])
        if r is None:
            return None
        d = 0.0
        for cur, nxt in zip(r, r[1:]):
            if changes(cur, nxt):
                step = _lane_change_s(world, cur, nxt)
                if step is None:
                    return None
                d += step
            else:
                d += world.length(cur)
        d = d - f[1] + t[1]
        return d if d >= 0.0 else None

    def wrapper_lateral(f, t):
        r = route(f[0], t[0])
        if r is None:
            return None
        d = 0.0
        for cur, nxt in zip(r, r[1:]):
            if changes(cur, nxt):
                step = _lane_change_offset(world, cur, nxt)
                if step is None:
                    return None
                d += step
        return t[2] - f[2] + d

    def distance(a, b):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        f, t = match(a, yaw), match(b, yaw)
        if f is None or t is None:
            return euclidean(a, b)
        forward, backward = wrapper_longitudinal(f, t), wrapper_longitudinal(t, f)
        if forward is not None and backward is not None:
            longitudinal = -backward if forward > backward else forward
        elif forward is not None:
            longitudinal = forward
        elif backward is not None:
            longitudinal = -backward
        else:
            return euclidean(a, b)
        if longitudinal < 0.0:
            return euclidean(a, b)
        lateral = wrapper_lateral(f, t)
        if lateral is None:
            return euclidean(a, b)
        return hypot2(longitudinal, lateral)

    return distance


LANE_CHANGE_COST = 10.0          # lanelet2's defaultRoutingCosts: RoutingCostDistance(10.)
LANE_CHANGE_MATCHING = 10.0      # lanelet_wrapper distance.cpp: the horizontal bar's half length


def _lane_change_s(world, cur, nxt):
    """lanelet_wrapper::distance::longitudinalDistance's step at a lane change cur -> nxt: the
    current lanelet's s of the next one's start, else minus the next one's s of the current
    one's start, else the same at half the shorter length less that half; None when all four
    miss (the distance is then none)."""
    a, b = world.spline(cur), world.spline(nxt)
    half = min(a.length, b.length) * 0.5

    def s_of(on, other, s):
        x, y, _ = other.point(s)
        return on.s_value(x, y, other.yaw(s), LANE_CHANGE_MATCHING)

    for value, sign, base in ((s_of(a, b, 0.0), 1.0, 0.0), (s_of(b, a, 0.0), -1.0, 0.0),
                              (s_of(a, b, half), 1.0, half), (s_of(b, a, half), -1.0, half)):
        if value is not None:
            return sign * (value - base)
    return None


def _lane_change_offset(world, cur, nxt):
    """lanelet_wrapper::distance::lateralDistance's step at a lane change cur -> nxt: the offset
    of the next lanelet's origin on the current one, else minus the current origin's offset on
    the next one (toLaneletPose with matching distance 10); None when both miss."""
    a, b = world.spline(cur), world.spline(nxt)
    x, y, _ = b.point(0.0)
    p = world.lanelet_pose(x, y, b.yaw(0.0), LANE_CHANGE_MATCHING, lanes=[cur])
    if p is not None:
        return p[2]
    x, y, _ = a.point(0.0)
    p = world.lanelet_pose(x, y, a.yaw(0.0), LANE_CHANGE_MATCHING, lanes=[nxt])
    if p is not None:
        return -p[2]
    return None


def is_definitely_less_than(a, b):
    """math::arithmetic::isDefinitelyLessThan (comparison.hpp 40-44)."""
    return (b - a) > EPSILON * max(abs(a), abs(b))


def _glibc_hypot():
    import ctypes
    f = ctypes.CDLL("libm.so.6").hypot
    f.restype = ctypes.c_double
    f.argtypes = [ctypes.c_double, ctypes.c_double]
    return f


_HYPOT = _glibc_hypot()


def hypot2(x, y):
    """std::hypot(x, y) as SSv2 computes it: libstdc++ calls glibc's hypot, called here
    through ctypes (distance_along_lanelet's last step, follow_trajectory.cpp 215). Python's
    math.hypot rounds otherwise in the last bit for about 0.2 % of arguments."""
    return _HYPOT(x, y)


def hypot3(x, y, z):
    """std::hypot(x, y, z) as libstdc++ computes it (gcc 11, cmath's __hypot3), which is what
    SSv2's math::geometry::hypot and norm call: the largest magnitude times the root of the
    scaled squares. Python's math.hypot rounds differently in the last bit."""
    x, y, z = abs(x), abs(y), abs(z)
    a = (z if y < z else y) if x < y else (z if x < z else x)
    if a:
        return a * math.sqrt((x / a) * (x / a) + (y / a) * (y / a) + (z / a) * (z / a))
    return 0.0


def euclidean(a, b):
    """math::geometry::hypot(from, to): the 3D distance."""
    return hypot3(b[0] - a[0], b[1] - a[1], b[2] - a[2])


def direction_angles(v):
    """convertDirectionToQuaternion as (yaw, pitch), pitch positive upward (SSv2 stores -pitch in
    the quaternion and negates it back wherever it reads it)."""
    return math.atan2(v[1], v[0]), math.atan2(v[2], math.hypot(v[0], v[1]))


def direction_vector(magnitude, yaw, pitch):
    """scalarToDirectionVector."""
    return (math.cos(pitch) * math.cos(yaw) * magnitude,
            math.cos(pitch) * math.sin(yaw) * magnitude, math.sin(pitch) * magnitude)


def norm(v):
    """math::geometry::norm: std::hypot of the three components (hypot3)."""
    return hypot3(v[0], v[1], v[2])


class Status:
    """The parts of traffic_simulator_msgs EntityStatus the action reads and writes: position,
    orientation (yaw, pitch), twist.linear.x (speed), accel.linear.x and time."""
    __slots__ = ("x", "y", "z", "yaw", "pitch", "speed", "accel", "time")

    def __init__(self, x, y, z, yaw, pitch, speed, accel, time):
        self.x, self.y, self.z = x, y, z
        self.yaw, self.pitch = yaw, pitch
        self.speed, self.accel, self.time = speed, accel, time

    def copy(self):
        return Status(self.x, self.y, self.z, self.yaw, self.pitch, self.speed, self.accel,
                      self.time)

    @property
    def position(self):
        return (self.x, self.y, self.z)


class Predicted:
    """PredictedEntityStatus with use_distance_along_lanelet = false: 1D kinematics."""
    __slots__ = ("speed", "accel", "traveled_distance", "travel_time")

    def __init__(self, speed, accel, traveled_distance=0.0, travel_time=0.0):
        self.speed, self.accel = speed, accel
        self.traveled_distance, self.travel_time = traveled_distance, travel_time

    def copy(self):
        return Predicted(self.speed, self.accel, self.traveled_distance, self.travel_time)

    def step(self, step_acceleration, step_time):
        current_speed = self.speed
        desired_speed = current_speed + step_acceleration * step_time
        self.speed = desired_speed
        self.accel = (desired_speed - current_speed) / step_time
        self.traveled_distance += (current_speed + desired_speed) * 0.5 * step_time
        self.travel_time += step_time

    def is_immobile(self, tolerance):
        return abs(self.speed) < tolerance and abs(self.accel) < tolerance


class FollowWaypointController:
    """follow_waypoint_controller.cpp/.hpp, method for method."""

    def __init__(self, constraints, step_time, with_braking, target_speed=None):
        self.step_time = step_time
        self.with_braking = with_braking
        self.max_speed = constraints["max_speed"]
        self.max_acceleration = constraints["max_acceleration"]
        self.max_acceleration_rate = constraints["max_acceleration_rate"]
        self.max_deceleration = constraints["max_deceleration"]
        self.max_deceleration_rate = constraints["max_deceleration_rate"]
        self.target_speed = target_speed if target_speed is not None else self.max_speed

    def __str__(self):
        return (f"FollowWaypointController: step_time: {self.step_time:.16f}, with_braking: "
                f"{int(self.with_braking)}, max_speed: {self.max_speed:.16f}, max_acceleration: "
                f"{self.max_acceleration:.16f}, max_deceleration: {self.max_deceleration:.16f}, "
                f"max_acceleration_rate: {self.max_acceleration_rate:.16f}, "
                f"max_deceleration_rate: {self.max_deceleration_rate:.16f}, target_speed: "
                f"{self.target_speed:.16f}. ")

    def clamp_acceleration(self, candidate_acceleration, acceleration, speed):
        dt = self.step_time
        if speed + (acceleration + self.max_acceleration_rate * dt) * dt < 0.0:
            return min(self.acceleration_with_jerk_constraint(speed, 0.0,
                                                              self.max_acceleration_rate),
                       self.max_acceleration)
        elif speed + (acceleration - self.max_deceleration_rate * dt) * dt > self.target_speed:
            return max(self.acceleration_with_jerk_constraint(speed, self.target_speed,
                                                              self.max_deceleration_rate),
                       -self.max_deceleration)
        else:
            lo, hi = self.acceleration_limits(acceleration, speed)
            return min(max(candidate_acceleration, lo), hi)   # std::clamp

    def analytical_acceleration_for_last_steps(self, remaining_time, remaining_distance,
                                               acceleration, speed):
        dt = self.step_time
        if remaining_time <= dt * 2.0:
            if not self.with_braking or abs(speed) < LOCAL_EPSILON:
                return self.clamp_acceleration(0.0, acceleration, speed)
            raise ControllerError(
                "The speed in the penultimate step for last waypoint is different from zero, "
                f"speed: {speed}, acceleration: {acceleration}, remaining_time: {remaining_time}, "
                f"remaining_distance: {remaining_distance}. {self}")
        elif remaining_time <= dt * 3.0:
            if self.with_braking:
                return self.clamp_acceleration(-speed / dt, acceleration, speed)
            numerator = 2.0 / 3.0 * (remaining_distance - 2.0 * speed * dt)
            return self.clamp_acceleration(numerator / dt ** 2, acceleration, speed)
        elif remaining_time <= dt * 4.0:
            if self.with_braking:
                numerator = 2.0 * (remaining_distance - speed * dt)
                return self.clamp_acceleration(numerator / dt ** 2, acceleration, speed)
        raise TrajectoryError(
            "An analytical calculation of acceleration is not available for a time step greater "
            f"than 4 ({dt * 4}s) in the case of braking and greater than 3 ({dt * 3}s) without "
            "braking.")

    def round_time_to_full_steps_with_tolerance(self, remaining_time_source, time_tolerance):
        dt = self.step_time
        if not math.isfinite(remaining_time_source):
            raise ControllerError(f"Value remaining_time_source ({remaining_time_source}) is NaN "
                                  "or inf - it cannot be rounded.")
        elif remaining_time_source >= SIZE_T_MAX * dt:
            raise ControllerError("Exceeded the range of the variable type <std::size_t>.")
        number_of_steps_source = _steps(remaining_time_source / dt)
        remaining_time = number_of_steps_source * dt
        if (remaining_time_source / dt) - (remaining_time / dt) > 1.0 - time_tolerance:
            return remaining_time + dt + time_tolerance
        return remaining_time + time_tolerance

    def acceleration_with_jerk_constraint(self, current_speed, target_speed, acceleration_rate):
        dt = self.step_time
        delta_speed = target_speed - current_speed
        jerk_magnitude = abs(acceleration_rate)
        steps = max(1.0, _round(math.sqrt(2 * abs(delta_speed) / jerk_magnitude) / dt))
        base_acceleration = delta_speed / (steps * dt)
        sign = 1.0 if delta_speed >= 0.0 else -1.0
        return base_acceleration + sign * jerk_magnitude * dt * (steps - 1.0) / 2.0

    def acceleration_limits(self, acceleration, speed):
        dt = self.step_time
        min_acceleration_zero_speed = self.acceleration_with_jerk_constraint(
            speed, 0.0, self.max_deceleration_rate)
        max_acceleration_target_speed = self.acceleration_with_jerk_constraint(
            speed, self.target_speed, self.max_acceleration_rate)
        lo = max(max(min_acceleration_zero_speed, -self.max_deceleration),
                 acceleration - self.max_deceleration_rate * dt)
        hi = min(min(max_acceleration_target_speed, self.max_acceleration),
                 acceleration + self.max_acceleration_rate * dt)
        if hi + LOCAL_EPSILON < lo - LOCAL_EPSILON:
            raise ControllerError(
                f"Contradictory acceleration limits: local_max_acceleration ({hi}) < "
                f"local_min_acceleration ({lo}) => difference: {hi - lo} for acceleration: "
                f"{acceleration} and speed: {speed}. Target speed: {self.target_speed}. {self}")
        min_speed = speed + lo * dt
        max_speed = speed + hi * dt
        # as written in SSv2 (cpp 194-196): the local max_speed shadows the member there
        bound = min(max_speed, self.target_speed) + LOCAL_EPSILON
        if (max_speed < -LOCAL_EPSILON or max_speed > bound
                or min_speed < -LOCAL_EPSILON or min_speed > bound):
            raise ControllerError(
                f"Incorrect acceleration limits [{lo}, {hi}] for acceleration: {acceleration} "
                f"and speed: {speed} -> min_speed: {min_speed} max_speed: {max_speed}. {self}")
        return lo, hi

    def _brake_step(self, p):
        acceleration, speed = p.accel, p.speed
        clamped = self.clamp_acceleration(acceleration, acceleration, speed)
        if clamped != acceleration:
            p.step(clamped, self.step_time)
        else:
            lo, _ = self.acceleration_limits(acceleration, speed)
            p.step(lo, self.step_time)

    def predicted_stop_without_considering_time(self, step_acceleration, remaining_distance,
                                                status):
        p = Predicted(status.speed, status.accel)
        p.step(step_acceleration, self.step_time)
        while not p.is_immobile(LOCAL_EPSILON):
            if p.traveled_distance > remaining_distance + PREDICTED_DISTANCE_TOLERANCE:
                return None
            self._brake_step(p)
        return p

    def predicted_waypoint_arrival_state(self, step_acceleration, remaining_time,
                                         remaining_distance, status):
        dt = self.step_time

        def brake_until_immobility(p):
            while not p.is_immobile(LOCAL_EPSILON):
                if p.travel_time >= remaining_time:
                    return False
                self._brake_step(p)
            return True

        p = Predicted(status.speed, status.accel)
        if remaining_time < dt:
            return p
        p.step(self.clamp_acceleration(step_acceleration, p.accel, p.speed), dt)
        if self.with_braking:
            braking_check = p.copy()
            if not brake_until_immobility(braking_check):
                return None
            elif abs(braking_check.travel_time - remaining_time) <= dt:
                return braking_check
        while abs(p.accel) > 0.0:
            if p.travel_time >= remaining_time:
                raise ControllerError(
                    "It is not the braking time, but there is no time to achieve acceleration "
                    "equal to 0.0 - the trajectory does not meet the constraint of having an "
                    "acceleration equal to 0.0 on arrival at the followed waypoint, speed: "
                    f"{p.speed}, acceleration: {p.accel}, remaining_time: {remaining_time}, "
                    f"remaining_distance: {remaining_distance} step_acceleration: "
                    f"{step_acceleration}. {self}")
            p.step(self.clamp_acceleration(0.0, p.accel, p.speed), dt)
        if abs(p.speed) <= LOCAL_EPSILON:
            return None
        const_speed_value = p.speed
        if self.with_braking:
            if not brake_until_immobility(p):
                return None
            elif abs(p.travel_time - remaining_time) <= dt:
                return p
        const_speed_distance = remaining_distance - p.traveled_distance
        if const_speed_distance >= sys.float_info.max * const_speed_value:
            raise ControllerError("Exceeded the range of the variable type <double>.")
        const_speed_time = const_speed_distance / const_speed_value
        rounded_time = self.round_time_to_full_steps_with_tolerance(const_speed_time,
                                                                    STEP_TIME_TOLERANCE)
        rounded_distance = rounded_time * const_speed_value
        return Predicted(p.speed, p.accel, rounded_distance + p.traveled_distance,
                         rounded_time + p.travel_time)

    def acceleration_untimed(self, remaining_distance, status):
        """getAcceleration(remaining_distance, ...): no time at any remaining vertex."""
        lo, hi = self.acceleration_limits(status.accel, status.speed)
        step_acceleration = (hi - lo) / NUMBER_OF_ACCELERATION_CANDIDATES
        min_distance_diff = -sys.float_info.max     # numeric_limits<double>::lowest()
        best = None
        for i in range(NUMBER_OF_ACCELERATION_CANDIDATES + 1):
            candidate = lo + i * step_acceleration
            p = self.predicted_stop_without_considering_time(candidate, remaining_distance, status)
            if p is None:
                continue
            distance_diff = remaining_distance - p.traveled_distance
            current_before = distance_diff >= 0
            best_before = min_distance_diff >= 0
            update = False
            if current_before and best_before:
                update = distance_diff < min_distance_diff
            elif current_before and not best_before:
                update = True
            elif not current_before and not best_before:
                update = abs(distance_diff) < abs(min_distance_diff)
            if update:
                min_distance_diff = distance_diff
                best = candidate
        if best is None:
            raise ControllerError(
                f"No acceleration found, speed: {status.speed}, acceleration: {status.accel}, "
                f"remaining_time: no specified, remaining_distance: {remaining_distance}. {self}")
        return best

    def acceleration(self, remaining_time_source, remaining_distance, status):
        """getAcceleration(remaining_time_source, remaining_distance, ...)."""
        dt = self.step_time
        acceleration, speed = status.accel, status.speed
        max_acceleration = acceleration + self.max_acceleration_rate * dt
        if speed + max_acceleration * dt < 0.0:
            return max_acceleration
        min_acceleration = acceleration - self.max_deceleration_rate * dt
        if speed + min_acceleration * dt > self.target_speed:
            return min_acceleration
        lo, hi = self.acceleration_limits(acceleration, speed)
        if (speed + lo * dt * 0.5) * dt > remaining_distance:
            return lo
        elif abs(lo - hi) < LOCAL_EPSILON:
            return lo
        elif not math.isfinite(remaining_time_source):
            return self.acceleration_untimed(remaining_distance, status)
        remaining_time = self.round_time_to_full_steps_with_tolerance(remaining_time_source,
                                                                      STEP_TIME_TOLERANCE)
        if self.with_braking and remaining_time <= dt * 4:
            return self.analytical_acceleration_for_last_steps(remaining_time, remaining_distance,
                                                               acceleration, speed)
        elif remaining_time <= dt * 3:
            return self.analytical_acceleration_for_last_steps(remaining_time, remaining_distance,
                                                               acceleration, speed)
        best = {"time": sys.float_info.max, "distance": sys.float_info.max, "acceleration": None}

        def is_better(time_diff, distance_diff):
            same_time = abs(time_diff - best["time"]) < LOCAL_EPSILON
            time_better = not same_time and abs(time_diff) < abs(best["time"])
            distance_better = distance_diff >= 0 and (
                abs(distance_diff) < abs(best["distance"]) or best["distance"] < 0)
            return time_better or (same_time and distance_better)

        def consider(candidate):
            p = self.predicted_waypoint_arrival_state(candidate, remaining_time,
                                                      remaining_distance, status)
            if p is not None:
                time_diff = remaining_time - p.travel_time
                distance_diff = remaining_distance - p.traveled_distance
                if is_better(time_diff, distance_diff):
                    best["time"], best["distance"] = time_diff, distance_diff
                    best["acceleration"] = candidate

        consider(lo)
        if lo < 0.0 and hi > 0.0:
            consider(0.0)
        consider(hi)
        step_acceleration = (hi - lo) / NUMBER_OF_ACCELERATION_CANDIDATES
        if step_acceleration > LOCAL_EPSILON:
            for i in range(1, NUMBER_OF_ACCELERATION_CANDIDATES):
                consider(lo + i * step_acceleration)
        if best["acceleration"] is None:
            raise ControllerError(
                f"No acceleration found, speed: {speed}, acceleration: {acceleration}, "
                f"remaining_time: {remaining_time}, remaining_time_source {remaining_time_source}"
                f", remaining_distance: {remaining_distance}. {self}")
        if best["time"] <= -dt + STEP_TIME_TOLERANCE:
            return hi
        elif best["time"] >= dt - STEP_TIME_TOLERANCE:
            return lo
        elif abs(best["time"]) < dt and best["distance"] > PREDICTED_DISTANCE_TOLERANCE:
            raise ControllerError(
                "It is not possible to stop with the expected accuracy of the distance from the "
                "waypoint - the trajectory does not meet the constraints. Check if the specified "
                "time is not too short for the constraints involved.")
        return best["acceleration"]


def _round(x):
    """std::round: half away from zero (Python's round is half to even)."""
    return math.floor(x + 0.5) if x >= 0 else -math.floor(-x + 0.5)


class FollowTrajectory:
    """One entity's FollowTrajectoryAction (followingMode="position", a polyline).

    pose: [x, y, z, yaw] at the action's start (prepended as vertices[0]); speed: its speed then
    (a SpeedAction completing on the same tick has already set it); vertices: [x, y, z, time]
    per vertex, time None for an untimed one, already offset and scaled by the Timing;
    timing: "relative" or "absolute"; constraints: the entity's dynamic constraints (see the
    module docstring), None for the defaults; target_speed: the untimed target speed, None for
    the current speed; start_time: the simulation time the action starts (base_time, for
    relative timing); status_time: the entity's status time then, None for start_time.

    SSv2's status time is not always the simulation time (scensim issue 225): startNpcLogic
    stamps every entity with the time then (traffic_simulator entity_manager.cpp 45-51), and only
    a behaviour that writes a status moves it (action_node.cpp 432 and 524, current + step;
    follow_trajectory.cpp 560, status + step). An entity held by FollowLane's stopEntity, off
    every lanelet, keeps its old time, and an action started on it reads base_time +
    vertex.time - status.time (follow_trajectory.cpp 269-270): a first vertex at relative time 0
    where it stands becomes a leg as long as it was held. The caller passes the entity's time.

    distance(a, b): SSv2's distance_along_lanelet, Euclidean by default. on_lanelet(position):
    whether the entity matches a lanelet there (velocity_from_speed then keeps its own pitch),
    False by default. step(t) advances one step and returns [x, y, z, yaw].

    `finished` is set on the step where makeUpdatedStatus returns nullopt (the behaviour node
    returns SUCCESS, the pose stays). `done` is set COMPLETION_STEPS steps later, on the tick
    SSv2's storyboard puts the action in its completeState (issue 226). SSv2's frame evaluates
    the storyboard, then updates the entities; FollowTrajectoryAction::accomplished reads the
    actor's current behaviour from the behaviour tree's last tick (follow_trajectory_action.cpp
    53-68). A node's SUCCESS does not change the current action (transition_event.cpp), so the
    evaluation right after the nullopt update still reads follow_polyline_trajectory; the next
    update ticks the tree with the request reset, and the evaluation after it completes the
    action (running, endTransition and completeState in that one evaluation,
    storyboard_element.hpp 267-285). The batch's step updates the entities and then evaluates
    at the new time, so its nullopt step already is SSv2's first evaluation after nullopt, and
    the completion is one step after it.
    """

    def __init__(self, kind, pose, speed, vertices, timing, constraints, target_speed,
                 start_time, step_time, closed=False, distance=None, on_lanelet=None,
                 pitch=0.0, status_time=None):
        if timing not in ("relative", "absolute"):
            raise ValueError(f"timing {timing!r}")
        self.kind = kind
        self.constraints = dict(constraints) if constraints else dict(DEFAULT_CONSTRAINTS)
        self.constraints.pop("from", None)
        self.step_time = step_time
        self.target_speed = target_speed
        self.distance = distance or euclidean
        self.on_lanelet = on_lanelet or (lambda _position: False)
        self.closed = closed
        self.base_time = start_time if timing == "relative" else math.nan
        x, y, z, yaw = pose
        self.status = Status(x, y, z, yaw, pitch, speed, 0.0,
                             start_time if status_time is None else status_time)
        self.frame_time = start_time        # the simulation time of the next step
        nan = math.nan
        self.vertices = [(x, y, z, nan)] + [
            (v[0], v[1], v[2], nan if v[3] is None else float(v[3])) for v in vertices]
        self.finished = False
        self.done = False
        self._since_finished = 0

    def pose(self):
        s = self.status
        return [s.x, s.y, s.z, s.yaw]

    def step(self, t=None):
        if self.finished:
            self._since_finished += 1
            self.done = self._since_finished >= COMPLETION_STEPS
            return self.pose()
        if t is not None and abs(t - self.frame_time) > self.step_time / 2:
            raise ValueError(f"step at t={t}, the action's frame is at {self.frame_time}")
        self.frame_time += self.step_time
        updated = self.make_updated_status(self.status)
        if updated is None:
            self.finished = True
        else:
            self.status = updated
        return self.pose()

    # makeUpdatedStatus (follow_trajectory.cpp 99-876)
    def make_updated_status(self, es):
        dt = self.step_time
        verts = self.vertices
        cons = self.constraints

        def previous_waypoint():
            return verts[0]

        def target_waypoint():
            return verts[1]

        def nearest_timed_index():
            for i in range(1, len(verts)):
                if math.isfinite(verts[i][3]):
                    return i
            return len(verts)

        def is_nearest_timed_waypoint_final():
            return nearest_timed_index() >= len(verts) - 1

        def is_target_waypoint_final():
            return len(verts) == 2

        def distance_to_waypoint(i):
            if i == 0:
                return self.distance(es.position, verts[0][:3])
            accumulated = self.distance(es.position, target_waypoint()[:3])
            for j in range(1, i):
                accumulated += self.distance(verts[j][:3], verts[j + 1][:3])
            return accumulated

        def distance_to_target_waypoint():
            return distance_to_waypoint(1)

        def distance_to_timed_or_final_waypoint():
            i = nearest_timed_index()
            return distance_to_waypoint(i if i != len(verts) else len(verts) - 1)

        def remaining_time_to_waypoint(vertex):
            if not math.isfinite(vertex[3]):
                return math.nan
            base = self.base_time if math.isfinite(self.base_time) else 0.0
            remaining = base + vertex[3] - es.time
            return remaining if remaining != 0.0 else EPSILON

        def remaining_time_to_target_waypoint():
            return remaining_time_to_waypoint(target_waypoint())

        def remaining_time_to_nearest_timed_waypoint():
            i = nearest_timed_index()
            return remaining_time_to_waypoint(verts[i]) if i != len(verts) else math.nan

        def validate():
            # validate_entity_status, validate_trajectory, validate_acceleration_constraints
            if not all(math.isfinite(c) for c in es.position):
                raise TrajectoryError("coordinate value contains NaN or infinity")
            if not (math.isfinite(es.accel) and math.isfinite(es.speed)):
                raise TrajectoryError("acceleration or velocity contains NaN or infinity")
            if len(verts) < 2:
                raise TrajectoryError("Trajectory must have at least 2 waypoints: previous and "
                                      "target. Case with single target waypoint is not "
                                      "supported.")
            for v in verts[:2]:
                if not all(math.isfinite(c) for c in v[:3]):
                    raise TrajectoryError("waypoint position contains NaN or infinity")
            max_a = min(es.accel + cons["max_acceleration_rate"] * dt, cons["max_acceleration"])
            min_a = max(es.accel - cons["max_deceleration_rate"] * dt, -cons["max_deceleration"])
            if not (math.isfinite(max_a) and math.isfinite(min_a)):
                raise TrajectoryError("acceleration limit is NaN or infinity")
            # validate_arrival_time
            i = nearest_timed_index()
            if i != len(verts):
                remaining = remaining_time_to_waypoint(verts[i])
                if math.isfinite(remaining) and remaining < -dt:
                    raise TrajectoryError(
                        f"Vehicle failed to reach the trajectory waypoint at the specified time. "
                        f"The specified time is {verts[i][3]}; current time {es.time}; distance "
                        f"{distance_to_waypoint(i)}.")

        def step_displacement_vector(desired_velocity):
            current_speed = abs(es.speed)          # norm(twist.linear): y and z are 0
            desired_speed = norm(desired_velocity)
            if desired_speed > EPSILON:
                direction = tuple(c / desired_speed for c in desired_velocity)
            else:
                direction = direction_vector(1.0, es.yaw, es.pitch)
            f = (current_speed + desired_speed) * 0.5 * dt
            return tuple(c * f for c in direction)

        def previous_target_waypoint_direction():
            p, q = previous_waypoint(), target_waypoint()
            v = (q[0] - p[0], q[1] - p[1], q[2] - p[2])
            if norm(v) > EPSILON:                  # follow_trajectory.cpp 475
                return direction_angles(v)
            return es.yaw, es.pitch

        def update_entity_status(desired_velocity):
            validate()
            if not all(math.isfinite(c) for c in desired_velocity):
                raise TrajectoryError("desired velocity contains NaN or infinity")
            d = step_displacement_vector(desired_velocity)
            yaw, pitch = previous_target_waypoint_direction()
            speed = norm(desired_velocity)
            return Status(es.x + d[0], es.y + d[1], es.z + d[2], yaw, pitch, speed,
                          (speed - es.speed) / dt, es.time + dt)

        def constrained_brake_velocity(speed):
            controller = FollowWaypointController(cons, dt, True, 0.0)
            deceleration = max(
                controller.acceleration_with_jerk_constraint(speed, 0.0,
                                                             cons["max_deceleration_rate"]),
                -cons["max_deceleration"])
            return direction_vector(speed + deceleration * dt, es.yaw, es.pitch)

        def velocity_from_speed(target, speed):
            dx, dy = target[0] - es.x, target[1] - es.y
            if self.on_lanelet(es.position):
                pitch = es.pitch
            else:
                pitch = math.atan2(target[2] - es.z, math.hypot(dy, dx))
            yaw = math.atan2(dy, dx)
            return (math.cos(pitch) * math.cos(yaw) * speed,
                    math.cos(pitch) * math.sin(yaw) * speed, math.sin(pitch) * speed)

        def desired_velocity():
            untimed = not math.isfinite(remaining_time_to_nearest_timed_waypoint())
            target_speed = self.target_speed if self.target_speed is not None else es.speed
            controller = FollowWaypointController(
                cons, dt, is_nearest_timed_waypoint_final(), target_speed if untimed else None)
            try:
                desired_acceleration = controller.acceleration(
                    remaining_time_to_nearest_timed_waypoint(),
                    distance_to_timed_or_final_waypoint(), es)
            except ControllerError as e:
                raise ControllerError(f"controller operation problem encountered. {e}") from e
            desired_speed = es.speed + desired_acceleration * dt
            v = velocity_from_speed(target_waypoint(), desired_speed)
            if not (math.isfinite(desired_acceleration) and math.isfinite(desired_speed)
                    and all(math.isfinite(c) for c in v)):
                raise TrajectoryError("desired motion contains NaN or infinity")
            return v

        def discard_previous_waypoint_and_recurse():
            if math.isfinite(self.base_time) and math.isfinite(target_waypoint()[3]):
                self.base_time = es.time            # follow_trajectory.cpp 723-725
            verts.append(verts.pop(0))              # std::rotate by one
            if not self.closed:
                verts.pop()
            return self.make_updated_status(es)

        def handle_intermediate_waypoint(distance, remaining_time):
            next_velocity = desired_velocity()
            this_step_distance = norm(step_displacement_vector(next_velocity))
            if not math.isfinite(remaining_time):
                if this_step_distance >= distance or distance < LOCAL_EPSILON:
                    return discard_previous_waypoint_and_recurse()
                return update_entity_status(next_velocity)
            if is_definitely_less_than(remaining_time, dt / 2.0):
                if this_step_distance >= distance or distance < LOCAL_EPSILON:
                    return discard_previous_waypoint_and_recurse()
                raise TrajectoryError(
                    f"Vehicle at time {es.time}s (remaining time is {remaining_time}s), has "
                    "completed a trajectory to the nearest waypoint with specified time equal to "
                    f"{target_waypoint()[3]}s at a distance equal to {distance} from that "
                    f"waypoint which is greater than this step distance: {this_step_distance}")
            return update_entity_status(next_velocity)

        def is_entity_immobile():
            return abs(es.speed) < LOCAL_EPSILON and abs(es.accel) < LOCAL_EPSILON

        def handle_final_waypoint(distance, remaining_time):
            threshold = REMAINING_DISTANCE_TOLERANCE
            if is_entity_immobile() and distance <= threshold:
                if not math.isfinite(remaining_time):
                    return None
                elif is_definitely_less_than(remaining_time, dt / 2.0):
                    return None
                return update_entity_status((0.0, 0.0, 0.0))
            if is_entity_immobile() and distance > threshold:
                if distance < distance_to_waypoint(0):
                    raise TrajectoryError(
                        "Vehicle is immobile and only final waypoint left, but distance to final "
                        f"waypoint is {distance} m, which exceeds the threshold of {threshold} m.")
            if distance <= threshold:
                return update_entity_status(constrained_brake_velocity(es.speed))
            return update_entity_status(desired_velocity())

        if is_target_waypoint_final():
            return handle_final_waypoint(distance_to_target_waypoint(),
                                         remaining_time_to_target_waypoint())
        return handle_intermediate_waypoint(distance_to_target_waypoint(),
                                            remaining_time_to_target_waypoint())
