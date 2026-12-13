"""A default pedestrian's lane following, SSv2's FollowLane outside a FollowTrajectoryAction
(scensim issue 308; roadmap 092; the user's ruling of 2026-12-13: ported with SSv2's quirks).
The scalar form, one pedestrian, on the host: the batch's scalar engine runs it per slot and
pedestrian, and the torch engines' rows are held to it.

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43):
- PedestrianEntity::onUpdate (traffic_simulator entity/pedestrian_entity.cpp 295-310) hands the
  behaviour the entity's target speed (none unless a SpeedAction set one) and the route
  planner's lanelets, getRouteLanelets(100): with no waypoints (a pedestrian's AcquirePosition
  is refused in the batch) followingLanelets(lane, 100, true) on VEHICLE_WITH_ROAD_SHOULDER
  (route_planner.cpp 40-64; the route requestFollowTrajectory sets is overwritten there before
  every update, so it never reaches FollowLane);
- FollowLane::doAction (behavior_tree_plugin pedestrian/follow_lane_action.cpp 196-219): off
  every lanelet, stopEntity (speed, acceleration and jerk 0; the status time is not written);
  on one, the following lanelets within getHorizon() = clamp(5 v, 20, 50) m; with no target,
  the target is their lowest speed limit, taken again every tick (the node re-reads
  target_speed_ from the blackboard, action_node.cpp 86); obstacle detection is off by default
  (pedestrian_ignore_see_around "blind"); then calculateUpdatedEntityStatus;
- ActionNode::calculateUpdatedEntityStatus (action_node.cpp 410-447): getDynamicStates on the
  behaviour's constraints (the message's 10 / 3 / 10 / 3 / 50 until a reset; issue 299's
  jobs), the lanelet pose moved (v1 + v) / 2 dt along the route (alongLaneletPose,
  lanelet_wrapper/pose.cpp 302-327: canonicalized along the route, 372-399, else clamped to
  the end of the road), the map pose toMapPose (the centreline spline's point at s, offset
  along its normal; the yaw the tangent's plus the pose's own relative yaw), the status time
  current + dt. The pose stays a valid lanelet pose (CanonicalizedEntityStatus::set,
  entity_status.cpp 65-82), so it is never matched to the map again while it lane-follows;
- after the update, isAtEndOfLanelets (one following lanelet and s at least the lanelet's
  length, utils/pose.cpp 389-394) stops it where it is (stopAtCurrentPosition: speed,
  acceleration and jerk 0) and skips onPostUpdate (the jobs' POST_UPDATE).

The state of a lane-following pedestrian (`LanePose`, and the engines' per-pedestrian speed,
status acceleration and status time): lanelet id, s (m along its centreline spline), offset (m
along the spline's normal, left positive) and rel (rad: its yaw less the tangent's at s).
"""
import math
from typing import NamedTuple, Optional

import torch

from . import npc

ROUTE_HORIZON = 100.0       # getRouteLanelets' default horizon
HORIZON_GAIN, HORIZON_MIN, HORIZON_MAX = 5.0, 20.0, 50.0     # ActionNode::getHorizon


class LanePose(NamedTuple):
    lane: int
    s: float
    offset: float
    rel: float


class Step(NamedTuple):
    pose: LanePose
    x: float
    y: float
    yaw: float
    v: float
    a: float
    jerk: float
    stopped: bool           # isAtEndOfLanelets: stopped where it is, POST_UPDATE skipped


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def match(world, x, y, yaw) -> Optional[LanePose]:
    """The pedestrian's lanelet pose from its map pose (crosswalks included), or None: off
    every lanelet. The same match as the held check's (trajectories `_on_lanelet`)."""
    m = world.lanelet_pose(x, y, yaw, lanes=world.nearby(x, y, include_crosswalk=True))
    if m is None:
        return None
    lane, s, off = m
    return LanePose(int(lane), float(s), float(off), _wrap(yaw - world.spline(lane).yaw(s)))


def target_speed(world, lane, v, target):
    """FollowLane's target: `target` (m/s, None when no SpeedAction set one), else the lowest
    speed limit of the following lanelets within the horizon at speed `v`."""
    if target is not None:
        return float(target)
    horizon = min(max(v * HORIZON_GAIN, HORIZON_MIN), HORIZON_MAX)
    return min(world.lanelets[k]["speed_limit"] for k in world.following(lane, horizon, True))


def along_route(world, lane, s, route):
    """alongLaneletPose once s is moved forward: canonicalizeLaneletPose(pose, route), its inner
    loop as SSv2 writes it (it goes on over the old lanelet's next ids after a switch), else the
    end of the road (s clamped to that lanelet's length)."""
    if s < 0:
        raise ValueError("a pedestrian's lane following moved backward (not in SSv2's FollowLane)")
    while s > world.length(lane):
        found = False
        for nxt in list(world.lanelets[lane]["following"]):
            if nxt in route:
                found = True
                s -= world.length(lane)
                lane = nxt
        if not found:
            return lane, world.length(lane)
    return lane, s


def step(world, pose: LanePose, v, a, target, constraints, dt) -> Step:
    """One update of a lane-following pedestrian: `v` and `a` its status speed and acceleration,
    `target` as `target_speed`, `constraints` the behaviour's (a dict of npc's five keys)."""
    t = lambda q: torch.tensor(float(q), dtype=torch.float64)   # noqa: E731
    goal = target_speed(world, pose.lane, v, target)
    c = npc.Constraints(**{k: t(constraints[k]) for k in npc.DEFAULT_CONSTRAINTS})
    v1, a1, j1 = (float(q) for q in npc.dynamic_states(t(goal), c, t(v), t(a), dt))
    d = (v1 + v) / 2.0 * dt
    route = world.following(pose.lane, ROUTE_HORIZON, True)
    lane, s = along_route(world, pose.lane, pose.s + d, route)
    sp = world.spline(lane)
    x, y, _ = sp.point(s, pose.offset)
    yaw = sp.yaw(s) + pose.rel
    stopped = len(world.following(lane, ROUTE_HORIZON, True)) == 1 and world.length(lane) <= s
    if stopped:
        v1, a1, j1 = 0.0, 0.0, 0.0
    return Step(LanePose(lane, s, pose.offset, pose.rel), x, y, yaw, v1, a1, j1, stopped)
