"""A default pedestrian's lane following in the batch (scensim issue 308; roadmap 092). The
user's ruling of 2026-12-13: port it with SSv2's quirks.

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43), outside a FollowTrajectoryAction:
- PedestrianEntity::onUpdate (traffic_simulator entity/pedestrian_entity.cpp 295-310) hands the
  behaviour the entity's target speed (nullopt unless a SpeedAction set one) and the route
  planner's lanelets, getRouteLanelets(100): with no waypoints, followingLanelets(lane, 100,
  true) on VEHICLE_WITH_ROAD_SHOULDER (route_planner.cpp 40-64);
- FollowLane::doAction (behavior_tree_plugin pedestrian/follow_lane_action.cpp 196-219): off
  every lanelet, stopEntity (speed, acceleration and jerk 0; the status time untouched); on one,
  the following lanelets within getHorizon() = clamp(5 v, 20, 50) m; with no target, the target
  is their lowest speed limit, taken again every tick (the node re-reads target_speed_ from the
  blackboard, action_node.cpp 86); obstacle detection is off by default
  (pedestrian_ignore_see_around "blind"); then calculateUpdatedEntityStatus;
- ActionNode::calculateUpdatedEntityStatus (action_node.cpp 410-447): getDynamicStates with the
  behaviour's constraints (the message's 10 / 3 / 10 / 3 / 50 until a reset, issue 299's jobs
  after one), the lanelet pose moved (v1 + v) / 2 dt along the route (alongLaneletPose,
  lanelet_wrapper/pose.cpp 302-327: canonicalized along the route, else clamped to the end of
  the road), the map pose toMapPose (the spline's point and normal offset; the yaw the
  tangent's plus the pose's own relative yaw), the status time current + dt. The lanelet pose
  stays valid, so it is never matched again while the pedestrian lane-follows;
- after the update, isAtEndOfLanelets (one following lanelet and s at least the lanelet's
  length, utils/pose.cpp 389-394) stops it where it is (stopAtCurrentPosition) and skips
  onPostUpdate (the jobs' POST_UPDATE).

The reference below transcribes that, one pedestrian, on the batch's LaneletWorld and
npc.dynamic_states (SSv2's LongitudinalSpeedPlanner, line for line). The batch runs each
scenario with the ego held away, on the three engines.
"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import town01_world  # noqa: E402
from test_pedestrian_speed_action import (CATALOGS, DT, EGO, MSG_DEFAULTS, START_FRAMES,  # noqa: E402
                                          cmds)

TOL = 1e-9                                # m and m/s: the batch against the reference
ROAD = (132.53, -335.89, -0.0003)         # town01_tour's p_bottom add: road lanelet 10281
WALKWAY = (-7.33, -144.96, 1.5708)        # p_west_ego's: walkway 25678, speed limit 0
ROUTE_HORIZON = 100.0                     # getRouteLanelets' default horizon


def wp(x, y, h):
    return f'<WorldPosition x="{x}" y="{y}" z="0.3" h="{h}" p="0" r="0" />'


def step_speed(v):
    return ('<PrivateAction><LongitudinalAction><SpeedAction><SpeedActionDynamics '
            'dynamicsShape="step" value="0" dynamicsDimension="time" /><SpeedActionTarget>'
            f'<AbsoluteTargetSpeed value="{v}" /></SpeedActionTarget></SpeedAction>'
            '</LongitudinalAction></PrivateAction>')


def fta(vertices):
    vs = "".join(f'<Vertex time="{t}"><Position>{wp(x, y, 0.0)}</Position></Vertex>'
                 for x, y, t in vertices)
    return ('<PrivateAction><RoutingAction><FollowTrajectoryAction initialDistanceOffset="0">'
            '<TimeReference><Timing domainAbsoluteRelative="relative" offset="0" scale="1" />'
            '</TimeReference><TrajectoryFollowingMode followingMode="position" /><TrajectoryRef>'
            '<Trajectory name="t" closed="false"><ParameterDeclarations /><Shape><Polyline>'
            f'{vs}</Polyline></Shape></Trajectory></TrajectoryRef></FollowTrajectoryAction>'
            '</RoutingAction></PrivateAction>')


def event(name, at, action):
    return (f'<Event name="{name}" priority="parallel"><Action name="{name}_0">{action}</Action>'
            '<StartTrigger><ConditionGroup><Condition name="c" delay="0" conditionEdge="none">'
            f'<ByValueCondition><SimulationTimeCondition value="{at}" rule="greaterThan" />'
            '</ByValueCondition></Condition></ConditionGroup></StartTrigger></Event>')


def scenario(pose, init_speed=None, events=()):
    """The walker at `pose` in Init (with a step SpeedAction there when `init_speed`), the ego
    held at EGO, `events` on the walker."""
    speed = ('' if init_speed is None else step_speed(init_speed))
    xml = f'''<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader author="243" date="2026-12-13T00:00:00+00:00" description="issue 308" revMajor="1" revMinor="2" />
  <ParameterDeclarations />
  <CatalogLocations><VehicleCatalog><Directory path="$(env SCENSIM_VEHICLES)" /></VehicleCatalog></CatalogLocations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01" /></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego">
      <CatalogReference catalogName="vehicles" entryName="tesla_model3" />
      <ObjectController><Controller name="Autoware"><Properties /></Controller></ObjectController>
    </ScenarioObject>
    <ScenarioObject name="walker">
      <Pedestrian model="unspecified" mass="70.0" name="walker" pedestrianCategory="pedestrian">
        <BoundingBox><Center x="0.0" y="0.0" z="0.9" /><Dimensions width="0.6" length="0.6" height="1.8" /></BoundingBox>
        <Properties />
      </Pedestrian>
    </ScenarioObject>
  </Entities>
  <Storyboard>
    <Init><Actions>
      <Private entityRef="ego"><PrivateAction><TeleportAction><Position>
        {wp(EGO['x'], EGO['y'], EGO['yaw'])}</Position></TeleportAction></PrivateAction></Private>
      <Private entityRef="walker"><PrivateAction><TeleportAction><Position>
        {wp(*pose)}</Position></TeleportAction></PrivateAction>{speed}</Private>
    </Actions></Init>
    <Story name="s"><Act name="a">
      <ManeuverGroup maximumExecutionCount="1" name="g">
        <Actors selectTriggeringEntities="false"><EntityRef entityRef="walker" /></Actors>
        <Maneuver name="m">{"".join(events) or event("idle", 1e9, step_speed(0.0))}</Maneuver>
      </ManeuverGroup>
      <StartTrigger><ConditionGroup><Condition name="act" delay="0" conditionEdge="none">
        <ByValueCondition><SimulationTimeCondition value="0" rule="greaterThan" /></ByValueCondition>
      </Condition></ConditionGroup></StartTrigger>
    </Act></Story>
    <StopTrigger />
  </Storyboard>
</OpenSCENARIO>
'''
    p = Path(tempfile.mkdtemp()) / "issue308.xosc"
    p.write_text(xml)
    return p


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class LaneFollowing:
    """SSv2's pedestrian outside its action, one entity, from the module docstring's lines."""

    def __init__(self, world, pose, speed=0.0, target=None, time=0.0):
        self.w = world
        self.x, self.y, self.yaw = pose
        self.v, self.a, self.j = speed, 0.0, 0.0
        self.target = target
        self.time = time
        self.cons = dict(MSG_DEFAULTS)
        self.lp = None
        self.match()

    def match(self):
        """The entity's lanelet pose from its map pose, crosswalks included, with the relative
        yaw toMapPose adds back."""
        w = self.w
        m = w.lanelet_pose(self.x, self.y, self.yaw,
                           lanes=w.nearby(self.x, self.y, include_crosswalk=True))
        if m is None:
            self.lp = None
            return
        lane, s, off = m
        self.lp = [lane, s, off, _wrap(self.yaw - w.spline(lane).yaw(s))]

    def _limit(self, lanes):
        return min(self.w.lanelets[k]["speed_limit"] for k in lanes)

    def _along(self, lane, s, route):
        """alongLaneletPose(pose, route, distance) once s is moved: pose.cpp 302-327 and
        canonicalizeLaneletPose(pose, route) 372-399, the inner loop as written (it goes on
        over the old lanelet's next ids after a switch)."""
        w = self.w
        if s < 0:
            raise AssertionError("backward along a route: not in these scenarios")
        while s > w.length(lane):
            found = False
            for nxt in list(w.lanelets[lane]["following"]):
                if nxt in route:
                    found = True
                    s -= w.length(lane)
                    lane = nxt
            if not found:       # the end of the road: clamped there
                return lane, w.length(lane)
        return lane, s

    def update(self, dt):
        """One entity update; returns (x, y, yaw, v)."""
        if self.lp is None:                         # stopEntity
            self.v, self.a, self.j = 0.0, 0.0, 0.0
            return self.x, self.y, self.yaw, 0.0
        from scensim_batch import npc
        w = self.w
        lane, s, off, rel = self.lp
        horizon = min(max(self.v * 5.0, 20.0), 50.0)
        target = self.target if self.target is not None else self._limit(
            w.following(lane, horizon, True))
        t = lambda q: torch.tensor(q, dtype=torch.float64)   # noqa: E731
        c = npc.Constraints(**{k: t(v) for k, v in self.cons.items()})
        v1, a1, j1 = (float(q) for q in npc.dynamic_states(t(target), c, t(self.v), t(self.a),
                                                            dt))
        d = (v1 + self.v) / 2.0 * dt
        lane, s = self._along(lane, s + d, w.following(lane, ROUTE_HORIZON, True))
        sp = w.spline(lane)
        self.x, self.y, _ = sp.point(s, off)
        self.yaw = sp.yaw(s) + rel
        self.v, self.a, self.j = v1, a1, j1
        self.lp = [lane, s, off, rel]
        self.time += dt
        if len(w.following(lane, ROUTE_HORIZON, True)) == 1 and w.length(lane) <= s:
            self.v, self.a, self.j = 0.0, 0.0, 0.0  # stopAtCurrentPosition
        return self.x, self.y, self.yaw, self.v


@unittest.skipIf(torch is None, "needs torch and sim_vehicle_ecu")
class PedestrianLaneFollowing(unittest.TestCase):
    ENGINE = None

    @classmethod
    def setUpClass(cls):
        cls.world, why = town01_world()
        if cls.world is None:
            raise unittest.SkipTest(why)

    def run_batch(self, path, seconds):
        from scensim_batch import compile as C, core, playback
        c = C.compile_scenario(path, [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=START_FRAMES, step_time=DT, trajectories=self.ENGINE)
        run.reset()
        from scensim_batch.storyboard import COMPLETE, RUNNING
        i = c.index("walker")
        frames = []
        self.started = {}       # event -> the frame whose evaluation started it
        for k in range(int(round(seconds / DT))):
            obs = run.step(cmds(1), DT)
            frames.append((float(run.ctx.t[0]),
                           tuple(float(obs[q][0, i]) for q in ("x", "y", "yaw", "v"))))
            for n in run.storyboard.nodes:
                if (n.kind == "event" and n.name not in self.started
                        and int(run.storyboard.state[id(n)][0]) in (RUNNING, COMPLETE)):
                    self.started[n.name] = k
        self.assertEqual(run.storyboard.errors, {})
        return run, frames

    def trajectory(self, pose, speed, accel, vertices, t, status_time):
        """The reference's FollowTrajectory (issue 225's scalar port), started in the
        evaluation at `t` from `pose` (x, y, yaw), `speed` and the status acceleration `accel`."""
        from scensim_batch import follow_trajectory as fta
        f = fta.FollowTrajectory(
            kind="pedestrian", pose=[pose[0], pose[1], 0.0, pose[2]], speed=speed,
            vertices=[[x, y, 0.0, tt] for x, y, tt in vertices], timing="relative",
            constraints=dict(MSG_DEFAULTS), target_speed=None, start_time=t, step_time=DT,
            distance=fta.lanelet_distance(self.world, "pedestrian"), status_time=status_time)
        f.status.accel = accel
        return f

    def assert_follows(self, frames, ref, until=None):
        n = 0
        for t, pose in frames:
            if until is not None and t > until:
                break
            want = ref.update(DT)
            d = math.hypot(pose[0] - want[0], pose[1] - want[1])
            self.assertLessEqual(d, TOL, f"t={t:.2f}: {d:.3e} m from SSv2's lane following")
            self.assertLessEqual(abs(pose[3] - want[3]), TOL,
                                 f"t={t:.2f}: speed {pose[3]} against {want[3]}")
            self.assertLessEqual(abs(_wrap(pose[2] - want[2])), TOL, f"t={t:.2f}: yaw")
            n += 1
        self.assertGreater(n, 20)
        return n

    def test_p0_the_poses(self):
        """The test's own poses: the road pose on lanelet 10281, the walkway's on 25678 (speed
        limit 0)."""
        w = self.world
        r = w.lanelet_pose(*ROAD, lanes=w.nearby(*ROAD[:2], include_crosswalk=True))
        k = w.lanelet_pose(*WALKWAY, lanes=w.nearby(*WALKWAY[:2], include_crosswalk=True))
        self.assertEqual(r[0], 10281)
        self.assertEqual(k[0], 25678)
        self.assertEqual(w.lanelets[25678]["speed_limit"], 0.0)
        self.assertGreater(w.lanelets[10281]["speed_limit"], 10.0)

    def test_l1_no_target_walks_at_the_roads_speed_limit(self):
        """No target speed: the following lanelets' lowest speed limit (11.17 m/s here), on the
        message's constraints (10 m/s^2): the quirk the user's ruling keeps."""
        run, frames = self.run_batch(scenario(ROAD), 6.0)
        self.assert_follows(frames, LaneFollowing(self.world, ROAD))
        self.assertGreater(frames[-1][1][3], 10.0)

    def test_l2_a_step_target_walks_at_it(self):
        """A step SpeedAction in Init (speed and target 1.5): it walks the lane at 1.5."""
        run, frames = self.run_batch(scenario(ROAD, init_speed=1.5), 6.0)
        self.assert_follows(frames, LaneFollowing(self.world, ROAD, speed=1.5, target=1.5))
        self.assertAlmostEqual(frames[-1][1][3], 1.5, delta=TOL)

    def test_l3_facing_against_the_lane_it_walks_along_it(self):
        """Facing against its lanelet (the relative yaw near pi) it still moves along s, its yaw
        the lane's plus pi: SSv2 moves the lanelet pose forward whatever the yaw."""
        pose = (ROAD[0], ROAD[1], ROAD[2] + math.pi)
        run, frames = self.run_batch(scenario(pose, init_speed=1.5), 4.0)
        self.assert_follows(frames, LaneFollowing(self.world, pose, speed=1.5, target=1.5))

    def test_l4_a_walkway_without_a_target_stands_and_its_time_moves(self):
        """On a walkway (speed limit 0) with no target it stays, but lane following writes its
        status time each update: a trajectory started then starts from the current time, not
        from the 0.0 a held pedestrian keeps (issue 225). The trajectory's first leg is timed,
        so the start time shows in where it is."""
        far = [(WALKWAY[0] - 2.0, WALKWAY[1], 4.0), (WALKWAY[0] - 4.0, WALKWAY[1], 8.0)]
        run, frames = self.run_batch(scenario(WALKWAY, events=[event("walk", 1.0, fta(far))]),
                                     6.0)
        ref = LaneFollowing(self.world, WALKWAY)
        j = self.started["walk"]
        for t, pose in frames[:j + 1]:
            want = ref.update(DT)
            self.assertLessEqual(math.hypot(pose[0] - want[0], pose[1] - want[1]), TOL)
            self.assertEqual(pose[3], 0.0)
        t0 = frames[j][0]
        self.assertAlmostEqual(ref.time, t0, delta=1e-9)
        # from where lane following put it: toMapPose of its lanelet pose, the spline's
        # projection (0.5 mm from the spawn here), even standing
        f = self.trajectory((ref.x, ref.y, ref.yaw), 0.0, ref.a, far, t0, ref.time)
        for t, pose in frames[j + 1:j + 31]:
            want = f.step()
            self.assertLessEqual(math.hypot(pose[0] - want[0], pose[1] - want[1]), TOL,
                                 f"t={t:.2f}: the trajectory from the lane-follow's time")

    def test_l5_it_stops_at_the_end_of_its_lanelets(self):
        """A walkway has no follower: walking it at 1.5 m/s, it stops where s reaches the
        lanelet's length (stopAtCurrentPosition), and stays."""
        w = self.world
        length = w.length(25678)
        sp = w.spline(25678)
        x, y, _ = sp.point(length - 2.0, 0.0)
        pose = (x, y, sp.yaw(length - 2.0))
        run, frames = self.run_batch(scenario(pose, init_speed=1.5), 3.0)
        self.assert_follows(frames, LaneFollowing(self.world, pose, speed=1.5, target=1.5))
        ex, ey, _ = sp.point(length, 0.0)
        self.assertLessEqual(math.hypot(frames[-1][1][0] - ex, frames[-1][1][1] - ey), 1e-6)
        self.assertEqual(frames[-1][1][3], 0.0)

    def test_l6_after_a_trajectory_that_ends_on_a_lanelet_it_lane_follows(self):
        """A trajectory that ends on the walkway (issue 307's b1, which ended the slot until
        this port): its end pose is matched, and it lane-follows from the trajectory's speed
        and status acceleration; with no target, toward the walkway's limit, 0."""
        off = (-9.5, -150.0, 1.5708)
        verts = [(-7.33, -147.0, 2.0), (WALKWAY[0], WALKWAY[1], 4.0)]
        run, frames = self.run_batch(scenario(off, events=[event("walk", 0.5, fta(verts))]),
                                     12.0)
        j = self.started["walk"]
        f = self.trajectory(off, 0.0, 0.0, verts, frames[j][0], 0.0)    # held: 0.0 (225)
        k = j + 1
        while not f.done:
            want = f.step()
            pose = frames[k][1]
            self.assertLessEqual(math.hypot(pose[0] - want[0], pose[1] - want[1]), TOL)
            k += 1
        x, y, _, yaw = f.pose()
        ref = LaneFollowing(self.world, (x, y, yaw), speed=f.status.speed, time=f.status.time)
        ref.a = f.status.accel
        self.assertIsNotNone(ref.lp, "the trajectory ends on a lanelet")
        self.assert_follows(frames[k:], ref)
        self.assertEqual(frames[-1][1][3], 0.0)


class PedestrianLaneFollowingOnTorch(PedestrianLaneFollowing):
    ENGINE = "torch"


class PedestrianLaneFollowingSyncFree(PedestrianLaneFollowing):
    ENGINE = "torch_sync_free"


if __name__ == "__main__":
    unittest.main()
