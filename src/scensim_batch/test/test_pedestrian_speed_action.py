"""A pedestrian's non-step SpeedAction in the batch (scensim issue 299; roadmap 092).

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43):
- SpeedAction::start (openscenario_interpreter syntax/speed_action.cpp 118-148) hands an
  AbsoluteTargetSpeed to the entity with `continuous = true`; `accomplished` (48-109) ends the
  action when the speed equals the target.
- EntityBase::requestSpeedChangeWithConstantAcceleration (traffic_simulator
  entity/entity_base.cpp 219-268): LINEAR sets the status acceleration to the rate
  (setLinearAcceleration), then AUTO: accelerating (speed <= target) sets the acceleration
  limit to the rate, else (speed >= target) the deceleration limit, and appends a
  LINEAR_ACCELERATION job that resets every constraint (resetDynamicConstraints) after the update
  in which the speed passes the target; requestSpeedChange(target, continuous) (473-511) sets
  target_speed_ and keeps it.
- A pedestrian's defaults after a reset: 1.0 / 1.0 / 1.0 / 1.0 (pedestrian_entity.cpp 114-123),
  max_speed 50 (the message); before any, the message's 10 / 3 / 10 / 3 / 50.
- Its FollowTrajectory reads the target speed and the constraints every tick
  (follow_polyline_trajectory_action.cpp 57-100; pedestrian_entity.cpp 296-300).

The reference is the scalar FollowTrajectory (follow_trajectory.FollowTrajectory, the
transcription of SSv2's makeUpdatedStatus that issue 225 holds against seats), stepped here with
SSv2's jobs transcribed from the lines above. The batch runs the scenario with the ego held away,
on both engines.
"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch  # noqa: F401
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import town01_world  # noqa: E402

DT = 0.05
START_FRAMES = 19
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}
EGO = {"x": 320.0, "y": -129.8, "yaw": 3.14159, "vx_map": 0.0, "vy_map": 0.0}   # held still
START = (240.0, -138.5, 1.5708)          # town01_pedestrian's walker, off every lanelet
TOL = 1e-9                               # m: the batch against the scalar reference
MSG_DEFAULTS = {"max_acceleration": 10.0, "max_acceleration_rate": 3.0,
                "max_deceleration": 10.0, "max_deceleration_rate": 3.0, "max_speed": 50.0}
PED_DEFAULTS = {"max_acceleration": 1.0, "max_acceleration_rate": 1.0,
                "max_deceleration": 1.0, "max_deceleration_rate": 1.0, "max_speed": 50.0}
ACROSS = [(240.0, -134.0, 3.0), (240.0, -130.5, 6.0), (240.0, -126.0, 10.0)]   # (x, y, t)


def speed_xml(shape, dim, value, target, relative=None):
    tgt = (f'<RelativeTargetSpeed entityRef="{relative}" value="{target}" '
           'speedTargetValueType="delta" continuous="false" />' if relative
           else f'<AbsoluteTargetSpeed value="{target}" />')
    return ('<PrivateAction><LongitudinalAction><SpeedAction>'
            f'<SpeedActionDynamics dynamicsShape="{shape}" value="{value}" '
            f'dynamicsDimension="{dim}" /><SpeedActionTarget>{tgt}</SpeedActionTarget>'
            '</SpeedAction></LongitudinalAction></PrivateAction>')


def fta_xml(vertices, timed):
    vs = "".join(
        (f'<Vertex time="{t}">' if timed else '<Vertex>') +
        f'<Position><WorldPosition x="{x}" y="{y}" z="0.3" h="1.5708" p="0" r="0" /></Position>'
        '</Vertex>' for x, y, t in vertices)
    # untimed: vertices without a time (SSv2 reads them as NaN), under the same Timing
    tref = ('<TimeReference><Timing domainAbsoluteRelative="relative" offset="0" scale="1" />'
            '</TimeReference>')
    return ('<PrivateAction><RoutingAction><FollowTrajectoryAction initialDistanceOffset="0">'
            f'{tref}<TrajectoryFollowingMode followingMode="position" /><TrajectoryRef>'
            '<Trajectory name="across" closed="false"><ParameterDeclarations /><Shape><Polyline>'
            f'{vs}</Polyline></Shape></Trajectory></TrajectoryRef></FollowTrajectoryAction>'
            '</RoutingAction></PrivateAction>')


def event(name, at, actions):
    acts = "".join(f'<Action name="{name}_{j}">{a}</Action>' for j, a in enumerate(actions))
    return (f'<Event name="{name}" priority="parallel">{acts}<StartTrigger><ConditionGroup>'
            f'<Condition name="{name}_t" delay="0" conditionEdge="none"><ByValueCondition>'
            f'<SimulationTimeCondition value="{at}" rule="greaterThan" /></ByValueCondition>'
            '</Condition></ConditionGroup></StartTrigger></Event>')


def scenario(events):
    """The walker at START, at rest, and `events` on it; the ego held at EGO."""
    xml = f'''<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader author="243" date="2026-12-13T00:00:00+00:00" description="issue 299" revMajor="1" revMinor="2" />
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
        <WorldPosition x="{EGO['x']}" y="{EGO['y']}" z="0" h="{EGO['yaw']}" p="0" r="0" /></Position></TeleportAction></PrivateAction></Private>
      <Private entityRef="walker"><PrivateAction><TeleportAction><Position>
        <WorldPosition x="{START[0]}" y="{START[1]}" z="0.3" h="{START[2]}" p="0" r="0" /></Position></TeleportAction></PrivateAction></Private>
    </Actions></Init>
    <Story name="s"><Act name="a">
      <ManeuverGroup maximumExecutionCount="1" name="g">
        <Actors selectTriggeringEntities="false"><EntityRef entityRef="walker" /></Actors>
        <Maneuver name="m">{"".join(events)}</Maneuver>
      </ManeuverGroup>
      <StartTrigger><ConditionGroup><Condition name="act" delay="0" conditionEdge="none">
        <ByValueCondition><SimulationTimeCondition value="0" rule="greaterThan" /></ByValueCondition>
      </Condition></ConditionGroup></StartTrigger>
    </Act></Story>
    <StopTrigger />
  </Storyboard>
</OpenSCENARIO>
'''
    p = Path(tempfile.mkdtemp()) / "issue299.xosc"
    p.write_text(xml)
    return p


def cmds(n):
    import numpy as np
    return {"acceleration": np.zeros(n), "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.zeros(n, dtype=np.int64), "valid": np.ones(n, bool)}


class Reference:
    """SSv2's pedestrian under a FollowTrajectoryAction and SpeedActions, one slot: the scalar
    FollowTrajectory, its constraints and target speed set by the jobs as SSv2's are."""

    def __init__(self):
        self.constraints = dict(MSG_DEFAULTS)
        self.target = None              # target_speed_ (nullopt)
        self.accel = 0.0                # the status acceleration
        self.job = None                 # LINEAR_ACCELERATION: ("up" | "down", target)
        self.v = 0.0                    # the speed outside a trajectory (at rest at the start)
        self.f = None

    def speed(self):
        return self.f.status.speed if self.f is not None else self.v

    def speed_action(self, shape, dim, value, target):
        """SpeedAction::start on an AbsoluteTargetSpeed (continuous = true), the entity at
        speed `v`: entity_base.cpp 219-268 and 473-511 (and 270-342: a TIME change of at most
        epsilon is a step, a LINEAR one the constant acceleration (target - v) / time)."""
        v = self.speed()
        step = shape == "step" or (dim == "time" and abs(value) <= 2.220446049250313e-16)
        if step:
            self.target = target                         # requestSpeedChange(target, true)
            self._set_speed(target)                      # setLinearVelocity
            return
        rate = value if dim == "rate" else (target - v) / value
        self._set_accel(rate)                            # setLinearAcceleration
        had_job = self.job is not None
        if v <= target:                                  # isAccelerating
            self.constraints["max_acceleration"] = abs(rate)
            self.job = ("up", target)
        elif v >= target:                                # isDecelerating
            self.constraints["max_deceleration"] = abs(rate)
            self.job = ("down", target)
        if had_job:                     # JobList::append: the active job's cleanup, after the set
            self.constraints = dict(PED_DEFAULTS)
        self.target = target

    def _set_accel(self, a):
        self.accel = a
        if self.f is not None:
            self.f.status.accel = a

    def _set_speed(self, v):
        self.v = v
        if self.f is not None:
            self.f.status.speed = v

    def follow(self, fta, pose, vertices, timing, t, distance):
        v = self.speed()
        self.f = fta.FollowTrajectory(
            kind="pedestrian", pose=pose, speed=v, vertices=vertices, timing=timing,
            constraints=self.constraints, target_speed=self.target, start_time=t,
            step_time=DT, distance=distance, status_time=0.0)
        self.f.status.accel = self.accel

    def update(self):
        """One entity update (the FollowTrajectory reads the constraints and target this tick),
        then POST_UPDATE: the LINEAR_ACCELERATION job."""
        f = self.f
        f.constraints = dict(self.constraints)
        f.target_speed = self.target
        pose = f.step()
        if self.job is not None:
            kind, target = self.job
            v = f.status.speed
            if (kind == "up" and v >= target) or (kind == "down" and v <= target):
                self.job = None
                self.constraints = dict(PED_DEFAULTS)    # resetDynamicConstraints
        return pose


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class PedestrianSpeedAction(unittest.TestCase):
    engine = None

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def run_batch(self, xosc, steps):
        from scensim_batch import compile as C, core, playback
        c = C.compile_scenario(xosc, [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=START_FRAMES, step_time=DT, trajectories=self.engine)
        run.reset()
        i = c.index("walker")
        frames = []
        self.first_error = None
        for j in range(steps):
            obs = run.step(cmds(1), DT)
            if self.first_error is None and run.storyboard.errors:
                self.first_error = j
            frames.append((float(run.ctx.t[0]),
                           tuple(float(obs[q][0, i]) for q in ("x", "y", "yaw", "v")),
                           {n.name: int(run.storyboard.state[id(n)][0])
                            for n in run.storyboard.nodes if n.kind in ("action", "event")}))
        return run, frames

    def reference(self, run, frames, plan):
        """The reference over the batch's own frames: `plan` = [(event, [("speed", shape, dim,
        value, target) | ("follow", vertices, timed)])], each event's actions applied in the
        evaluation the batch started the event in (its first running or complete frame), in
        document order, before the next update. Returns [(t, (x, y, yaw, v) | None)]."""
        from scensim_batch import follow_trajectory as fta
        from scensim_batch.storyboard import RUNNING, COMPLETE
        lanes = getattr(run.trajectories, "_lanelets", False)
        distance = fta.lanelet_distance(run.world, "pedestrian") if lanes else None
        ref = Reference()
        out = []
        started = set()
        for j, (t, pose, states) in enumerate(frames):
            if ref.f is not None and j > 0:
                try:
                    p = ref.update()
                except fta.TrajectoryError as e:
                    e.frame = j             # the update the reference threw in
                    raise
                out.append((t, tuple(p[:2]) + (p[3], ref.f.status.speed)))
            else:
                out.append((t, None))
            for name, actions in plan:
                if name in started or states.get(name) not in (RUNNING, COMPLETE):
                    continue
                started.add(name)
                for a in actions:
                    if a[0] == "speed":
                        ref.speed_action(*a[1:])
                    else:
                        verts = [[x, y, 0.0, tt if a[2] else None] for x, y, tt in a[1]]
                        ref.follow(fta, [pose[0], pose[1], 0.0, pose[2]], verts, "relative",
                                   t, distance)
        return out

    def assert_matches(self, frames, ref, until=None):
        n = 0
        for (t, pose, _), (_, want) in zip(frames, ref):
            if want is None or (until is not None and t > until):
                continue
            d = math.hypot(pose[0] - want[0], pose[1] - want[1])
            self.assertLessEqual(d, TOL, f"t={t:.2f}: {d:.3e} m from SSv2's flow")
            self.assertLessEqual(abs(pose[3] - want[3]), TOL, f"t={t:.2f}: speed {pose[3]} "
                                 f"against {want[3]}")
            n += 1
        self.assertGreater(n, 20)

    def test_t0_a_step_then_a_trajectory_matches_the_reference(self):
        """The harness itself, on what the batch runs today: a step to 1.5 m/s, then the
        trajectory, timed."""
        plan = [("walk", [("speed", "step", "time", 0, 1.5), ("follow", ACROSS, True)])]
        x = scenario([event("walk", 1.0, [speed_xml("step", "time", 0, 1.5),
                                          fta_xml(ACROSS, True)])])
        run, frames = self.run_batch(x, int(round(12.0 / DT)))
        self.assert_matches(frames, self.reference(run, frames, plan), until=11.0)

    def test_t1_a_linear_rate_then_a_timed_trajectory_as_i2(self):
        """i2's form: linear at 1.5 m/s^2 to 1.5 m/s, then the timed trajectory, in one event:
        the trajectory starts with the status acceleration 1.5 and the acceleration limit 1.5,
        and the limits reset to the pedestrian's defaults once the speed passes 1.5."""
        plan = [("walk", [("speed", "linear", "rate", 1.5, 1.5), ("follow", ACROSS, True)])]
        x = scenario([event("walk", 1.0, [speed_xml("linear", "rate", 1.5, 1.5),
                                          fta_xml(ACROSS, True)])])
        run, frames = self.run_batch(x, int(round(12.0 / DT)))
        self.assertEqual(run.storyboard.errors, {})
        self.assert_matches(frames, self.reference(run, frames, plan), until=11.0)

    def test_t2_a_linear_rate_then_an_untimed_trajectory(self):
        """Untimed: the target speed 1.5 drives it, and the final waypoint's braking runs on the
        pedestrian's defaults (1.0) after the reset."""
        plan = [("walk", [("speed", "linear", "rate", 1.5, 1.5), ("follow", ACROSS, False)])]
        x = scenario([event("walk", 1.0, [speed_xml("linear", "rate", 1.5, 1.5),
                                          fta_xml(ACROSS, False)])])
        run, frames = self.run_batch(x, int(round(14.0 / DT)))
        self.assertEqual(run.storyboard.errors, {})
        self.assert_matches(frames, self.reference(run, frames, plan), until=13.0)

    def test_t3_the_action_completes_when_the_speed_equals_its_target(self):
        """SpeedAction::accomplished: the first evaluation after an update whose speed equals
        the target (std::numeric_limits<double>::epsilon()), in the reference's speeds."""
        from scensim_batch.storyboard import COMPLETE, EPS
        plan = [("walk", [("speed", "linear", "rate", 1.5, 1.5), ("follow", ACROSS, False)])]
        x = scenario([event("walk", 1.0, [speed_xml("linear", "rate", 1.5, 1.5),
                                          fta_xml(ACROSS, False)])])
        run, frames = self.run_batch(x, int(round(14.0 / DT)))
        ref = self.reference(run, frames, plan)
        want = next((t for t, r in ref if r is not None and abs(r[3] - 1.5) < EPS), None)
        got = next((t for t, _, s in frames if s["walk_0"] == COMPLETE), None)
        self.assertEqual(got, want)

    def test_t4_a_change_during_the_trajectory_is_read_the_next_tick(self):
        """At 0.5 m/s on an untimed trajectory, a linear change at 1.0 m/s^2 to 1.5 m/s: the
        status acceleration 1.0 at once, the acceleration limit 1.0 and the target 1.5 read by
        the trajectory from the next update on."""
        long = [(240.0, -126.0, None)]
        plan = [("walk", [("speed", "step", "time", 0, 0.5), ("follow", long, False)]),
                ("fast", [("speed", "linear", "rate", 1.0, 1.5)])]
        x = scenario([event("walk", 1.0, [speed_xml("step", "time", 0, 0.5),
                                          fta_xml(long, False)]),
                      event("fast", 3.0, [speed_xml("linear", "rate", 1.0, 1.5)])])
        run, frames = self.run_batch(x, int(round(16.0 / DT)))
        self.assertEqual(run.storyboard.errors, {})
        self.assert_matches(frames, self.reference(run, frames, plan), until=15.0)

    def test_t5_a_deceleration_during_the_trajectory_is_ssv2s_controller_error(self):
        """At 1.5 m/s, a linear change at 0.5 m/s^2 to 0.5 m/s: SSv2 sets the status
        acceleration to +0.5 and the deceleration limit to 0.5, and its controller then finds
        its acceleration limits contradictory. The slot ends with that error, in the update the
        reference throws it in."""
        from scensim_batch import follow_trajectory as fta
        long = [(240.0, -126.0, None)]
        plan = [("walk", [("speed", "step", "time", 0, 1.5), ("follow", long, False)]),
                ("slow", [("speed", "linear", "rate", 0.5, 0.5)])]
        x = scenario([event("walk", 1.0, [speed_xml("step", "time", 0, 1.5),
                                          fta_xml(long, False)]),
                      event("slow", 3.0, [speed_xml("linear", "rate", 0.5, 0.5)])])
        steps = int(round(12.0 / DT))
        run, frames = self.run_batch(x, steps)
        with self.assertRaises(fta.TrajectoryError) as cm:
            self.reference(run, frames, plan)
        self.assertEqual(list(run.storyboard.errors), [0])
        self.assertIn(str(cm.exception), run.storyboard.errors[0])
        self.assertEqual(self.first_error, cm.exception.frame)

    def test_t6_a_step_during_an_untimed_trajectory_sets_speed_and_target(self):
        """Issue 315 (section 19's gap): at 0.5 m/s on an untimed trajectory, a step to 1.5 m/s.
        SSv2 sets the speed (setLinearVelocity) and the target (requestSpeedChange, continuous)
        at once; the trajectory walks on from 1.5 m/s with target 1.5 from the next update."""
        long = [(240.0, -126.0, None)]
        plan = [("walk", [("speed", "step", "time", 0, 0.5), ("follow", long, False)]),
                ("fast", [("speed", "step", "time", 0, 1.5)])]
        x = scenario([event("walk", 1.0, [speed_xml("step", "time", 0, 0.5),
                                          fta_xml(long, False)]),
                      event("fast", 3.0, [speed_xml("step", "time", 0, 1.5)])])
        run, frames = self.run_batch(x, int(round(10.0 / DT)))
        self.assertEqual(run.storyboard.errors, {})
        self.assert_matches(frames, self.reference(run, frames, plan), until=9.0)

    def test_t7_a_step_during_a_timed_trajectory_is_ssv2s_controller_error(self):
        """Issue 315: on the timed trajectory at 1.5 m/s, a step to 0.2 m/s at 4 s. SSv2 sets
        the speed at once; from the next update its controller cannot meet the next vertex's
        time with zero acceleration on arrival and throws. The slot ends with that error, in the
        update the reference throws it in."""
        from scensim_batch import follow_trajectory as fta
        plan = [("walk", [("speed", "step", "time", 0, 1.5), ("follow", ACROSS, True)]),
                ("slow", [("speed", "step", "time", 0, 0.2)])]
        x = scenario([event("walk", 1.0, [speed_xml("step", "time", 0, 1.5),
                                          fta_xml(ACROSS, True)]),
                      event("slow", 4.0, [speed_xml("step", "time", 0, 0.2)])])
        run, frames = self.run_batch(x, int(round(12.0 / DT)))
        with self.assertRaises(fta.TrajectoryError) as cm:
            self.reference(run, frames, plan)
        self.assertEqual(list(run.storyboard.errors), [0])
        self.assertIn(str(cm.exception), run.storyboard.errors[0])
        self.assertEqual(self.first_error, cm.exception.frame)

class PedestrianSpeedActionOnTorch(PedestrianSpeedAction):
    engine = "torch"


class PedestrianSpeedActionOnTorchSyncFree(PedestrianSpeedAction):
    engine = "torch_sync_free"


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class WhatCompilesAndWhatIsRefused(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def compile(self, x):
        from scensim_batch import compile as C
        return C.compile_scenario(x, [{}], self.world, catalogs=CATALOGS)

    def test_a_linear_rate_on_a_pedestrian_compiles(self):
        self.compile(scenario([event("walk", 1.0, [speed_xml("linear", "rate", 1.5, 1.5)])]))

    def test_a_linear_time_on_a_pedestrian_compiles(self):
        self.compile(scenario([event("walk", 1.0, [speed_xml("linear", "time", 2.0, 1.5)])]))

    def test_a_relative_target_on_a_pedestrian_stays_refused_by_name(self):
        x = scenario([event("walk", 1.0, [speed_xml("linear", "rate", 1.5, 0.5,
                                                    relative="ego")])])
        with self.assertRaisesRegex(Exception, "RelativeTargetSpeed.*batch executor pending"):
            self.compile(x)

    def test_a_linear_change_over_a_distance_is_ssv2s_error(self):
        x = scenario([event("walk", 1.0, [speed_xml("linear", "distance", 5.0, 1.5)])])
        with self.assertRaisesRegex(Exception, "traffic_simulator has no speed change over a "
                                               "distance"):
            self.compile(x)

    def test_i2_ped_dart_compiles(self):
        self.compile(REPO / "src" / "scensim_examples" / "scenarios" / "demo" / "incidents" /
                     "town01_i2_ped_dart.xosc")


if __name__ == "__main__":
    unittest.main()
