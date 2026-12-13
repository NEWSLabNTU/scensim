"""A default vehicle's linear SpeedAction in the same event as its FollowTrajectoryAction, and
before it (town01_i7_cut_in's i7_pull_out: i7_cut_go, linear at 3 m/s^2 to 6 m/s, then the
trajectory), in the batch against SSv2's flow.

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43):
- SpeedAction::start (openscenario_interpreter syntax/speed_action.cpp 118-148) hands an
  AbsoluteTargetSpeed to the entity with `continuous = true`.
- EntityBase::requestSpeedChangeWithConstantAcceleration (traffic_simulator
  entity/entity_base.cpp 219-268): LINEAR sets the status acceleration to the rate
  (setLinearAcceleration), then AUTO: accelerating (speed <= target) sets the acceleration limit
  to |rate| (VehicleEntity::setAccelerationLimit, vehicle_entity.cpp 304-312), else the
  deceleration limit, and appends a LINEAR_ACCELERATION job that resets every constraint to the
  entity's defaults (resetDynamicConstraints, entity_base.cpp 156-159: a vehicle's are the
  message's, vehicle_entity.cpp 64-69) after the update in which the speed passes the target;
  requestSpeedChange(target, continuous) (473-511) sets target_speed_ and keeps it.
- Every set goes through VehicleBehaviorTree::setBehaviorParameter (behavior_tree_plugin
  vehicle/behavior_tree.cpp 107-138), which clamps each constraint to [0, Performance].
- The vehicle's FollowPolylineTrajectoryAction (vehicle/follow_trajectory_sequence/
  follow_polyline_trajectory_action.cpp 76-98) reads the behaviour parameter, the target speed
  and the entity's status (its acceleration included) every tick (VehicleEntity::onUpdate,
  vehicle_entity.cpp 143-149).

So the trajectory starts with the status acceleration the SpeedAction set and the acceleration
limit at the rate, and its limits go back to the defaults once the speed passes the target.

The reference is the scalar FollowTrajectory (follow_trajectory.FollowTrajectory, issue 225's
transcription of makeUpdatedStatus), stepped here with SSv2's jobs as above. The vehicle starts
off every lanelet, at rest, so it is held (issue 51) and its trajectory starts from status time
0.0. The batch runs the scenario with the ego held away, on the three engines.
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
START = (240.0, -150.0, 1.5708)          # off every lanelet: held (issue 51)
TOL = 1e-9                               # m and m/s: the batch against the reference
MSG_DEFAULTS = {"max_acceleration": 10.0, "max_acceleration_rate": 3.0,
                "max_deceleration": 10.0, "max_deceleration_rate": 3.0, "max_speed": 50.0}
PATH = [(240.0, -140.0, 4.0), (240.0, -125.0, 7.0), (240.0, -105.0, 10.0)]     # (x, y, t)


def speed_xml(shape, dim, value, target):
    return ('<PrivateAction><LongitudinalAction><SpeedAction>'
            f'<SpeedActionDynamics dynamicsShape="{shape}" value="{value}" '
            f'dynamicsDimension="{dim}" /><SpeedActionTarget><AbsoluteTargetSpeed '
            f'value="{target}" /></SpeedActionTarget></SpeedAction></LongitudinalAction>'
            '</PrivateAction>')


def fta_xml(vertices, timed):
    vs = "".join(
        (f'<Vertex time="{t}">' if timed else '<Vertex>') +
        f'<Position><WorldPosition x="{x}" y="{y}" z="0" h="1.5708" p="0" r="0" /></Position>'
        '</Vertex>' for x, y, t in vertices)
    tref = ('<TimeReference><Timing domainAbsoluteRelative="relative" offset="0" scale="1" />'
            '</TimeReference>')
    return ('<PrivateAction><RoutingAction><FollowTrajectoryAction initialDistanceOffset="0">'
            f'{tref}<TrajectoryFollowingMode followingMode="position" /><TrajectoryRef>'
            '<Trajectory name="path" closed="false"><ParameterDeclarations /><Shape><Polyline>'
            f'{vs}</Polyline></Shape></Trajectory></TrajectoryRef></FollowTrajectoryAction>'
            '</RoutingAction></PrivateAction>')


def event(name, at, actions):
    acts = "".join(f'<Action name="{name}_{j}">{a}</Action>' for j, a in enumerate(actions))
    return (f'<Event name="{name}" priority="parallel">{acts}<StartTrigger><ConditionGroup>'
            f'<Condition name="{name}_t" delay="0" conditionEdge="none"><ByValueCondition>'
            f'<SimulationTimeCondition value="{at}" rule="greaterThan" /></ByValueCondition>'
            '</Condition></ConditionGroup></StartTrigger></Event>')


def scenario(events):
    """A default car at START, at rest, and `events` on it; the ego held at EGO."""
    xml = f'''<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader author="241" date="2026-12-13T00:00:00+00:00" description="i7 lead" revMajor="1" revMinor="2" />
  <ParameterDeclarations />
  <CatalogLocations><VehicleCatalog><Directory path="$(env SCENSIM_VEHICLES)" /></VehicleCatalog></CatalogLocations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01" /></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego">
      <CatalogReference catalogName="vehicles" entryName="tesla_model3" />
      <ObjectController><Controller name="Autoware"><Properties /></Controller></ObjectController>
    </ScenarioObject>
    <ScenarioObject name="car">
      <CatalogReference catalogName="vehicles" entryName="tesla_model3" />
    </ScenarioObject>
  </Entities>
  <Storyboard>
    <Init><Actions>
      <Private entityRef="ego"><PrivateAction><TeleportAction><Position>
        <WorldPosition x="{EGO['x']}" y="{EGO['y']}" z="0" h="{EGO['yaw']}" p="0" r="0" /></Position></TeleportAction></PrivateAction></Private>
      <Private entityRef="car"><PrivateAction><TeleportAction><Position>
        <WorldPosition x="{START[0]}" y="{START[1]}" z="0" h="{START[2]}" p="0" r="0" /></Position></TeleportAction></PrivateAction></Private>
    </Actions></Init>
    <Story name="s"><Act name="a">
      <ManeuverGroup maximumExecutionCount="1" name="g">
        <Actors selectTriggeringEntities="false"><EntityRef entityRef="car" /></Actors>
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
    p = Path(tempfile.mkdtemp()) / "vehicle_speed_fta.xosc"
    p.write_text(xml)
    return p


def cmds(n):
    import numpy as np
    return {"acceleration": np.zeros(n), "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.zeros(n, dtype=np.int64), "valid": np.ones(n, bool)}


def clamp(constraints, performance):
    """VehicleBehaviorTree::setBehaviorParameter's clamp to [0, Performance]."""
    out = dict(constraints)
    for k in out:
        out[k] = min(max(out[k], 0.0), (performance or {}).get(k, math.inf))
    return out


class Reference:
    """SSv2's default vehicle under a FollowTrajectoryAction and SpeedActions, one slot."""

    def __init__(self, performance):
        self.perf = performance
        self.defaults = clamp(MSG_DEFAULTS, performance)
        self.constraints = dict(self.defaults)
        self.target = None              # target_speed_ (nullopt)
        self.accel = 0.0                # the status acceleration
        self.job = None                 # LINEAR_ACCELERATION: ("up" | "down", target)
        self.v = 0.0
        self.f = None

    def speed(self):
        return self.f.status.speed if self.f is not None else self.v

    def speed_action(self, shape, dim, value, target):
        v = self.speed()
        step = shape == "step" or (dim == "time" and abs(value) <= 2.220446049250313e-16)
        if step:
            self.target = target
            self.v = target
            if self.f is not None:
                self.f.status.speed = target
            return
        rate = value if dim == "rate" else (target - v) / value
        self.accel = rate                                # setLinearAcceleration
        if self.f is not None:
            self.f.status.accel = rate
        had_job = self.job is not None
        c = dict(self.constraints)
        if v <= target:
            c["max_acceleration"] = abs(rate)            # setAccelerationLimit
            self.job = ("up", target)
        elif v >= target:
            c["max_deceleration"] = abs(rate)            # setDecelerationLimit
            self.job = ("down", target)
        self.constraints = clamp(c, self.perf)
        if had_job:
            self.constraints = dict(self.defaults)
        self.target = target

    def follow(self, fta, pose, vertices, timing, t, distance):
        self.f = fta.FollowTrajectory(
            kind="vehicle", pose=pose, speed=self.speed(), vertices=vertices, timing=timing,
            constraints=dict(self.constraints), target_speed=self.target, start_time=t,
            step_time=DT, distance=distance, status_time=0.0)
        self.f.status.accel = self.accel

    def update(self):
        f = self.f
        f.constraints = dict(self.constraints)
        f.target_speed = self.target
        pose = f.step()
        if self.job is not None:
            kind, target = self.job
            v = f.status.speed
            if (kind == "up" and v >= target) or (kind == "down" and v <= target):
                self.job = None
                self.constraints = dict(self.defaults)   # resetDynamicConstraints
        return pose


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class VehicleSpeedActionThenTrajectory(unittest.TestCase):
    engine = "scalar"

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
        i = c.index("car")
        self.performance = c.entities[i].performance
        frames = []
        for _ in range(steps):
            obs = run.step(cmds(1), DT)
            if run.storyboard.errors:
                # once the trajectory ends, SSv2's lane following on its route takes over: not
                # ported (ROUTE_NOT_PORTED), so the slot ends there; the frames before it count
                from scensim_batch.trajectories import ROUTE_NOT_PORTED
                self.assertIn(ROUTE_NOT_PORTED, run.storyboard.errors[0])
                break
            frames.append((float(run.ctx.t[0]),
                           tuple(float(obs[q][0, i]) for q in ("x", "y", "yaw", "v")),
                           {n.name: int(run.storyboard.state[id(n)][0])
                            for n in run.storyboard.nodes if n.kind in ("action", "event")}))
        return run, frames

    def reference(self, run, frames, plan):
        """As test_pedestrian_speed_action's: each event's actions applied, in document order,
        in the evaluation the batch started it in, before the next update."""
        from scensim_batch import follow_trajectory as fta
        from scensim_batch.storyboard import RUNNING, COMPLETE
        lanes = getattr(run.trajectories, "_lanelets", False)
        distance = fta.lanelet_distance(run.world, "vehicle") if lanes else None
        ref = Reference(self.performance)
        out, started = [], set()
        for j, (t, pose, states) in enumerate(frames):
            if ref.f is not None and j > 0:
                p = ref.update()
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
        for (t, pose, states), (_, want) in zip(frames, ref):
            if want is None or (until is not None and t > until):
                continue
            d = math.hypot(pose[0] - want[0], pose[1] - want[1])
            self.assertLessEqual(d, TOL, f"t={t:.2f}: {d:.3e} m from SSv2's flow")
            self.assertLessEqual(abs(pose[3] - want[3]), TOL,
                                 f"t={t:.2f}: speed {pose[3]} against {want[3]}")
            n += 1
        self.assertGreater(n, 20)

    def check(self, actions, plan_actions, timed, seconds=12.0):
        plan = [("go", plan_actions + [("follow", PATH, timed)])]
        x = scenario([event("go", 1.0, actions + [fta_xml(PATH, timed)])])
        run, frames = self.run_batch(x, int(round(seconds / DT)))
        self.assert_matches(frames, self.reference(run, frames, plan), until=seconds - 1.0)

    def test_v0_a_step_then_a_trajectory_matches_the_reference(self):
        """The harness on what the batch carries today: a step to 6 m/s, then the trajectory,
        untimed."""
        self.check([speed_xml("step", "time", 0, 6.0)], [("speed", "step", "time", 0, 6.0)],
                   timed=False)

    def test_v1_i7s_linear_change_then_an_untimed_trajectory(self):
        """i7_pull_out's form: linear at 3 m/s^2 to 6 m/s, then the trajectory, untimed: the
        trajectory starts at status acceleration 3 under an acceleration limit of 3, which go
        back to the defaults once it passes 6 m/s."""
        self.check([speed_xml("linear", "rate", 3.0, 6.0)],
                   [("speed", "linear", "rate", 3.0, 6.0)], timed=False)

    def test_v2_i7s_linear_change_then_a_timed_trajectory(self):
        """The same before a timed trajectory."""
        self.check([speed_xml("linear", "rate", 3.0, 6.0)],
                   [("speed", "linear", "rate", 3.0, 6.0)], timed=True)


class VehicleSpeedActionThenTrajectoryOnTorch(VehicleSpeedActionThenTrajectory):
    engine = "torch"


class VehicleSpeedActionThenTrajectorySyncFree(VehicleSpeedActionThenTrajectory):
    engine = "torch_sync_free"


if __name__ == "__main__":
    unittest.main()
