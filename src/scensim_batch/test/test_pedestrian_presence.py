"""A default pedestrian outside its FollowTrajectoryAction: what the batch checks, and when
(scensim issue 307; roadmap 092).

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43):
- an entity exists only once added: an AddEntityAction during the run spawns it in the
  storyboard's evaluation, and only then does its behaviour tree run, in the update after
  (openscenario_interpreter syntax/add_entity_action.cpp; traffic_simulator
  entity_manager.cpp). Before that it has no behaviour at all;
- a default pedestrian runs FollowLane whenever no other request holds it, after a trajectory
  too (behavior_tree_plugin pedestrian/follow_lane_action.cpp 186-219: request NONE admitted):
  off every lanelet it stops (stopEntity), on one it walks the lane. The batch does not port the
  walk yet and ends the slot by name instead (trajectories.PEDESTRIAN_NOT_PORTED). This is
  interim, until issue 308 ports it: then a1 and b1 assert the walk, not the error.

So in the batch:
- (a) a pedestrian not yet added is not checked: its compiled pose is its add position, and
  that position on a lanelet must not end the slot before the add;
- (b) a pedestrian whose trajectory is done and that stands on a lanelet ends its slot by name,
  from the update after the evaluation that completes the action (issue 234's order), as a
  vehicle with a target speed does (ROUTE_NOT_PORTED); off every lanelet it holds.
Both engines.
"""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

try:
    import torch  # noqa: F401
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import town01_world  # noqa: E402
from test_pedestrian_speed_action import CATALOGS, DT, EGO, START_FRAMES, cmds  # noqa: E402

ON = (-7.33, -144.96, 1.5708)     # town01_tour's p_west_ego add position: on lanelet 25678
OFF = (-9.5, -150.0, 1.5708)      # beside it, off every lanelet
BEFORE_ON = (-7.33, -147.0)       # off every lanelet; the last leg to ON heads north, along it
FAR_OFF = (-9.5, -147.0)          # an end off every lanelet
ADD_AT = 1.0                      # s
WALK_AT = 0.5                     # s


def wp(x, y, h):
    return f'<WorldPosition x="{x}" y="{y}" z="0.3" h="{h}" p="0" r="0" />'


def fta(vertices):
    vs = "".join(f'<Vertex time="{t}"><Position>{wp(x, y, 1.5708)}</Position></Vertex>'
                 for x, y, t in vertices)
    return ('<PrivateAction><RoutingAction><FollowTrajectoryAction initialDistanceOffset="0">'
            '<TimeReference><Timing domainAbsoluteRelative="relative" offset="0" scale="1" />'
            '</TimeReference><TrajectoryFollowingMode followingMode="position" /><TrajectoryRef>'
            '<Trajectory name="t" closed="false"><ParameterDeclarations /><Shape><Polyline>'
            f'{vs}</Polyline></Shape></Trajectory></TrajectoryRef></FollowTrajectoryAction>'
            '</RoutingAction></PrivateAction>')


def add(pose):
    return ('<GlobalAction><EntityAction entityRef="walker"><AddEntityAction><Position>'
            f'{wp(*pose)}</Position></AddEntityAction></EntityAction></GlobalAction>')


def event(name, at, action):
    return (f'<Event name="{name}" priority="parallel"><Action name="{name}_0">{action}</Action>'
            '<StartTrigger><ConditionGroup><Condition name="c" delay="0" conditionEdge="none">'
            f'<ByValueCondition><SimulationTimeCondition value="{at}" rule="greaterThan" />'
            '</ByValueCondition></Condition></ConditionGroup></StartTrigger></Event>')


def scenario(init_pose, events):
    """The walker teleported to `init_pose` in Init (None: not in Init, added by an event), the
    ego held at EGO, `events` on the walker."""
    init = ('' if init_pose is None else
            '<Private entityRef="walker"><PrivateAction><TeleportAction><Position>'
            f'{wp(*init_pose)}</Position></TeleportAction></PrivateAction></Private>')
    xml = f'''<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader author="243" date="2026-12-13T00:00:00+00:00" description="issue 307" revMajor="1" revMinor="2" />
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
      {init}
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
    p = Path(tempfile.mkdtemp()) / "issue307.xosc"
    p.write_text(xml)
    return p


@unittest.skipIf(torch is None, "needs torch and sim_vehicle_ecu")
class PedestrianOutsideItsAction(unittest.TestCase):
    ENGINE = None

    @classmethod
    def setUpClass(cls):
        cls.world, why = town01_world()
        if cls.world is None:
            raise unittest.SkipTest(why)

    def on_lanelet(self, x, y, h):
        w = self.world
        return w.lanelet_pose(x, y, h, lanes=w.nearby(x, y, include_crosswalk=True)) is not None

    def run_until(self, path, seconds, watch=()):
        """Step the batch; (time of the first error or None, the error, {event: first time it
        was seen running or complete})."""
        from scensim_batch import compile as C, core, playback
        from scensim_batch.storyboard import COMPLETE, RUNNING
        c = C.compile_scenario(path, [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=START_FRAMES, step_time=DT, trajectories=self.ENGINE)
        run.reset()
        nodes = {n: run.storyboard.by_name("event", n) for n in watch}
        seen = {}
        for _ in range(int(round(seconds / DT))):
            run.step(cmds(1), DT)
            t = round(float(run.ctx.t[0]), 6)
            for n, node in nodes.items():
                if n not in seen and int(run.storyboard.state[id(node)][0]) in (RUNNING, COMPLETE):
                    seen[n] = t
            if run.storyboard.errors:
                return t, run.storyboard.errors[0], seen
        return None, None, seen

    def test_p0_the_positions(self):
        """The test's own poses: ON on a lanelet, the others off every lanelet."""
        self.assertTrue(self.on_lanelet(*ON))
        self.assertFalse(self.on_lanelet(*OFF))
        self.assertFalse(self.on_lanelet(*BEFORE_ON, 1.5708))
        self.assertFalse(self.on_lanelet(*FAR_OFF, 1.5708))

    def test_a1_not_checked_before_its_add(self):
        """Added on a lanelet at ADD_AT: no error before the add; the first update after it
        finds it on a lanelet (lane following, not ported)."""
        from scensim_batch.trajectories import PEDESTRIAN_NOT_PORTED
        t, why, seen = self.run_until(scenario(None, [event("add", ADD_AT, add(ON))]), 3.0,
                                      watch=("add",))
        self.assertIn("add", seen)
        self.assertIsNotNone(t, "the walker, once added on a lanelet, is lane following")
        self.assertIn(PEDESTRIAN_NOT_PORTED, why)
        self.assertGreaterEqual(t, seen["add"])

    def test_a2_added_off_every_lanelet_holds(self):
        """Added off every lanelet: it holds, no error."""
        t, why, _ = self.run_until(scenario(None, [event("add", ADD_AT, add(OFF))]), 3.0)
        self.assertIsNone(t, why)

    def test_b1_finished_on_a_lanelet_ends_the_slot(self):
        """A trajectory that ends on a lanelet: the slot ends by name after the action's
        completion, not before."""
        from scensim_batch.trajectories import PEDESTRIAN_NOT_PORTED
        walk = fta([(*BEFORE_ON, 2.0), (ON[0], ON[1], 4.0)])
        t, why, seen = self.run_until(scenario(OFF, [event("walk", WALK_AT, walk)]), 8.0,
                                      watch=("walk",))
        self.assertIsNotNone(t, "a finished walker on a lanelet is lane following")
        self.assertIn("walker", why)
        self.assertIn(PEDESTRIAN_NOT_PORTED, why)
        self.assertGreater(t, WALK_AT + 4.0 - DT)

    def test_b2_finished_off_every_lanelet_holds(self):
        """A trajectory that ends off every lanelet: it holds, no error."""
        walk = fta([(*BEFORE_ON, 2.0), (*FAR_OFF, 4.0)])
        t, why, _ = self.run_until(scenario(OFF, [event("walk", WALK_AT, walk)]), 8.0)
        self.assertIsNone(t, why)


class PedestrianOutsideItsActionOnTorch(PedestrianOutsideItsAction):
    ENGINE = "torch"


class PedestrianOutsideItsActionSyncFree(PedestrianOutsideItsAction):
    ENGINE = "torch_sync_free"


if __name__ == "__main__":
    unittest.main()
