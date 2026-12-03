"""AcquirePositionAction on a default vehicle (roadmap 092, K2.3's remainder; design 2026-12-01).

SSv2 (scenario_simulator_v2 bacd9865): the action completes on its start tick
(acquire_position_action.hpp 42-46) and requests FOLLOW_LANE with one waypoint, queued only when
the vehicle is on a lanelet then; a goal that matches no lanelet is the semantic error "Goal of
the vehicle entity should be on lane." (vehicle_entity.cpp 178-200). Each update the route
planner routes from the vehicle's lanelet to the goal's, lanelet2's shortest path without lane
changes (route_planner.cpp 106-136, lanelet_wrapper.hpp 80-106), and drives the route, then the
default followers (the straight one first) past its end (route.cpp 62-140). On the goal's
lanelet at or past its s the waypoint pops and the vehicle drives on: it does not stop.

The oracle is lanelet2 itself (scensim_agent's load_map: the map, its traffic rules and routing
graph, as SSv2 builds them), never the batch's own `following`. Each scenario places a default
vehicle where a demo incident's AddEntityAction does (read from the demo's xosc), with an Init
teleport, and runs BatchRun on Town01 with the ego held away.
"""
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch  # noqa: F401
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import TOWN01_DATASET, town01_world  # noqa: E402

DT = 0.05
DEMO = REPO / "src" / "scensim_examples" / "scenarios" / "demo"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}
EGO = {"x": 334.88, "y": -33.84, "yaw": -1.5714, "vx_map": 0.0, "vy_map": 0.0}   # i5's start
SPEED = 8.0
OFF_LANE = (150.0, -250.0, 0.0)     # inside Town01's blocks, on no lanelet (checked in setUp)


def cmds(n):
    import numpy as np
    return {"acceleration": np.zeros(n), "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.zeros(n, dtype=np.int64), "valid": np.ones(n, bool)}


def demo_use(xosc, event, actor):
    """(start pose, goal pose) of `actor` in `event` of a demo scenario: its AddEntityAction's
    WorldPosition and its AcquirePositionAction's, each (x, y, h)."""
    root = ET.parse(xosc).getroot()
    ev = next(e for e in root.iter("Event") if e.get("name") == event)
    start = goal = None
    for a in ev.findall("Action"):
        ea = a.find("GlobalAction/EntityAction")
        if ea is not None and ea.get("entityRef") == actor:
            wp = ea.find("AddEntityAction/Position/WorldPosition")
            start = tuple(float(wp.get(k)) for k in ("x", "y", "h"))
        wp = a.find("PrivateAction/RoutingAction/AcquirePositionAction/Position/WorldPosition")
        if wp is not None:
            goal = tuple(float(wp.get(k)) for k in ("x", "y", "h"))
    assert start is not None and goal is not None, (xosc, event, actor)
    return start, goal


def scenario(start, goal, at=0.5, teleport=None, goal_param=False):
    """A default vehicle `npc` teleported to `start` at rest; from SimulationTime > `at` its
    target speed SPEED (step) and, when `goal` is given, an AcquirePositionAction to it.
    `teleport`: (x, y, h) to teleport it to at SimulationTime > at + 0.5. `goal_param`: the
    goal's x and y are the parameters gx and gy (per slot)."""
    gx, gy = ("$gx", "$gy") if goal_param else (goal[0], goal[1]) if goal else (0, 0)
    params = ('<ParameterDeclarations><ParameterDeclaration name="gx" parameterType="double" '
              f'value="{goal[0]}" /><ParameterDeclaration name="gy" parameterType="double" '
              f'value="{goal[1]}" /></ParameterDeclarations>' if goal_param
              else "<ParameterDeclarations />")
    acquire = "" if goal is None else (
        '<Action name="npc_route"><PrivateAction><RoutingAction><AcquirePositionAction><Position>'
        f'<WorldPosition x="{gx}" y="{gy}" z="0" h="{goal[2]}" p="0" r="0" /></Position>'
        '</AcquirePositionAction></RoutingAction></PrivateAction></Action>')
    tp = "" if teleport is None else (
        '<Event name="move" priority="parallel"><Action name="npc_move"><PrivateAction>'
        '<TeleportAction><Position><WorldPosition '
        f'x="{teleport[0]}" y="{teleport[1]}" z="0" h="{teleport[2]}" p="0" r="0" />'
        '</Position></TeleportAction></PrivateAction></Action><StartTrigger><ConditionGroup>'
        '<Condition name="later" delay="0" conditionEdge="none"><ByValueCondition>'
        f'<SimulationTimeCondition value="{at + 0.5}" rule="greaterThan" />'
        '</ByValueCondition></Condition></ConditionGroup></StartTrigger></Event>')
    return f'''<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader author="243" date="2026-12-01T00:00:00+00:00" description="AcquirePosition on an NPC" revMajor="1" revMinor="2" />
  {params}
  <CatalogLocations><VehicleCatalog><Directory path="$(env SCENSIM_VEHICLES)" /></VehicleCatalog></CatalogLocations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01" /></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego">
      <CatalogReference catalogName="vehicles" entryName="tesla_model3" />
      <ObjectController><Controller name="Autoware"><Properties /></Controller></ObjectController>
    </ScenarioObject>
    <ScenarioObject name="npc">
      <Vehicle name="npc" vehicleCategory="car">
        <BoundingBox><Center x="1.5" y="0.0" z="0.9" /><Dimensions width="2.1" height="1.8" length="4.5" /></BoundingBox>
        <Performance maxSpeed="20" maxAcceleration="3.0" maxDeceleration="8.0" />
        <Axles>
          <FrontAxle maxSteering="0.5" wheelDiameter="0.6" trackWidth="1.8" positionX="3.1" positionZ="0.3" />
          <RearAxle maxSteering="0.0" wheelDiameter="0.6" trackWidth="1.8" positionX="0.0" positionZ="0.3" />
        </Axles>
        <Properties />
      </Vehicle>
      <ObjectController><Controller name=""><Properties /></Controller></ObjectController>
    </ScenarioObject>
  </Entities>
  <Storyboard>
    <Init><Actions>
      <Private entityRef="ego"><PrivateAction><TeleportAction><Position>
        <WorldPosition x="{EGO['x']}" y="{EGO['y']}" z="0" h="{EGO['yaw']}" p="0" r="0" /></Position></TeleportAction></PrivateAction></Private>
      <Private entityRef="npc"><PrivateAction><TeleportAction><Position>
        <WorldPosition x="{start[0]}" y="{start[1]}" z="0" h="{start[2]}" p="0" r="0" /></Position></TeleportAction></PrivateAction>
        <PrivateAction><LongitudinalAction><SpeedAction>
          <SpeedActionDynamics dynamicsShape="step" value="0" dynamicsDimension="time" />
          <SpeedActionTarget><AbsoluteTargetSpeed value="0.0" /></SpeedActionTarget>
        </SpeedAction></LongitudinalAction></PrivateAction></Private>
    </Actions></Init>
    <Story name="s"><Act name="a">
      <ManeuverGroup maximumExecutionCount="1" name="g">
        <Actors selectTriggeringEntities="false"><EntityRef entityRef="npc" /></Actors>
        <Maneuver name="m">
          <Event name="go" priority="parallel">
            <Action name="npc_speed"><PrivateAction><LongitudinalAction><SpeedAction>
              <SpeedActionDynamics dynamicsShape="step" value="0" dynamicsDimension="time" />
              <SpeedActionTarget><AbsoluteTargetSpeed value="{SPEED}" /></SpeedActionTarget>
            </SpeedAction></LongitudinalAction></PrivateAction></Action>
            {acquire}
            <StartTrigger><ConditionGroup><Condition name="start" delay="0" conditionEdge="none">
              <ByValueCondition><SimulationTimeCondition value="{at}" rule="greaterThan" /></ByValueCondition>
            </Condition></ConditionGroup></StartTrigger>
          </Event>
          {tp}
        </Maneuver>
      </ManeuverGroup>
      <StartTrigger><ConditionGroup><Condition name="act" delay="0" conditionEdge="none">
        <ByValueCondition><SimulationTimeCondition value="0" rule="greaterThan" /></ByValueCondition>
      </Condition></ConditionGroup></StartTrigger>
    </Act></Story>
    <StopTrigger />
  </Storyboard>
</OpenSCENARIO>
'''


def lanelet2_oracle():
    """lanelet2 on the fixture's Town01, or the reason: (map, routing graph) for routes, and
    (map, graph) on a fresh parse for the followers' order. A graph built after the points move
    to the map frame (load_map's) orders 20 of Town01's 36 branches differently from SSv2's
    (map_export.topology_graph); the route's cost does not depend on that order."""
    try:
        from scensim import assets, config
        from scensim_agent.adapters.simple_route import load_map
        from scensim_batch import map_export
    except ImportError as e:
        return None, f"scensim or scensim_agent is not importable ({e})"
    name, commit, town = TOWN01_DATASET
    cache = Path(config.host_settings()["cache"]).expanduser()
    d = assets.commit_dir(cache, f"{assets.DEFAULT_NAMESPACE}/{name}", commit) / town
    lmap, _rules, graph = load_map(d)
    tmap, tgraph = map_export.topology_graph(d)
    return (lmap, graph, tmap, tgraph), None


def shortest(oracle, a, b):
    lmap, graph = oracle[:2]
    r = graph.getRoute(lmap.laneletLayer[a], lmap.laneletLayer[b], 0, False)
    return [ll.id for ll in r.shortestPath()] if r else []


def default_followers(oracle, lane, n):
    """SSv2's followingLanelets from `lane` on lanelet2's graph: the next lanelet whose
    turn_direction is straight first, else the first (lanelet_wrapper route.cpp 113-140)."""
    lmap, graph = oracle[2:]
    out = [lane]
    while len(out) < n:
        nxt = graph.following(lmap.laneletLayer[out[-1]])
        if not nxt:
            break
        straight = [ll for ll in nxt if "turn_direction" in ll.attributes
                    and ll.attributes["turn_direction"] == "straight"]
        out.append((straight[0] if straight else nxt[0]).id)
    return out


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class AcquirePositionOnADefaultVehicle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()
        cls.oracle, why = lanelet2_oracle() if cls.world is not None else (None, cls.why)
        cls.why = cls.why or why

    def setUp(self):
        if self.world is None or self.oracle is None:
            self.skipTest(self.why)

    # --- helpers ------------------------------------------------------------------------------

    def run_npc(self, text, seconds, n=1, values=None):
        """Compile and run; frames[j] = (t, x, y, yaw, v) of the npc per slot after step j."""
        from scensim_batch import compile as C, core, playback
        p = Path(tempfile.mkdtemp()) / "npc_acquire.xosc"
        p.write_text(text)
        c = C.compile_scenario(p, values or [{}] * n, self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO] * 1, n=n), comp,
                            start_frames=19, step_time=DT)
        run.reset()
        i = c.index("npc")
        frames = []
        for _ in range(int(round(seconds / DT))):
            obs = run.step(cmds(n), DT)
            frames.append([(float(run.ctx.t[k]),) + tuple(float(obs[q][k, i])
                                                         for q in ("x", "y", "yaw", "v"))
                           for k in range(n)])
        return run, frames

    def lanes_driven(self, frames, expect, slot=0):
        """The lanelets of `expect` the npc's poses match, in order, each once, matching each
        pose against `expect` only (as SSv2 canonicalizes an entity against its route's
        lanelets: in a junction lanelets overlap); a pose on none of them ends the list
        with None."""
        out = []
        for f in frames:
            _, x, y, yaw, _ = f[slot]
            lp = self.world.lanelet_pose(x, y, yaw, lanes=list(expect))
            if lp is None:
                out.append(None)
                break
            if not out or out[-1] != lp[0]:
                out.append(lp[0])
        return out

    def assert_drives(self, start, goal, seconds):
        s_lane = self.world.lanelet_pose(*start)[0]
        g_lane, g_s, _ = self.world.lanelet_pose(*goal)
        want = shortest(self.oracle, s_lane, g_lane)
        self.assertTrue(want, "lanelet2 has a route here")
        run, frames = self.run_npc(scenario(start, goal), seconds)
        drove = self.lanes_driven(frames, want)
        self.assertEqual(drove[:len(want)], want)
        near = min(math.hypot(f[0][1] - goal[0], f[0][2] - goal[1]) for f in frames)
        self.assertLessEqual(near, 0.5, "it passes the goal")
        self.assertEqual(run.storyboard.errors, {})
        return run, frames

    # --- the cases ----------------------------------------------------------------------------

    # Expected to fail until the route plan is kept through the batch's route replanning
    # (npc._extend_routes, world.route_chain: 139's code, after its bundle; roadmap 092): today
    # the action ends the slot as not ported (storyboard.ROUTE_PLAN_NOT_PORTED).
    @unittest.expectedFailure
    def test_t1_i1s_lead_turns_onto_the_main_road(self):
        """i1's lead: lanelet2 goes 33476, 37233, 9379; the straight-first followers miss the
        goal (33476, 37014, 8194). It drives lanelet2's path and passes the goal."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i1_lead_brake.xosc", "i1_start",
                               "i1_lead")
        self.assertNotEqual(default_followers(self.oracle, 33476, 3), [33476, 37233, 9379])
        self.assert_drives(start, goal, 40.0)

    # Expected to fail until the route plan is kept through the batch's route replanning
    # (npc._extend_routes, world.route_chain: 139's code, after its bundle; roadmap 092): today
    # the action ends the slot as not ported (storyboard.ROUTE_PLAN_NOT_PORTED).
    @unittest.expectedFailure
    def test_t2_a_long_route_keeps_its_plan_through_a_replan(self):
        """The tour's s_stem_1: five lanelets, more than half a route (150 m) before its last
        turn, so the route is replanned on the way and must keep the plan."""
        start, goal = demo_use(DEMO / "town01_tour.xosc", "s_stem_start", "s_stem_1")
        self.assert_drives(start, goal, 60.0)

    def test_t3_a_goal_on_the_default_path_changes_nothing(self):
        """i4's oncoming car: the goal is on its start lanelet. Every pose bit-identical to the
        same scenario without the action."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        _, with_goal = self.run_npc(scenario(start, goal), 15.0)
        _, without = self.run_npc(scenario(start, None), 15.0)
        self.assertEqual(with_goal, without)

    def test_t4_a_goal_unreachable_without_a_lane_change(self):
        """A goal on a road lanelet lanelet2 cannot route to from i1's start: the vehicle follows
        the defaults (lanelet2's straight-first followers), changes no lane, and runs on."""
        start, _ = demo_use(DEMO / "incidents" / "town01_i1_lead_brake.xosc", "i1_start",
                            "i1_lead")
        s_lane = self.world.lanelet_pose(*start)[0]
        target = next(k for k, v in sorted(self.world.lanelets.items())
                      if v["subtype"] == "road" and k != s_lane
                      and not shortest(self.oracle, s_lane, k))
        cl = self.world.lanelets[target]["centerline"]
        m = len(cl) // 2
        goal = (cl[m][0], cl[m][1], math.atan2(cl[m + 1][1] - cl[m][1], cl[m + 1][0] - cl[m][0]))
        run, frames = self.run_npc(scenario(start, goal), 20.0)
        expect = default_followers(self.oracle, s_lane, 8)
        drove = self.lanes_driven(frames, expect)
        self.assertNotIn(None, drove)
        self.assertEqual(drove, expect[:len(drove)])
        self.assertGreaterEqual(len(drove), 3)
        self.assertEqual(run.outcome(), ["running"])

    def test_t5_a_goal_off_every_lanelet_ends_its_slot(self):
        """SSv2 throws "Goal of the vehicle entity should be on lane." (a semantic error that
        ends the scenario); here the slot ends, outcome error, naming it, and the other runs."""
        self.assertIsNone(self.world.lanelet_pose(*OFF_LANE))
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        values = [{"values": {"gx": goal[0], "gy": goal[1]}},
                  {"values": {"gx": OFF_LANE[0], "gy": OFF_LANE[1]}}]
        run, _ = self.run_npc(scenario(start, goal, goal_param=True), 3.0, n=2, values=values)
        self.assertEqual(run.outcome(), ["running", "error"])
        self.assertIn("Goal of the vehicle entity should be on lane", run.storyboard.errors[1])

    def test_t6_it_does_not_stop_at_the_goal(self):
        """i4's oncoming car, goal 174 m ahead on its lanelet: past the goal it keeps its target
        speed, on lanelet2's straight-first followers."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        run, frames = self.run_npc(scenario(start, goal), 30.0)
        g_lane, g_s, _ = self.world.lanelet_pose(*goal)
        past = [f[0] for f in frames
                if (lambda lp: lp is not None and (lp[0] != g_lane or lp[1] > g_s + 1.0))(
                    self.world.lanelet_pose(f[0][1], f[0][2], f[0][3]))
                and f[0][0] > 5.0]
        self.assertTrue(past, "it gets past the goal")
        self.assertTrue(all(abs(v - SPEED) < 0.05 for _, _, _, _, v in past[:40]))
        self.assertEqual(run.storyboard.errors, {})

    def test_t7_the_action_completes_on_its_start_tick(self):
        from scensim_batch.storyboard import COMPLETE, RUNNING
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        from scensim_batch import compile as C, core, playback
        p = Path(tempfile.mkdtemp()) / "t7.xosc"
        p.write_text(scenario(start, goal))
        c = C.compile_scenario(p, [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=19, step_time=DT)
        run.reset()
        sb = run.storyboard
        node, speed = sb.by_name("action", "npc_route"), sb.by_name("action", "npc_speed")
        seen = {}
        for _ in range(30):
            run.step(cmds(1), DT)
            for name, x in (("route", node), ("speed", speed)):
                st = int(sb.state[id(x)][0])
                if name not in seen and st in (RUNNING, COMPLETE):
                    seen[name] = (float(run.ctx.t[0]), st)
        self.assertEqual(seen["route"][1], COMPLETE)
        self.assertEqual(seen["route"][0], seen["speed"][0])

    def test_t8_off_a_lanelet_at_the_start_no_waypoint(self):
        """Off every lanelet when the action starts, no waypoint is queued (vehicle_entity.cpp
        184-186), so a goal whose route turns at a junction changes nothing: checked on the
        action's own decision, a pose off and a pose on a lanelet. Run, the vehicle off every
        lanelet stands at its pose at speed 0 whatever its target speed: FollowLane's
        stopEntity (follow_lane_action.cpp 90-95; issue 51). It never reaches a lanelet, so
        SSv2's second half, the defaults after it does, stays unexercised."""
        import torch as T
        from scensim_batch.storyboard import ROUTE_PLAN_NOT_PORTED, NpcRouteAction
        start, goal = demo_use(DEMO / "incidents" / "town01_i1_lead_brake.xosc", "i1_start",
                               "i1_lead")
        g_lane = self.world.lanelet_pose(*goal)[0]

        class Run:
            vehicles = type("V", (), {"chains": None})()

            def __init__(self, pose):
                self.obs = {q: T.tensor([[v]], dtype=T.float64)
                            for q, v in zip(("x", "y", "yaw"), pose)}

        off = NpcRouteAction._turns_off(Run(OFF_LANE), self.world, 0, 0, 0, g_lane)
        self.assertIsNone(off)
        on = NpcRouteAction._turns_off(Run(start), self.world, 0, 0, 0, g_lane)
        self.assertTrue(on.startswith(ROUTE_PLAN_NOT_PORTED), on)
        run, frames = self.run_npc(scenario(OFF_LANE, goal), 1.0)
        self.assertEqual(run.storyboard.errors, {})
        for f in frames:
            t, x, y, _, v = f[0]
            self.assertLessEqual(math.dist((x, y), OFF_LANE[:2]), 1e-9, f"moved at t={t}")
            self.assertEqual(v, 0.0, f"speed at t={t}")

    def test_t10_the_demos_uses_turn_where_lanelet2_turns(self):
        """Every AcquirePositionAction on an added NPC in the demo's incidents and tour: the
        action refuses (a turn off the default followers) exactly where lanelet2's shortest path
        leaves lanelet2's straight-first followers, and nowhere else (roadmap 092's table: i1's
        lead twice and the tour's s_stem_1)."""
        import glob
        import torch as T
        from scensim_batch.storyboard import NpcRouteAction

        class Run:
            vehicles = type("V", (), {"chains": None})()

            def __init__(self, pose):
                self.obs = {q: T.tensor([[v]], dtype=T.float64)
                            for q, v in zip(("x", "y", "yaw"), pose)}

        uses = []
        for path in sorted(glob.glob(str(DEMO / "incidents" / "*.xosc"))) + [
                str(DEMO / "town01_tour.xosc")]:
            root = ET.parse(path).getroot()
            for ev in root.iter("Event"):
                for a in ev.findall("Action"):
                    ea = a.find("GlobalAction/EntityAction")
                    if ea is not None and ea.find("AddEntityAction") is not None:
                        actor = ea.get("entityRef")
                        if any(x.find("PrivateAction/RoutingAction/AcquirePositionAction")
                               is not None for x in ev.findall("Action")):
                            uses.append((Path(path).name, ev.get("name"), actor,
                                         *demo_use(path, ev.get("name"), actor)))
        self.assertEqual(len(uses), 19)
        turns = []
        for name, event, actor, start, goal in uses:
            s_lane = self.world.lanelet_pose(*start)[0]
            g_lane = self.world.lanelet_pose(*goal)[0]
            want = shortest(self.oracle, s_lane, g_lane)
            turns_l2 = want != default_followers(self.oracle, s_lane, len(want))
            got = NpcRouteAction._turns_off(Run(start), self.world, 0, 0, 0, g_lane)
            self.assertEqual(got is not None, turns_l2, (name, event, actor, want, got))
            if turns_l2:
                turns.append((name, actor))
        self.assertEqual(sorted(turns), [("town01_i1_lead_brake.xosc", "i1_lead"),
                                         ("town01_tour.xosc", "i1_lead"),
                                         ("town01_tour.xosc", "s_stem_1")])

    def test_t9_every_pair_routes_as_lanelet2(self):
        """lane_path equals lanelet2's shortestPath for every ordered pair of Town01 road
        lanelets ([] where lanelet2 has no route), the 7.7 mm near-tie at 8194 included."""
        road = sorted(k for k, v in self.world.lanelets.items() if v["subtype"] == "road")
        bad = []
        for a in road:
            for b in road:
                if a != b and self.world.lane_path(a, b) != shortest(self.oracle, a, b):
                    bad.append((a, b))
        self.assertEqual(bad, [], f"{len(bad)} pairs differ, the first {bad[:3]}")


if __name__ == "__main__":
    unittest.main()
