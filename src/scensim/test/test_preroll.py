"""092 E1b row 2: `scensim run --replay --pre-roll` (scensim.preroll). A seat spawns every car at
rest (issue 175; the spawn velocity is an open item), so a record whose ego starts at speed is
replayed with the ego's start moved back along its lanes by the pre-roll's distance, far enough
for aeb_ttc's speed hold to reach the record's speed at the record's pose. Every
SimulationTimeCondition is shifted by the pre-roll's time. What a moved start would change is
refused by name:
- a SimulationTimeCondition that starts anything but the story or stops the scenario;
- an ego Init action other than its TeleportAction and SpeedAction;
- an ego start that is not a LanePosition;
- another entity placed relative to the ego in the Init;
- a condition on the ego's travelled distance;
- lanes behind the start that are too short or ambiguous."""
import math
import xml.etree.ElementTree as ET

import pytest

from scensim import preroll as PR
from scensim_agent.adapters import aeb_ttc as A

# lane 2 follows lane 1; the ego starts on lane 2 at s 5 (CS1's K11c shape)
LANES = {1: {"length": 100.0, "previous": []}, 2: {"length": 50.0, "previous": [1]}}

INIT_EGO = """<Private entityRef="ego"><PrivateAction><TeleportAction><Position>
        <LanePosition roadId="" laneId="2" s="$ego_s" offset="0"/></Position></TeleportAction></PrivateAction>
        <PrivateAction><LongitudinalAction><SpeedAction>
          <SpeedActionDynamics dynamicsShape="step" value="0" dynamicsDimension="time"/>
          <SpeedActionTarget><AbsoluteTargetSpeed value="$ego_speed"/></SpeedActionTarget>
        </SpeedAction></LongitudinalAction></PrivateAction>{extra_ego}</Private>"""

XOSC = """<OpenSCENARIO><ParameterDeclarations>
  <ParameterDeclaration name="ego_speed" parameterType="double" value="8.0"/>
  <ParameterDeclaration name="ego_s" parameterType="double" value="5"/>
</ParameterDeclarations><Storyboard><Init><Actions>
      {init_ego}
      <Private entityRef="walker"><PrivateAction><TeleportAction><Position>
        {walker_pos}</Position></TeleportAction></PrivateAction></Private>
    </Actions></Init>
    <Story name="main"><Act name="act"><ManeuverGroup maximumExecutionCount="1" name="g">
      <Actors selectTriggeringEntities="false"><EntityRef entityRef="walker"/></Actors>
      <Maneuver name="m"><Event name="go" priority="overwrite"><Action name="walk"><PrivateAction/></Action>
        <StartTrigger><ConditionGroup><Condition name="c" delay="0" conditionEdge="rising">
          {walker_trigger}</Condition></ConditionGroup></StartTrigger></Event></Maneuver></ManeuverGroup>
      <StartTrigger><ConditionGroup><Condition name="start" delay="0" conditionEdge="none">
        <ByValueCondition><SimulationTimeCondition value="0" rule="greaterThan"/></ByValueCondition>
      </Condition></ConditionGroup></StartTrigger></Act></Story>
    <StopTrigger><ConditionGroup><Condition name="end" delay="0" conditionEdge="rising">
      <ByValueCondition><SimulationTimeCondition value="20" rule="greaterThan"/></ByValueCondition>
    </Condition></ConditionGroup></StopTrigger></Storyboard></OpenSCENARIO>"""

APPROACH = """<ByEntityCondition><TriggeringEntities triggeringEntitiesRule="any">
            <EntityRef entityRef="ego"/></TriggeringEntities><EntityCondition>
            <TimeToCollisionCondition value="3" rule="lessThan"><TimeToCollisionConditionTarget>
            <EntityRef entityRef="walker"/></TimeToCollisionConditionTarget></TimeToCollisionCondition>
            </EntityCondition></ByEntityCondition>"""
WALKER_LANE = '<LanePosition roadId="" laneId="2" s="47" offset="-3.25"/>'


def scenario(tmp_path, extra_ego="", walker_pos=WALKER_LANE, walker_trigger=APPROACH):
    p = tmp_path / "s.xosc"
    p.write_text(XOSC.format(init_ego=INIT_EGO.format(extra_ego=extra_ego),
                             walker_pos=walker_pos, walker_trigger=walker_trigger))
    return p


def run(tmp_path, values=None, lanes=LANES, **kw):
    src = scenario(tmp_path, **kw)
    vals = {"ego_speed": 8.0, "ego_s": 5.0, **(values or {})}
    return PR.pre_roll(src, vals, lanes, tmp_path / "out.xosc")


def ego_lane_position(path):
    root = ET.parse(path).getroot()
    pr = next(p for p in root.iter("Private") if p.get("entityRef") == "ego")
    lp = pr.find(".//TeleportAction//LanePosition")
    return lp.get("laneId"), float(lp.get("s"))


def times(path):
    return [float(c.get("value")) for c in ET.parse(path).getroot().iter("SimulationTimeCondition")]


def test_the_start_moves_back_into_the_lane_before(tmp_path):
    info = run(tmp_path)
    d = A.pre_roll_distance(8.0)
    assert info["distance_m"] == pytest.approx(d)
    lane, s = ego_lane_position(tmp_path / "out.xosc")
    assert (lane, s) == ("1", pytest.approx(100.0 - (d - 5.0)))
    assert info["from"] == {"lane": 2, "s": 5.0} and info["to"]["lane"] == 1
    assert info["ego_speed"] == 8.0


def test_a_start_far_enough_along_stays_on_its_lane(tmp_path):
    run(tmp_path, values={"ego_s": 45.0})
    lane, s = ego_lane_position(tmp_path / "out.xosc")
    assert (lane, s) == ("2", pytest.approx(45.0 - A.pre_roll_distance(8.0)))


def test_every_simulation_time_moves_by_the_pre_roll_s_time(tmp_path):
    info = run(tmp_path)
    t = A.pre_roll_time(8.0)
    assert info["time_s"] == pytest.approx(t) and t > 0
    assert times(tmp_path / "out.xosc") == [pytest.approx(0 + t), pytest.approx(20 + t)]
    assert info["shifted_time_conditions"] == 2


def normalised(path):
    """The scenario with the ego's start and every SimulationTime value blanked."""
    root = ET.parse(path).getroot()
    ego = next(p for p in root.iter("Private") if p.get("entityRef") == "ego")
    ego.find(".//TeleportAction//LanePosition").attrib.update(laneId="*", s="*")
    for c in root.iter("SimulationTimeCondition"):
        c.set("value", "*")
    return ET.tostring(root)


def test_nothing_else_in_the_scenario_changes(tmp_path):
    run(tmp_path)
    assert normalised(tmp_path / "s.xosc") == normalised(tmp_path / "out.xosc")


def refused(tmp_path, **kw):
    with pytest.raises(PR.PreRollRefused) as e:
        run(tmp_path, **kw)
    return str(e.value)


def test_lanes_too_short_behind_are_refused(tmp_path):
    lanes = {1: {"length": 10.0, "previous": []}, 2: {"length": 50.0, "previous": [1]}}
    assert "lane 1 has no lane before it" in refused(tmp_path, lanes=lanes)


def test_two_lanes_before_take_the_straight_one(tmp_path):
    """As SSv2's followingLanelets prefers the straight follower: a junction's straight lane."""
    lanes = {1: {"length": 100.0, "previous": [], "turn_direction": "left"},
             3: {"length": 100.0, "previous": [], "turn_direction": "straight"},
             2: {"length": 50.0, "previous": [1, 3], "turn_direction": "straight"}}
    info = run(tmp_path, lanes=lanes)
    assert info["to"]["lane"] == 3
    assert info["path"] == [2, 3]


def test_two_lanes_before_with_no_single_straight_one_are_refused(tmp_path):
    for dirs in (("left", "right"), ("straight", "straight")):
        lanes = {1: {"length": 100.0, "previous": [], "turn_direction": dirs[0]},
                 3: {"length": 100.0, "previous": [], "turn_direction": dirs[1]},
                 2: {"length": 50.0, "previous": [1, 3]}}
        assert "2 lanes before lane 2" in refused(tmp_path, lanes=lanes)


def test_a_time_condition_starting_an_entity_s_event_is_refused(tmp_path):
    at = '<ByValueCondition><SimulationTimeCondition value="4" rule="greaterThan"/></ByValueCondition>'
    assert "SimulationTimeCondition" in refused(tmp_path, walker_trigger=at)


def test_an_entity_placed_relative_to_the_ego_is_refused(tmp_path):
    rel = '<RelativeLanePosition entityRef="ego" dLane="0" ds="40" offset="-3"/>'
    assert "walker" in refused(tmp_path, walker_pos=rel)


def test_a_condition_on_the_ego_s_travelled_distance_is_refused(tmp_path):
    trav = """<ByEntityCondition><TriggeringEntities triggeringEntitiesRule="any">
            <EntityRef entityRef="ego"/></TriggeringEntities><EntityCondition>
            <TraveledDistanceCondition value="30"/></EntityCondition></ByEntityCondition>"""
    assert "TraveledDistanceCondition" in refused(tmp_path, walker_trigger=trav)


def test_another_ego_init_action_is_refused(tmp_path):
    lat = """<PrivateAction><LateralAction><LaneOffsetAction continuous="false">
          <LaneOffsetActionDynamics dynamicsShape="step"/><LaneOffsetTarget>
          <AbsoluteTargetLaneOffset value="0.5"/></LaneOffsetTarget></LaneOffsetAction>
          </LateralAction></PrivateAction>"""
    assert "LateralAction" in refused(tmp_path, extra_ego=lat)


def test_a_world_position_start_is_refused(tmp_path):
    src = scenario(tmp_path)
    src.write_text(src.read_text().replace(
        '<LanePosition roadId="" laneId="2" s="$ego_s" offset="0"/>',
        '<WorldPosition x="1" y="2" z="0" h="0"/>'))
    with pytest.raises(PR.PreRollRefused) as e:
        PR.pre_roll(src, {"ego_speed": 8.0}, LANES, tmp_path / "out.xosc")
    assert "LanePosition" in str(e.value)


def test_an_ego_at_rest_needs_no_pre_roll(tmp_path):
    info = run(tmp_path, values={"ego_speed": 0.0})
    assert info["distance_m"] == 0.0 and info["time_s"] == 0.0
    assert ego_lane_position(tmp_path / "out.xosc") == ("2", 5.0)


def test_lanes_from_a_map_export():
    doc = {"lanelets": {"1": {"centerline": [[float(x), 0.0, 0.0] for x in range(0, 101, 2)],
                              "previous": []},
                        "2": {"centerline": [[100.0 + x, 0.0, 0.0] for x in range(0, 51, 2)],
                              "previous": [1]}}}
    doc["lanelets"]["1"]["turn_direction"] = "straight"
    doc["lanelets"]["2"]["turn_direction"] = "else"
    lanes = PR.lanes_of(doc)
    assert (lanes[1]["turn_direction"], lanes[2]["turn_direction"]) == ("straight", "else")
    assert lanes[1]["length"] == pytest.approx(100.0, abs=1e-6)
    assert lanes[2]["previous"] == [1] and math.isclose(lanes[2]["length"], 50.0, abs_tol=1e-6)


GOAL = """<PrivateAction><RoutingAction><AcquirePositionAction><Position>
          <LanePosition roadId="" laneId="2" s="45" offset="0"/></Position></AcquirePositionAction>
          </RoutingAction></PrivateAction>"""


def test_an_ego_goal_at_a_lane_position_is_kept(tmp_path):
    info = run(tmp_path, extra_ego=GOAL)
    assert info["to"]["lane"] == 1
    root = ET.parse(tmp_path / "out.xosc").getroot()
    goal = root.find(".//RoutingAction//LanePosition")
    assert (goal.get("laneId"), goal.get("s")) == ("2", "45")      # the goal does not move


def test_an_ego_goal_relative_to_the_ego_is_refused(tmp_path):
    rel = GOAL.replace('<LanePosition roadId="" laneId="2" s="45" offset="0"/>',
                       '<RelativeLanePosition entityRef="ego" dLane="0" ds="40" offset="0"/>')
    assert "RoutingAction" in refused(tmp_path, extra_ego=rel)
