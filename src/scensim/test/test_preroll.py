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
from pathlib import Path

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


# --- mode "shift" (133, 2026-11-28): the scene moves downstream instead, for a start whose
# --- lanes behind cannot take a run-up (K11c's street 6583 starts 5 m after a T-junction)

def straight(x0, length, step=2.0):
    n = int(length / step)
    return [[x0 + step * k, 0.0, 0.0] for k in range(n + 1)]


SHIFT_LANES = {1: {"length": 100.0, "previous": [], "centerline": straight(-100, 100)},
               2: {"length": 224.0, "previous": [1], "centerline": straight(0, 224)}}


def shift(tmp_path, lanes=SHIFT_LANES, values=None, **kw):
    src = scenario(tmp_path, **kw)
    vals = {"ego_speed": 8.0, "ego_s": 5.0, **(values or {})}
    return PR.pre_roll(src, vals, lanes, tmp_path / "out.xosc", mode="shift")


def lane_positions(path):
    root = ET.parse(path).getroot()
    out = {}
    for pr in root.iter("Private"):
        for lp in pr.iter("LanePosition"):
            out.setdefault(pr.get("entityRef"), []).append((lp.get("laneId"), lp.get("s")))
    return out


def test_shift_moves_every_other_position_on_the_ego_s_lane_by_d(tmp_path):
    info = shift(tmp_path, extra_ego=GOAL)
    d = A.pre_roll_distance(8.0)
    pos = lane_positions(tmp_path / "out.xosc")
    assert pos["ego"][0] == ("2", "$ego_s")                     # the ego's start stays
    assert pos["ego"][1] == ("2", "45")                         # its goal stays
    assert pos["walker"] == [("2", repr(round(47 + d, 6)))]
    assert info["mode"] == "shift" and info["distance_m"] == pytest.approx(d)
    assert info["shifted"] == [{"entity": "walker", "lane": 2, "from": 47.0,
                                "to": round(47 + d, 6)}]
    assert times(tmp_path / "out.xosc") == [pytest.approx(A.pre_roll_time(8.0)),
                                            pytest.approx(20 + A.pre_roll_time(8.0))]


def test_shift_refuses_a_position_past_the_lane_s_end(tmp_path):
    lanes = {**SHIFT_LANES, 2: {"length": 60.0, "previous": [1], "centerline": straight(0, 60)}}
    assert "past lane 2's end" in str(pytest.raises(PR.PreRollRefused, shift, tmp_path,
                                                    lanes=lanes).value)


def test_shift_refuses_a_lane_that_bends_over_the_span(tmp_path):
    bend = [[50 * math.sin(k / 50), 50 * (1 - math.cos(k / 50)), 0.0] for k in range(0, 225, 2)]
    lanes = {**SHIFT_LANES, 2: {"length": 224.0, "previous": [1], "centerline": bend}}
    assert "bends" in str(pytest.raises(PR.PreRollRefused, shift, tmp_path, lanes=lanes).value)


def test_shift_refuses_an_entity_on_another_lane(tmp_path):
    other = '<LanePosition roadId="" laneId="1" s="47" offset="-3.25"/>'
    msg = str(pytest.raises(PR.PreRollRefused, shift, tmp_path, walker_pos=other).value)
    assert "walker" in msg and "lane 1" in msg


def test_shift_refuses_a_world_position(tmp_path):
    wp = '<WorldPosition x="40" y="-3" z="0" h="1.57"/>'
    msg = str(pytest.raises(PR.PreRollRefused, shift, tmp_path, walker_pos=wp).value)
    assert "walker" in msg and "WorldPosition" in msg


# --- `scensim run --replay --pre-roll` and `scensim runs fidelity` ---------------------------

def test_pre_roll_is_for_a_replay_only(capsys):
    from scensim import run as R
    assert R.main(["x.xosc", "--pre-roll", "shift"]) == R.EXIT_REFUSED
    assert "--pre-roll is for --replay" in capsys.readouterr().err


def test_the_run_s_check_refuses_by_name_before_any_stack(tmp_path):
    from scensim import run as R
    src = scenario(tmp_path, walker_pos='<WorldPosition x="40" y="-3" z="0" h="1.57"/>')
    spec = R.RunSpec(src, {"ego_speed": "8.0", "ego_s": "5"})
    with pytest.raises(R.Refused) as e:
        R.check_pre_roll(spec, tmp_path, "shift", lanes=SHIFT_LANES)
    assert "--pre-roll shift" in str(e.value) and "walker" in str(e.value)
    assert spec.pre_roll is None


def test_the_run_s_check_keeps_the_mode_and_lanes_for_the_run(tmp_path):
    from scensim import run as R
    spec = R.RunSpec(scenario(tmp_path), {"ego_speed": "8.0", "ego_s": "5"})
    info = R.check_pre_roll(spec, tmp_path, "shift", lanes=SHIFT_LANES)
    assert spec.pre_roll["mode"] == "shift" and spec.pre_roll["lanes"] is SHIFT_LANES
    assert info["distance_m"] == pytest.approx(A.pre_roll_distance(8.0))


def test_fidelity_rows_name_a_replay_s_pre_roll(tmp_path):
    import json
    from scensim import sampled as S
    rid = "a" * 64
    for name, replay in (("orig", None), ("rep", {"of": rid, "of_run": "orig", "target": {},
                                                 "pre_roll": {"mode": "shift",
                                                              "distance_m": 31.0}})):
        d = tmp_path / name
        d.mkdir()
        r = {"verdict": "passed", "reason": "", "sample": {"drawn_id": rid}}
        if replay:
            r["replay"] = replay
        (d / "result.json").write_text(json.dumps(r))
    (row,) = S.fidelity([tmp_path / "orig", tmp_path / "rep"])["pairs"]
    assert row["pre_roll"] == {"mode": "shift", "distance_m": 31.0}


# --- truth_debug marks its runs as issue 195's debug option marks them ------------------------

def test_a_truth_debug_aeb_pilot_makes_its_runs_debug_runs(tmp_path):
    from scensim import results, run as R
    (tmp_path / "pilots").mkdir()
    (tmp_path / "pilots" / "aeb_truth.yaml").write_text(
        "aeb_ttc: {source: truth_debug, target_speed: $ego_speed}\n")
    (tmp_path / "pilots" / "aeb_lidar.yaml").write_text(
        "aeb_ttc: {source: lidar, target_speed: $ego_speed}\n")
    truth = [{"spec": {"kind": "simple", "args": {"config": "pilots/aeb_truth.yaml"}}}]
    lidar = [{"spec": {"kind": "simple", "args": {"config": "pilots/aeb_lidar.yaml"}}}]
    assert R.debug_options(truth, tmp_path) == ["aeb_ttc_truth_debug"]
    assert R.debug_options(lidar, tmp_path) == []
    assert "aeb_ttc_truth_debug" in results.DEBUG_OPTIONS
    r = results.RunResult("r", "passed", debug=["aeb_ttc_truth_debug"])
    assert R.outcome(r) == R.EXIT_DEBUG
    assert results.RunResult.from_json(r.to_json()) == r


def test_attachments_get_the_scenario_the_run_plays():
    """A run that writes its own copy (a pre-roll, a prop layout, zones) plays the copy, so its
    attachments must model the copy: the seats walker built from the record's file kept its kerb
    and conflict point 31 m behind the shifted walker, saw gaps 3.9 s too long and rejected every
    crossing (092 E1b row 2, the first 14-record column)."""
    import ast
    from scensim import run as R
    tree = ast.parse(Path(R.__file__).read_text())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Attribute) and n.func.attr == "env_for"]
    assert calls
    for c in calls:
        kw = {k.arg: k.value for k in c.keywords}
        assert isinstance(kw.get("scenario"), ast.Name) and kw["scenario"].id == "scenario_file"


# --- the ego at the record's speed at the record's pose (133: 0.95 x ego_speed) ---------------

def frames_of(speeds, dt=0.05):
    """Gap-trace frames of an ego along +x at these speeds, one per step."""
    x, out = 0.0, []
    for k, v in enumerate(speeds):
        out.append({"type": "frame", "frame": k, "sim_time": k * dt,
                    "entities": {"ego": {"ssv2": [x, 0.0, 0.0, 0.0, 0.0, 0.0],
                                         "velocity": [v, 0.0, 0.0]}}})
        x += v * dt
    return out


def test_the_ego_s_speed_where_it_has_travelled_the_pre_roll():
    from scensim import preroll as PR
    ramp = [min(0.1 * k, 8.0) for k in range(400)]     # 2 m/s^2 to 8 m/s, then held
    fr = frames_of(ramp)
    v, t = PR.speed_at_pose(fr, "ego", 30.0)
    assert v == pytest.approx(8.0) and 4.0 < t < 6.0
    assert PR.speed_at_pose(fr, "ego", 1e6) == (None, None)     # never got there


@pytest.mark.parametrize("held,ok", [(7.99, True), (7.6, True), (7.5, False)])
def test_the_check_needs_0_95_of_the_record_s_speed(held, ok):
    from scensim import preroll as PR
    info = {"ego": "ego", "ego_speed": 8.0, "distance_m": 30.0}
    c = PR.check(info, frames_of([held] * 200))
    assert c["ok"] is ok and c["need"] == pytest.approx(7.6) and c["v_at_pose"] == pytest.approx(held)
    assert info["check"] is c


def test_the_check_fails_when_the_ego_never_reaches_the_pose():
    from scensim import preroll as PR
    c = PR.check({"ego": "ego", "ego_speed": 8.0, "distance_m": 300.0}, frames_of([8.0] * 20))
    assert c["ok"] is False and c["v_at_pose"] is None and "never" in c["why"]


def test_a_pre_roll_needs_the_gap_trace(tmp_path):
    from scensim import run as R
    with pytest.raises(R.Refused, match="gap_trace"):
        R.check_pre_roll_trace({"logging": {"gap_trace": False}}, "shift")
    R.check_pre_roll_trace({}, "shift")


def test_attachments_get_the_run_s_sample_record():
    import ast
    from scensim import run as R
    tree = ast.parse(Path(R.__file__).read_text())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Attribute) and n.func.attr == "env_for"]
    for c in calls:
        kw = {k.arg: k.value for k in c.keywords}
        assert isinstance(kw.get("sample"), ast.Attribute) and kw["sample"].attr == "sample"
