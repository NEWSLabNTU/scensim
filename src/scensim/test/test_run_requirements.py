"""Testing framework T2 (plan 2026-12-02, task 2): a run's requirements, resolved from the
scenario's names and the suite's entries (the suite overrides by name, recorded), and their
block in result.json. Written against task 1's Interfaces (scensim.requirements)."""
import math

import pytest

from scensim.results import ResultError, RunResult

from scensim import requirements  # noqa: E402  (task 1's module; red until it lands)


def ttc_suite(tau):
    # T1's user-formula form (plan, task 1): one level, a list of predicates is "and"
    return {"name": "ttc_min", "kind": "safety", "scale": 1.0,
            "always": [{"quantity": "ttc", "op": ">", "threshold": tau,
                        "args": {"cap_s": 10.0}}]}


def threshold(req):
    (p,) = [p for p in req.predicates if p.quantity == "ttc"]
    return p.threshold


def test_suite_overrides_by_name():
    r = requirements.resolve(["no_contact", "ttc_min"], [ttc_suite(3.0)])
    by = {q.name: q for q in r.requirements}
    assert set(by) == {"no_contact", "ttc_min"}
    assert threshold(by["ttc_min"]) == 3.0
    assert [o["name"] for o in r.overrides] == ["ttc_min"]
    (o,) = r.overrides
    assert o["scenario"] != o["suite"]
    assert threshold(requirements.parse(o["suite"])) == 3.0
    assert threshold(requirements.parse(o["scenario"])) == 2.0   # the catalogue's tau


def test_suite_adds_without_override():
    extra = {"name": "keep_half_metre", "always": ["gap > 0.5"]}
    r = requirements.resolve(["no_contact"], [extra])
    assert {q.name for q in r.requirements} == {"no_contact", "keep_half_metre"}
    assert r.overrides == []


def test_resolved_hash_stable():
    a = requirements.resolve(["no_contact", "ttc_min"], [ttc_suite(3.0)])
    b = requirements.resolve(["no_contact", "ttc_min"], [ttc_suite(3.0)])
    c = requirements.resolve(["no_contact", "ttc_min"], [ttc_suite(3.5)])
    assert a.sha256 == b.sha256 and len(a.sha256) == 64
    assert c.sha256 != a.sha256


def goal_of(req):
    return [p.args.get("goal") for p in req.predicates if p.quantity == "goal_distance"]


def test_goal_injected_into_reach_goal():
    # reach_goal needs args.goal (T1); T2 resolves the run's goal into it
    r = requirements.resolve(["no_contact", "reach_goal"], [], goal=[120.0, -5.0])
    (rg,) = [q for q in r.requirements if q.name == "reach_goal"]
    assert goal_of(rg) == [[120.0, -5.0]]


def test_goal_does_not_touch_the_catalogue():
    # catalogue() shares its Predicate objects and args (139): resolve must build new ones
    requirements.resolve(["reach_goal"], [], goal=[120.0, -5.0])
    assert goal_of(requirements.catalogue()["reach_goal"]) == [None]


def test_suite_goal_kept():
    mine = {"name": "reach_goal", "args": {"goal": [1.0, 2.0]}}
    r = requirements.resolve(["reach_goal"], [mine], goal=[120.0, -5.0])
    (rg,) = r.requirements
    assert goal_of(rg) == [[1.0, 2.0]]


def test_reach_goal_without_goal_refused():
    with pytest.raises(requirements.RequirementError, match="goal"):
        requirements.resolve(["reach_goal"], [])


def test_unknown_scenario_name_refused():
    with pytest.raises(requirements.RequirementError, match="no_such"):
        requirements.resolve(["no_such"], [])


def block(robustness=-0.2):
    return {"sha256": "0" * 64, "overrides": [],
            "items": {"no_contact": {"kind": "safety", "robustness": robustness,
                                     "passed": robustness > 0}}}


def test_result_block_validates():
    r = RunResult("x_r0", "passed", requirements=block(1.5))
    assert RunResult.from_json(r.to_json()) == r
    assert "requirements" not in RunResult("x_r0", "passed").to_dict()


def test_result_block_infinite_robustness():
    # no_contact is +inf in a run with no other entity (spec section 2.4); it must round-trip
    r = RunResult("x_r0", "passed", requirements=block(math.inf))
    assert RunResult.from_json(r.to_json()).requirements["items"]["no_contact"]["robustness"] \
        == math.inf


def test_result_block_problems():
    bad = block()
    del bad["items"]["no_contact"]["robustness"]
    with pytest.raises(ResultError, match="robustness"):
        RunResult("x_r0", "passed", requirements=bad).to_json()
    wrong = block(0.5)
    wrong["items"]["no_contact"]["passed"] = False
    with pytest.raises(ResultError, match="passed"):
        RunResult("x_r0", "passed", requirements=wrong).to_json()


# --- the runner: a suite's `requirements:` and the block after a run (T2, run.py) -----------

import yaml  # noqa: E402

from scensim import project, run  # noqa: E402
from test_truth import EP, END, entity, frame, write  # noqa: E402

XOSC = """<?xml version="1.0"?>
<OpenSCENARIO><FileHeader author="t" date="2026-12-02T00:00:00" description="t">
<Properties>{props}</Properties></FileHeader></OpenSCENARIO>"""


def scenario(tmp_path, names=None, name="a.xosc"):
    props = (f'<Property name="scensim.requirements" value="{names}"/>' if names else "")
    (tmp_path / name).write_text(XOSC.format(props=props))
    return tmp_path / name


def test_suite_key_known():
    assert "requirements" in project.SUITE_KEYS


def test_suite_requirements_reach_each_run(tmp_path):
    scenario(tmp_path, "no_contact,ttc_min")
    (tmp_path / "s.yaml").write_text(yaml.safe_dump({"scenarios": ["a.xosc"],
                                                     "requirements": [ttc_suite(3.0)],
                                                     "repetitions": 2}))
    specs, _ = run.expand(tmp_path / "s.yaml", tmp_path)
    assert [s.requirements for s in specs] == [[ttc_suite(3.0)]] * 2


def test_suite_bad_requirement_refused(tmp_path):
    scenario(tmp_path)
    (tmp_path / "s.yaml").write_text(yaml.safe_dump({
        "scenarios": ["a.xosc"], "requirements": [{"name": "x", "always": ["speed > 1"]}]}))
    with pytest.raises(run.Refused, match="unknown quantity"):
        run.expand(tmp_path / "s.yaml", tmp_path)


def test_reach_goal_without_goal_refused_at_expand(tmp_path):
    scenario(tmp_path, "reach_goal")
    (tmp_path / "s.yaml").write_text(yaml.safe_dump({"scenarios": ["a.xosc"]}))
    with pytest.raises(run.Refused, match="goal"):
        run.expand(tmp_path / "s.yaml", tmp_path)


def test_scenario_names_read(tmp_path):
    assert requirements.scenario_names(scenario(tmp_path, "no_contact, ttc_min")) == \
        ["no_contact", "ttc_min"]
    assert requirements.scenario_names(scenario(tmp_path, None, "b.xosc")) == []


def test_run_block(tmp_path):
    sc = scenario(tmp_path, "no_contact")
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("npc", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "npc": (9, 0, 0)}),
                     frame(2, {"ego": (0, 0, 0), "npc": (7, 0, 0)}), END])
    spec = run.RunSpec(sc, requirements=[{"name": "keep_1m", "always": ["gap > 1"]}])
    b = run.requirements_block(spec, tmp_path, map_dir=None)
    assert set(b["items"]) == {"no_contact", "keep_1m"}
    assert b["items"]["no_contact"]["robustness"] == pytest.approx(3.0)   # 7 - 4 m of boxes
    assert b["items"]["keep_1m"]["passed"] is True
    assert RunResult("x_r0", "passed", requirements=b).to_dict()["requirements"] == b


def test_run_block_none_without_requirements(tmp_path):
    spec = run.RunSpec(scenario(tmp_path))
    assert run.requirements_block(spec, tmp_path, map_dir=None) is None


def test_run_block_without_truth_names_it(tmp_path):
    spec = run.RunSpec(scenario(tmp_path, "no_contact"))
    b = run.requirements_block(spec, tmp_path, map_dir=None)
    assert "no ego frames" in b["items"]["no_contact"]["error"]


# --- the run's goal (#343): the ego's AcquirePositionAction, passed to resolve ---------------

GOAL_XOSC = """<?xml version="1.0"?>
<OpenSCENARIO><FileHeader author="t" date="2026-12-18T00:00:00" description="t">
<Properties><Property name="scensim.requirements" value="{names}"/></Properties></FileHeader>
<ParameterDeclarations>
  <ParameterDeclaration name="goal_x" parameterType="double" value="120.0"/>
</ParameterDeclarations>
<Entities>
  <ScenarioObject name="npc"><Vehicle name="v"/></ScenarioObject>
  <ScenarioObject name="ego"><Vehicle name="v"/>
    <ObjectController><Controller name="{controller}"/></ObjectController></ScenarioObject>
</Entities>
<Storyboard><Init><Actions>
  <Private entityRef="npc"><PrivateAction><RoutingAction><AcquirePositionAction><Position>
    <WorldPosition x="5.0" y="6.0" z="0"/></Position></AcquirePositionAction></RoutingAction>
  </PrivateAction></Private>
  <Private entityRef="ego"><PrivateAction><RoutingAction><AcquirePositionAction><Position>
    <WorldPosition x="{x}" y="-129.8" z="0" h="3.14159"/></Position></AcquirePositionAction>
  </RoutingAction></PrivateAction></Private>
</Actions></Init></Storyboard></OpenSCENARIO>"""


def goal_scenario(tmp_path, names="reach_goal", x="120.0", controller="Autoware"):
    p = tmp_path / "g.xosc"
    p.write_text(GOAL_XOSC.format(names=names, x=x, controller=controller))
    return p


def test_scenario_goal_is_the_egos_acquire_position(tmp_path):
    assert requirements.scenario_goal(goal_scenario(tmp_path)) == [120.0, -129.8]


def test_scenario_goal_reads_parameters(tmp_path):
    sc = goal_scenario(tmp_path, x="$goal_x")
    assert requirements.scenario_goal(sc) == [120.0, -129.8]
    assert requirements.scenario_goal(sc, {"goal_x": 90}) == [90.0, -129.8]


def test_scenario_goal_none_without_an_ego_goal(tmp_path):
    assert requirements.scenario_goal(scenario(tmp_path, "reach_goal")) is None
    # the npc's goal is not the run's: without an ego there is none
    assert requirements.scenario_goal(goal_scenario(tmp_path, controller="x")) is None


def test_reach_goal_from_the_scenarios_goal_at_expand(tmp_path):
    # #343: a run whose spec names reach_goal without a goal resolves from the run's own goal
    goal_scenario(tmp_path)
    (tmp_path / "s.yaml").write_text(yaml.safe_dump({"scenarios": ["g.xosc"]}))
    specs, _ = run.expand(tmp_path / "s.yaml", tmp_path)
    assert len(specs) == 1


def test_run_block_reach_goal_from_the_scenarios_goal(tmp_path):
    sc = goal_scenario(tmp_path)
    write(tmp_path, [EP, entity("ego", "ego", 0),
                     frame(1, {"ego": (100.0, -129.8, 0)}),
                     frame(2, {"ego": (119.5, -129.8, 0)}), END])
    b = run.requirements_block(run.RunSpec(sc), tmp_path, map_dir=None)
    it = b["items"]["reach_goal"]
    assert it["robustness"] == pytest.approx(1.5)   # the catalogue's 2.0 m, 0.5 m away
    assert it["passed"] is True
