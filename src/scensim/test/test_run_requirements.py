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
