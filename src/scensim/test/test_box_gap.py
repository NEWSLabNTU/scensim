"""Issue 206: a run with a commanded entity is judged by the box-to-box gap, the batch's own
score, as well as by physical_verdict's contact impulses: a walker commanded on the tick gate
reports no contact on CARLA, so a seats ego drove through it and passed. Built in, on whenever
an entity is commanded, no off switch: a car through a pedestrian fails."""
import ast
import json
from pathlib import Path

import pytest

from scensim import judges, truth

from test_truth import END, EP, entity, frame, write


def ped(name="walker", index=1):
    return entity(name, "pedestrian", index, dims=(0.4, 0.5, 1.8), center=(0, 0, 0.9))


def test_closest_can_take_only_some_kinds(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("van", "misc_object", 1), ped(index=2),
                     frame(1, {"ego": (0, 0, 0), "van": (3.0, 0, 0), "walker": (6.0, 0, 0)}), END])
    tr = truth.load(tmp_path)
    assert truth.closest(tr)["entity"] == "van"
    c = truth.closest(tr, kinds=("pedestrian", "vehicle"))
    assert c["entity"] == "walker" and c["gap"] == pytest.approx(6.0 - 2.0 - 0.2)


def test_an_overlap_with_a_pedestrian_fails(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), ped(),
                     frame(1, {"ego": (0, 0, 0), "walker": (8.0, 0, 0)}),
                     frame(2, {"ego": (0, 0, 0), "walker": (2.1, 0, 0)}), END])
    r = judges.box_gap(tmp_path)
    assert r["name"] == judges.BOX_GAP and r["verdict"] == "failed"
    assert r["closest"]["entity"] == "walker" and r["closest"]["gap"] < 0
    assert "walker" in r["message"] and "pedestrian" in r["message"]
    assert r["event"] == "collision.pedestrian"
    assert judges.summary(tmp_path)[judges.BOX_GAP] == "failed"     # on disk, as the others


def test_touching_is_a_contact_and_a_clear_pass_is_not(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("car", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "car": (4.0, 0, 0)}), END])
    assert judges.box_gap(tmp_path)["verdict"] == "failed"          # gap 0: touching
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("car", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "car": (4.3, 0, 0)}), END])
    r = judges.box_gap(tmp_path)
    assert r["verdict"] == "passed" and r["closest"]["gap"] == pytest.approx(0.3)


def test_a_misc_object_is_not_judged_by_it(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("van", "misc_object", 1),
                     frame(1, {"ego": (0, 0, 0), "van": (1.0, 0, 0)}), END])
    assert judges.box_gap(tmp_path)["verdict"] == "passed"


def test_no_trace_is_an_error(tmp_path):
    r = judges.box_gap(tmp_path)
    assert r["verdict"] == "error" and "gap trace" in r["message"]


def test_it_runs_when_an_entity_is_commanded():
    assert judges.box_gap_wanted([{"name": "walker", "commands": ["walker"]}])
    assert not judges.box_gap_wanted([{"name": "rec", "run": ["true"]}])
    assert not judges.box_gap_wanted([])


def test_it_cannot_be_turned_off():
    found = judges.problems([{"name": judges.BOX_GAP, "run": ["true"]}])
    assert any(judges.BOX_GAP in str(f) for f in found)


def test_run_applies_it():
    from scensim import run as R
    src = Path(R.__file__).read_text()
    tree = ast.parse(src)
    names = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
    assert {"box_gap", "box_gap_wanted"} <= names


# --- issue 345 (option 1): box_gap decides what physical_verdict cannot observe -------------

JUNIT_345 = """<?xml version='1.0' encoding='utf-8'?>
<testsuites tests="2" failures="0" errors="0"><testsuite name="s" tests="2" failures="0" errors="0">
<testcase name="s" />
<testcase name="carla_contact"><properties>{props}</properties></testcase>
</testsuite></testsuites>
"""


def contact_run(tmp_path, pv="passed", not_observed="", contacted="", box=None):
    props = "".join(f'<property name="{k}" value="{v}" />'
                    for k, v in (("not_observed", not_observed), ("contacted", contacted)) if v)
    (tmp_path / "junit.xml").write_text(JUNIT_345.format(props=props))
    jd = tmp_path / "judges"
    jd.mkdir(exist_ok=True)
    (jd / "physical_verdict.json").write_text(
        f'{{"name": "physical_verdict", "verdict": "{pv}", "message": "m"}}')
    if box is not None:
        (jd / "box_gap.json").write_text(json.dumps(box))
    return tmp_path


def box_rec(verdict, entity="walker", kind="pedestrian", gap=-1.1962):
    return {"name": "box_gap", "verdict": verdict,
            "closest": {"gap": gap, "entity": entity, "kind": kind, "frame": 105, "sim_time": 5.2}}


def test_it_reads_what_physical_verdict_did_not_observe(tmp_path):
    contact_run(tmp_path, not_observed="walker,ped2")
    assert judges.not_observed(tmp_path) == ["walker", "ped2"]
    assert judges.not_observed(tmp_path / "nowhere") == []


def test_it_runs_for_an_unobserved_entity_without_a_command():
    assert judges.box_gap_wanted([], not_observed=["ped"])
    assert not judges.box_gap_wanted([], not_observed=[])


def test_it_can_judge_only_named_entities(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("car", "vehicle", 1), ped(index=2),
                     frame(1, {"ego": (0, 0, 0), "car": (3.0, 0, 0), "walker": (9.0, 0, 0)}), END])
    assert judges.box_gap(tmp_path)["verdict"] == "failed"               # the car
    r = judges.box_gap(tmp_path, names=["walker"])
    assert r["verdict"] == "passed" and r["closest"]["entity"] == "walker"


def test_the_line_says_box_gap_decides_an_unobserved_walker(tmp_path):
    # seed 31 of T9 C: box_gap failed on the commanded walker, carla_contact passed
    contact_run(tmp_path, not_observed="walker", box=box_rec("failed"))
    note = judges.contact_note(tmp_path)
    assert "not observed" in note and "'walker'" in note and "box_gap decides" in note
    assert "disagree" not in note


def test_the_line_names_an_unobserved_entity_even_on_a_pass(tmp_path):
    contact_run(tmp_path, not_observed="walker", box=box_rec("passed", gap=0.49))
    assert "'walker'" in judges.contact_note(tmp_path)


def test_box_gap_failing_on_an_observed_entity_is_a_disagreement(tmp_path):
    contact_run(tmp_path, box=box_rec("failed", entity="car", kind="vehicle", gap=-0.2))
    note = judges.contact_note(tmp_path)
    assert "judges disagree" in note and "'car'" in note and "box_gap" in note


def test_physical_verdict_failing_where_box_gap_passed_is_a_disagreement(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("car", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "car": (9.0, 0, 0)}), END])
    contact_run(tmp_path, pv="failed", contacted="car",
                box=box_rec("passed", entity="car", kind="vehicle", gap=5.0))
    note = judges.contact_note(tmp_path)
    assert "judges disagree" in note and "physical_verdict" in note and "'car'" in note


def test_no_disagreement_over_what_box_gap_does_not_judge(tmp_path):
    # a contact with a prop or the static world is physical_verdict's alone
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("van", "misc_object", 1),
                     frame(1, {"ego": (0, 0, 0), "van": (9.0, 0, 0)}), END])
    contact_run(tmp_path, pv="failed", contacted="van", box=box_rec("passed", gap=5.0))
    assert judges.contact_note(tmp_path) == ""
    contact_run(tmp_path, pv="failed", box=box_rec("passed", gap=5.0))   # static only
    assert judges.contact_note(tmp_path) == ""


def test_nothing_to_say_when_they_agree(tmp_path):
    contact_run(tmp_path, box=box_rec("passed", gap=3.0))
    assert judges.contact_note(tmp_path) == ""
    other = tmp_path / "no_box_gap"
    other.mkdir()
    contact_run(other)                                   # box_gap did not run
    assert judges.contact_note(other) == ""


def test_the_run_line_carries_the_note(tmp_path):
    from scensim import results
    from scensim import run as R
    contact_run(tmp_path, not_observed="walker", box=box_rec("failed"))
    line = R.line(results.RunResult(run_id="r", verdict="failed", reason="box"), tmp_path)
    assert judges.contact_note(tmp_path) in line
