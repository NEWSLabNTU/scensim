"""Issue 206: a run with a commanded entity is judged by the box-to-box gap, the batch's own
score, as well as by physical_verdict's contact impulses: a walker commanded on the tick gate
reports no contact on CARLA, so a seats ego drove through it and passed. Built in, on whenever
an entity is commanded, no off switch: a car through a pedestrian fails."""
import ast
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
