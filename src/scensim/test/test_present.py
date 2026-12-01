"""092 K8 gap 3: `scensim.present` on seats (red first).

Where an optional entity's parameter is false, the run's copy of the scenario keeps its
ScenarioObject and drops only its Init Privates, so SSv2 never adds it (removing the object
would be a parse error there; roadmap 092, "K8 gap 3"). Where it is true, the copy is the source
byte for byte. resolved.yaml's `copy` lists the absent entities under `absent`. A sample record's
values reach it as the run's parameters, so a replay is absent as its original was.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scensim_sampler"))

from scensim import layouts as L, present, sampled  # noqa: E402

XOSC = Path(__file__).resolve().parents[2] / "scensim_batch" / "test" / "data" / "present.xosc"


def privates(data, entity):
    root = ET.fromstring(data)
    return root.findall(f"Storyboard/Init/Actions/Private[@entityRef='{entity}']")


def test_p6_present_true_is_the_source_byte_for_byte():
    data, absent = present.resolve(XOSC, {"carol_here": True})
    assert data == XOSC.read_bytes()
    assert absent == []


def test_p6_the_declared_default_applies_without_a_value():
    data, absent = present.resolve(XOSC, {})
    assert data == XOSC.read_bytes() and absent == []


def test_p6_absent_keeps_the_object_and_drops_its_init_privates_only():
    data, absent = present.resolve(XOSC, {"carol_here": False})
    assert absent == ["carol"]
    root = ET.fromstring(data)
    assert [o.get("name") for o in root.findall("Entities/ScenarioObject")] == \
        ["ego", "carol", "dave"]
    assert privates(data, "carol") == []
    assert len(privates(data, "dave")) == 1 and len(privates(data, "ego")) == 1
    # the rest is the source's text: only carol's Init Private is gone
    src = XOSC.read_text()
    start = src.index('<Private entityRef="carol">')
    end = src.index("</Private>", start) + len("</Private>")
    assert data.decode().replace(" ", "").replace("\t", "").replace("\n", "") == \
        (src[:start] + src[end:]).replace(" ", "").replace("\t", "").replace("\n", "")


@pytest.mark.parametrize("value", ["false", "0", False])
def test_p6_a_false_value_in_any_spelling(value):
    _, absent = present.resolve(XOSC, {"carol_here": value})
    assert absent == ["carol"]


def test_p6_a_scenario_without_the_property_is_untouched(tmp_path):
    p = tmp_path / "plain.xosc"
    p.write_text(XOSC.read_text().replace(
        '<Property name="scensim.present" value="$carol_here" />', ""))
    data, absent = present.resolve(p, {"carol_here": False})
    assert data == p.read_bytes() and absent == []


def test_p6_the_runs_copy_records_the_absent(tmp_path):
    copy = L.keep_source(XOSC, tmp_path)
    copy = present.apply(copy, {"carol_here": False})
    assert copy["absent"] == ["carol"]
    assert privates(Path(copy["path"]).read_bytes(), "carol") == []
    assert copy["sha256"] == L.sha256(Path(copy["path"]).read_bytes())


def test_p6_present_leaves_the_runs_copy_as_it_was(tmp_path):
    copy = L.keep_source(XOSC, tmp_path)
    before = dict(copy)
    assert present.apply(copy, {"carol_here": True}) == before


def test_p6_ssv2_runs_the_copy_only_where_one_is_absent(tmp_path):
    copy = L.keep_source(XOSC, tmp_path)
    assert present.for_run(copy, {"carol_here": True}, XOSC) == (copy, XOSC)
    copy2, ran = present.for_run(copy, {"carol_here": False}, XOSC)
    assert ran == Path(copy2["path"]) and copy2["absent"] == ["carol"]


def test_p7_a_records_value_is_the_runs_parameter():
    rec = {"values": {"carol_here": False}, "seeds": {"scenario": 1}}
    _, absent = present.resolve(XOSC, sampled.parameters(rec, XOSC))
    assert absent == ["carol"]
