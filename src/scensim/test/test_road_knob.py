"""The road knob (scensim #53, the user's ruling of 2026-12-04): a knob value `road: {wetness,
friction_scale}` is the scenario's Init RoadCondition for the run. The run writes it into its
own copy of the scenario, which seats run and the batch compiles, so both read one definition
(CS1's "wet": wetness moist, friction_scale 1.0, no water depth). CARLA's wetness is visual
only, so a road value is refused there unless it says `physics: none`. A wetness OpenSCENARIO
does not name is refused by name, with no aliases."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scensim_sampler"))

from scensim import knobs as K  # noqa: E402
from scensim import roads as R  # noqa: E402

WORLD = {"surface": {"values": {"dry": {"road": {"wetness": "dry", "friction_scale": 1.0}},
                                "wet": {"road": {"wetness": "moist", "friction_scale": 1.0}}},
                     "default": "dry"}}

SCEN = """<?xml version="1.0"?><OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-12-04T00:00:00" author="t" description="t">
    <Properties><Property name="scensim.knob.surface" value="param:surface"/></Properties>
  </FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="surface" parameterType="string" value="dry"/>
  </ParameterDeclarations><Entities/>
  <Storyboard><Init><Actions/></Init></Storyboard></OpenSCENARIO>"""


def test_a_road_value_is_a_declared_knob_kind():
    assert K.problems(WORLD) == []


def test_an_unknown_wetness_is_refused_by_name_with_no_alias():
    for bad in ("wet", "damp", "Moist", "puddles"):
        world = {"surface": {"values": {"x": {"road": {"wetness": bad}}}}}
        msgs = [m for _, m in K.problems(world)]
        assert any(repr(bad) in m and "moist" in m and "wetWithPuddles" in m for m in msgs), msgs


def test_a_friction_scale_is_a_positive_number():
    for bad in (0, -0.5, "1.0", True):
        world = {"surface": {"values": {"x": {"road": {"wetness": "dry", "friction_scale": bad}}}}}
        assert any("friction_scale" in w for w, _ in K.problems(world)), bad
    world = {"surface": {"values": {"x": {"road": {"wetness": "dry", "depth": 0.01}}}}}
    assert any("depth" in m for _, m in K.problems(world))


def test_carla_refuses_a_road_unless_it_is_a_look_only():
    with pytest.raises(K.KnobError, match="CARLA.*wetness is visual only"):
        K.plan(WORLD, {"surface": "wet"}, "carla")
    look = {"surface": {"values": {"wet": {"road": {"wetness": "moist"}, "physics": "none"}}}}
    p = K.plan(look, {"surface": "wet"}, "carla")
    assert p["notes"] == {"surface": "visual only: the friction was not applied"}
    assert p["roads"] == {}


def test_isaac_and_the_batch_take_the_road():
    p = K.plan(WORLD, {"surface": "wet"}, "isaac")
    assert p["roads"] == {"surface": {"wetness": "moist", "friction_scale": 1.0}}


def test_the_run_writes_it_as_the_init_road_condition(tmp_path):
    src = tmp_path / "s.xosc"
    src.write_text(SCEN)
    runs = R.for_run(src, {"surface": "wet"}, WORLD)
    assert runs == [{"knob": "surface", "value": "wet",
                     "road": {"wetness": "moist", "friction_scale": 1.0}}]
    root = ET.parse(src).getroot()
    R.write(root, runs)
    rc = root.find(R.INIT_ROAD)
    assert rc.get("wetness") == "moist" and float(rc.get("frictionScaleFactor")) == 1.0
    assert rc.find("Properties") is None   # no water depth, no zone: the ruling's "wet"


def test_the_friction_scale_defaults_to_one():
    world = {"surface": {"values": {"wet": {"road": {"wetness": "moist"}}}}}
    assert K.plan(world, {"surface": "wet"}, "isaac")["roads"]["surface"] == {
        "wetness": "moist", "friction_scale": 1.0}


def test_a_scenario_with_its_own_road_condition_and_a_road_knob_is_two_writers(tmp_path):
    src = tmp_path / "s.xosc"
    src.write_text(SCEN.replace(
        "<Init><Actions/>",
        '<Init><Actions><GlobalAction><EnvironmentAction><Environment name="e">'
        '<RoadCondition frictionScaleFactor="1.0" wetness="dry"/></Environment>'
        "</EnvironmentAction></GlobalAction></Actions>"))
    with pytest.raises(R.RoadError, match="two writers"):
        R.for_run(src, {"surface": "wet"}, WORLD)


def test_a_seats_copy_compiles_to_the_same_road(tmp_path):
    """The batch compiling a seats run's copy (its Init RoadCondition written by the knob) and
    the batch compiling the source with the knob's value read one condition."""
    src = tmp_path / "s.xosc"
    src.write_text(SCEN)
    runs = R.for_run(src, {"surface": "wet"}, WORLD)
    root = ET.parse(src).getroot()
    R.write(root, runs)
    copy = tmp_path / "copy.xosc"
    copy.write_bytes(ET.tostring(root))
    assert R.for_run(copy, {"surface": "wet"}, WORLD) == []   # already written: nothing to add
    assert R.init_road(copy) == ("moist", 1.0)
    assert R.init_road(src) is None


def test_the_testbench_reference_documents_the_road_knob():
    doc = (Path(__file__).resolve().parents[3] / "docs" / "reference" /
           "project-file.md").read_text()   # "The testbench file"
    assert "road:" in doc and "wetness" in doc and "physics: none" in doc


def test_the_runs_copy_holds_the_knobs_road(tmp_path):
    """Seats: the run's copy (scensim.layouts.write_copy) holds the road, and says so."""
    from scensim import layouts as L
    src = tmp_path / "s.xosc"
    src.write_text(SCEN)
    runs = R.for_run(src, {"surface": "wet"}, WORLD)
    copy = L.write_copy(src, [], tmp_path, roads=runs)
    assert R.init_road(Path(copy["path"])) == ("moist", 1.0)
    assert copy["roads"] == [{"knob": "surface", "value": "wet",
                              "road": {"wetness": "moist", "friction_scale": 1.0}}]
