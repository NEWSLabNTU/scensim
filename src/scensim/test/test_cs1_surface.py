"""CS1's testbench (scenarios/projects/k12_commanded) declares the `surface` road knob (scensim
#53; 133, 2026-12-04): dry, and wet as OpenSCENARIO's moist (the user's ruling: a damp film, no
standing water). The testbench is CARLA's, whose wetness is visual only, so both values say
`physics: none`: no run applies wet's friction, on seats or in the batch. Every CS1 scenario's
surface cell is a value the knob declares. The binding comes with the next CS1 search spec, in a
new scenario file: the landed ones stay as they are, since records name their sha256."""
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from scensim import knobs, project

P = Path(__file__).resolve().parents[3] / "scenarios" / "projects" / "k12_commanded"


def _world_knobs():
    return yaml.safe_load((P / "testbench.yaml").read_text())["world"]["knobs"]


def test_the_testbench_declares_surface_dry_and_wet_as_moist():
    s = _world_knobs()["surface"]
    assert s["default"] == "dry"
    assert s["values"]["dry"]["road"] == {"wetness": "dry"}
    assert s["values"]["wet"]["road"] == {"wetness": "moist"}
    assert all(v["physics"] == "none" for v in s["values"].values())


def test_carla_takes_the_declaration():
    assert knobs.problems(_world_knobs(), simulator="carla") == []
    settings = yaml.safe_load((P / "testbench.yaml").read_text())
    assert [f for f in project.check_schema(settings) if "knob" in str(f)] == []


def test_each_surface_resolves_to_a_look_only():
    for v in ("dry", "wet"):
        p = knobs.plan(_world_knobs(), {"surface": v}, "carla")
        assert p["roads"] == {}
        assert p["notes"]["surface"] == "visual only: the friction was not applied"


def test_every_cs1_cell_s_surface_is_a_declared_value():
    values = set(_world_knobs()["surface"]["values"])
    scenarios = sorted((P / "scenarios").glob("cs1_*.xosc"))
    assert scenarios
    for f in scenarios:
        props = {p.get("name"): p.get("value") for p in ET.parse(f).getroot().iter("Property")}
        if "surface" in (props.get("scensim.cell_attributes") or "").split(","):
            assert props["scensim.cell.surface"] in values, f
