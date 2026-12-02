"""Testing framework T9's acceptance project (scenarios/projects/t9_acceptance; plan task 9,
step 6; 133, 2026-12-02): the simple pilot on town01_ego_drive's route, its speed drawn from an
acceptance base -- declared, not naturalistic, so no rate under it is a real-world rate.

Expectations are the decisions, not draws: the route is town01_ego_drive.xosc's (the same
start, heading and goal; that file stays untouched, since landed records name its hash); the
ego's maxSpeed is the drawn ego_max_speed (it reaches the simple pilot as SSv2's velocity
limit); every draw lies in the base's declared range."""
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from scensim import sampled

ROOT = Path(__file__).resolve().parents[3]
PROJECT = ROOT / "scenarios" / "projects" / "t9_acceptance"
SCENARIO = PROJECT / "scenarios" / "town01_ego_drive_acceptance.xosc"
DIST = "scenarios/town01_ego_drive_acceptance_dist.xosc"
MODEL = PROJECT / "scenarios" / "models" / "acceptance_speed.yaml"
ORIGINAL = ROOT / "src" / "scensim_examples" / "scenarios" / "basic" / "town01_ego_drive.xosc"
RANGE = (5.0, 9.0)   # the base's declared truncation, m/s


def _positions(path):
    t = ET.parse(path)
    return [dict(p.attrib) for p in t.iter("WorldPosition")]


def test_the_base_says_it_is_an_acceptance_base():
    doc = yaml.safe_load(MODEL.read_text())
    assert "acceptance base" in doc["header"]["dataset"].lower()
    assert "not naturalistic" in doc["header"]["dataset"].lower()
    assert "ACCEPTANCE BASE, DECLARED, NOT NATURALISTIC" in MODEL.read_text()
    assert [v["name"] for v in doc["variables"]] == ["ego_max_speed"]


def test_the_route_is_town01_ego_drives():
    assert _positions(SCENARIO) == _positions(ORIGINAL)


def test_the_ego_max_speed_is_the_drawn_one():
    t = ET.parse(SCENARIO)
    decl = {p.get("name"): p.get("value") for p in t.iter("ParameterDeclaration")}
    assert "ego_max_speed" in decl
    ego = [o for o in t.iter("ScenarioObject") if o.get("name") == "ego"][0]
    max_speed = [a.get("value") for a in ego.iter("ParameterAssignment")
                 if a.get("parameterRef") == "maxSpeed"]
    assert max_speed == ["$ego_max_speed"]
    # no other actor: nothing enters the simple pilot's path
    assert [o.get("name") for o in t.iter("ScenarioObject")] == ["ego"]


def test_draws_lie_in_the_declared_range():
    resolve = (lambda s: Path(s) if Path(s).is_absolute() else PROJECT / s)
    recs = sampled.draw({"distribution": DIST, "n": 200, "seed": 7}, resolve, "t9")
    assert len(recs) == 200
    speeds = []
    for record, scenario in recs:
        params = sampled.parameters(record, Path(scenario))
        speeds.append(float(params["ego_max_speed"]))
    assert all(RANGE[0] <= v <= RANGE[1] for v in speeds)
    assert len(set(speeds)) > 100   # drawn, not one value
