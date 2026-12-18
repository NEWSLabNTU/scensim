"""T9 claim C's testbench (scenarios/projects/cs1_town01_simple; 139's predictions-c-v2, the
user's ruling of 2026-12-18): k12_commanded with one change, the ego. k12_commanded's ego is
CARLA's BasicAgent, which drives on CARLA's true state (debug only, issue 229); here it is the
simple pilot on its own localisation, so the testbench is an evaluation one. Everything else
is k12_commanded's, and the scenario is its file byte for byte (records name its sha256)."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
PROJECTS = ROOT / "scenarios" / "projects"
NEW = PROJECTS / "cs1_town01_simple"
OLD = PROJECTS / "k12_commanded"
SIMPLE_EGO = {"kind": "simple", "vehicle": "tesla_model3", "inputs": ["map", "sensors"]}


def _tb(project):
    return yaml.safe_load((project / "testbench.yaml").read_text())


def test_the_scenario_and_lock_are_k12_commandeds():
    rel = Path("scenarios") / "cs1_town01.xosc"
    assert (NEW / rel).read_bytes() == (OLD / rel).read_bytes()
    assert (NEW / "scensim.lock").read_bytes() == (OLD / "scensim.lock").read_bytes()


def test_only_the_ego_and_the_purpose_differ():
    new, old = _tb(NEW), _tb(OLD)
    assert old["pilots"]["ego"]["kind"] == "carla_basic"
    assert old["purpose"] == "debug"
    assert new["pilots"] == {"ego": SIMPLE_EGO}
    assert new["purpose"] == "evaluation"
    rest = {k: v for k, v in new.items() if k not in ("pilots", "purpose")}
    assert rest == {k: v for k, v in old.items() if k not in ("pilots", "purpose")}


def test_the_ego_does_not_drive_on_the_true_state():
    ego = _tb(NEW)["pilots"]["ego"]
    # pose_source defaults to sensors; truth_debug would make every run a debug run
    assert "args" not in ego and "truth_debug" not in str(ego)


def test_the_lockstep_suite_is_k12_commandeds():
    new = yaml.safe_load((NEW / "suites" / "lockstep.yaml").read_text())
    old = yaml.safe_load((OLD / "suites" / "lockstep.yaml").read_text())
    assert new == old
