"""multi_pilot's cut_in pilot on the car's own sensors (scensim issue 230).

cut_in drives as the simple pilot does (its pose from the GNSS fix, the receiver's heading and
the velocity report) and reads no simulator truth. It holds the goal the scenario gives it until
the ego is within its trigger distance. The ego's position is the pose the ego's own agent
reports through the relay (Autoware's localisation), as a V2V message would carry it, never
SSv2's entity status or CARLA's."""
import importlib.util
from pathlib import Path

import pytest

from scensim_agent import Episode
from scensim_agent.adapters.simple_pilot import SimplePilotAgent
from scensim_agent.check import run_check

CUT_IN = (Path(__file__).resolve().parents[2] / "scensim_examples" / "projects" / "multi_pilot"
          / "pilots" / "cut_in.py")


def _module():
    spec = importlib.util.spec_from_file_location("cut_in_example", CUT_IN)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def pose(x, y, yaw=0.0):
    import math
    return {"x": x, "y": y, "z": 0.0, "qx": 0.0, "qy": 0.0,
            "qz": math.sin(yaw / 2), "qw": math.cos(yaw / 2)}


class FakeRelay:
    """The relay's query of the ego: `reported` is the pose the ego's agent sent (its
    localisation). `truth` is where the simulator has the ego (SSv2's entity status, CARLA's
    actor), which the relay never gives out; it is here so the test can show cut_in never uses
    it."""

    def __init__(self, reported, truth):
        self.reported, self.truth, self.asked = reported, truth, []

    def query(self, entity):
        self.asked.append(entity)
        return {"registered": True, "state": {"phase": "driving", "pose": self.reported}}


def test_cut_in_reads_no_simulator_truth():
    src = CUT_IN.read_text()
    for word in ("import carla", "carla_basic", "CarlaBasicAgent", "get_transform",
                 "get_location", "get_actors", "ground_truth", "truth_debug"):
        assert word not in src, word
    assert issubclass(_module().CutIn, SimplePilotAgent)


def test_cut_in_passes_check_with_the_fake_world():
    report = run_check(_module().CutIn, {"world": "fake"}, 10.0)
    assert report.passed, report.text()


@pytest.mark.parametrize("reported,truth,goes", [
    ((20.0, 0.0), (100.0, 0.0), True),    # the ego says it is close: go, whatever the truth
    ((100.0, 0.0), (20.0, 0.0), False),   # the ego says it is far: hold, whatever the truth
])
def test_cut_in_triggers_on_the_egos_reported_pose_not_its_truth(tmp_path, reported, truth,
                                                                   goes):
    m = _module()
    agent = m.CutIn({"world": "fake", "fake_realtime": False, "trigger_m": 40.0,
                     "entity": "cut_in", "run_dir": str(tmp_path)})
    relay = FakeRelay(pose(*reported), pose(*truth))
    agent.ego_source = relay
    try:
        agent.world.advance(0.05)
        agent.on_reset(Episode(pose=pose(0.0, 0.0)))
        agent.on_goal(pose(60.0, 0.0), [])
        assert agent.pending is not None and agent.mode == "hold"
        for _ in range(20):
            agent.world.advance(0.05)
        assert relay.asked and set(relay.asked) == {"ego"}
        assert (agent.pending is None) is goes
        assert (agent.mode == "drive") is goes
        import json
        log = json.loads((tmp_path / "logs" / "pilot-cut_in" / "cut_in.json").read_text())
        assert log["triggered"] is goes
        if goes:
            assert "reported" in log["why"] and "20.0 m" in log["why"]
    finally:
        agent.close()


def test_cut_in_holds_while_the_ego_has_reported_no_pose(tmp_path):
    m = _module()
    agent = m.CutIn({"world": "fake", "fake_realtime": False, "trigger_m": 40.0,
                     "entity": "cut_in"})
    agent.ego_source = FakeRelay(None, pose(5.0, 0.0))
    try:
        agent.world.advance(0.05)
        agent.on_reset(Episode(pose=pose(0.0, 0.0)))
        agent.on_goal(pose(60.0, 0.0), [])
        for _ in range(20):
            agent.world.advance(0.05)
        assert agent.pending is not None and agent.mode == "hold"
    finally:
        agent.close()


def test_cut_in_refuses_to_follow_itself():
    with pytest.raises(ValueError, match="ego_entity"):
        _module().CutIn({"world": "fake", "fake_realtime": False, "entity": "cut_in",
                         "ego_entity": "cut_in"})
