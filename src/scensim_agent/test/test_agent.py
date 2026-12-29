"""scensim_agent.Agent and the client's command dispatch, without sockets."""

import json
import logging

import pytest

import scensim_agent
from scensim_agent import protocol as P
from scensim_agent.client import Client

POSE = {"x": 1.0, "y": 2.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}


class Minimal(scensim_agent.Agent):
    def on_goal(self, goal, waypoints):
        self.goal = goal

    def on_stop(self):
        self.stopped = True

    def on_speed_limit(self, mps):
        self.limit = mps


class Full(Minimal):
    def __init__(self, config=None):
        super().__init__(config)
        self.calls = []

    def on_reset(self, ep):
        self.calls.append(("reset", ep))

    def on_goal(self, goal, waypoints, allow_goal_modification=False):
        self.calls.append(("goal", goal, waypoints, allow_goal_modification))
        self.report(P.DRIVING)

    def on_episode_end(self, ep, result):
        self.calls.append(("end", ep, result))

    def on_restart(self):
        raise scensim_agent.Failed("cannot restart")


def client(agent):
    c = Client(agent, "127.0.0.1", 1)  # never connected: execute() needs no socket
    return c


def test_capabilities_follow_the_overridden_hooks():
    assert scensim_agent.Agent().capabilities() == list(P.REQUIRED_COMMANDS)
    caps = Full().capabilities()
    assert P.RESET in caps and P.RESTART in caps and P.COOPERATE not in caps


def test_a_hook_not_overridden_is_unsupported():
    c = client(Minimal())
    assert c.execute(P.RESET, {"pose": POSE})[0] == P.UNSUPPORTED
    assert c.execute(P.COOPERATE, {"module": "X", "command": "ACTIVATE"})[0] == P.UNSUPPORTED


def test_teleported_without_reset_is_an_event():
    a = Minimal()
    assert client(a).execute(P.TELEPORTED, {"pose": POSE}) == (P.OK, "nothing to do")
    assert a.phase == P.IDLE


def test_teleported_with_reset_runs_it_with_the_pose():
    a = Full()
    assert client(a).execute(P.TELEPORTED, {"pose": POSE})[0] == P.OK
    ((kind, ep),) = a.calls
    assert kind == "reset" and ep.pose == POSE and ep.episode == ""


def test_reset_carries_the_episode_and_leaves_idle():
    a = Full()
    a.report(P.DRIVING)
    status, _ = client(a).execute(P.RESET, {"episode": "e1", "scenario": "s", "map": "Town01",
                                            "pose": POSE, "parameters": {"v": 3}})
    assert status == P.OK and a.phase == P.IDLE
    ep = a.calls[0][1]
    assert (ep.episode, ep.scenario, ep.map, ep.parameters) == ("e1", "s", "Town01", {"v": 3})
    assert a.episode is ep


def test_default_phases_unless_the_hook_reported():
    a = Minimal()
    c = client(a)
    c.execute(P.SET_GOAL, {"goal": POSE})
    assert a.phase == P.PLANNING
    c.execute(P.STOP, {})
    assert a.phase == P.STOPPED
    c.execute(P.CLEAR_GOAL, {})  # defaults to on_stop, then IDLE
    assert a.phase == P.IDLE
    f = Full()
    client(f).execute(P.SET_GOAL, {"goal": POSE})
    assert f.phase == P.DRIVING  # the hook's own report wins


def test_goal_options_reach_hooks_that_accept_them():
    a, m = Full(), Minimal()
    args = {"goal": POSE, "waypoints": [POSE], "allow_goal_modification": True,
            "segments": [{"id": 1}]}
    assert client(a).execute(P.SET_GOAL, args)[0] == P.OK
    assert a.calls[0] == ("goal", POSE, [POSE], True)
    assert client(m).execute(P.SET_GOAL, args)[0] == P.OK  # extras dropped, no TypeError


def test_failed_and_exceptions_become_failed_replies():
    a = Full()
    assert client(a).execute(P.RESTART, {}) == (P.FAILED, "cannot restart")

    class Buggy(Minimal):
        def on_stop(self):
            raise KeyError("x")

    status, text = client(Buggy()).execute(P.STOP, {})
    assert status == P.FAILED and "KeyError" in text


def test_a_repeated_goal_is_answered_from_memory():
    a = Full()
    c = client(a)
    c.execute(P.SET_GOAL, {"goal": POSE})
    assert c.execute(P.SET_GOAL, {"goal": POSE}) == (P.OK, "already done")
    assert len(a.calls) == 1
    c.execute(P.SET_GOAL, {"goal": {**POSE, "x": 9.0}})
    assert len(a.calls) == 2


def test_episode_end_is_optional_and_gets_the_current_episode():
    assert client(Minimal()).execute(P.EPISODE_END, {"result": {"passed": True}})[0] == P.OK
    a = Full()
    c = client(a)
    c.execute(P.RESET, {"episode": "e7", "pose": POSE})
    c.execute(P.EPISODE_END, {"episode": "e7", "result": {"passed": False}})
    kind, ep, result = a.calls[-1]
    assert kind == "end" and ep.episode == "e7" and result == {"passed": False}


def test_report_validates_and_clears_fault_details():
    a = Minimal()
    with pytest.raises(ValueError):
        a.report("FLYING")
    a.report(fault=P.MINIMAL_RISK_MANEUVER, fault_behavior="EMERGENCY_STOP",
             fault_progress=P.OPERATING)
    assert a.state_message()["fault_behavior"] == "EMERGENCY_STOP"
    a.report(fault=P.FAULT_NONE)
    message = a.state_message()
    assert "fault_behavior" not in message and "fault_progress" not in message
    P.validate(message)


def test_parse_relay():
    assert scensim_agent.parse_relay("tcp://h:6000") == ("h", 6000)
    assert scensim_agent.parse_relay("h") == ("h", 5560)
    with pytest.raises(ValueError):
        scensim_agent.parse_relay("udp://h:1")


def test_a_command_pilots_arguments_reach_the_agent(tmp_path):
    # what scensim's command pilot appends (scensim_launch pilots/command.launch.py)
    argv = ["--relay", "tcp://localhost:5565", "--entity", "cut_in", "--seed", "1002",
            "--run-dir", str(tmp_path)]
    args, config = scensim_agent.parse_args(Minimal, argv)
    assert args.relay == "tcp://localhost:5565"
    agent = Minimal(config)
    assert (agent.entity, agent.seed, agent.run_dir) == ("cut_in", 1002, str(tmp_path))


def test_every_config_is_merged_in_order(tmp_path):
    """scensim #386: a command pilot with a vehicle side gets the user's --config (from its run
    words) and then the launch's own (command-<entity>.json, appended after the contract). Both
    reach the agent; on a key both name, the later file wins."""
    user = tmp_path / "replay.pilot.json"
    user.write_text(json.dumps({"commands": "commands/town01_wet_agree.json", "hold_accel": -2.0,
                                "use_sim_time": False}))
    launch = tmp_path / "command-ego.json"
    launch.write_text(json.dumps({"map_path": "/maps/Town01", "sim": "isaac",
                                  "vehicle": "tesla_model3", "use_sim_time": True}))
    # as command.launch.py builds it: the user's words, the contract, then the launch's --config
    argv = ["--config", str(user), "--relay", "tcp://localhost:5560", "--entity", "ego",
            "--seed", "1", "--run-dir", str(tmp_path), "--config", str(launch)]
    _, config = scensim_agent.parse_args(Minimal, argv)
    assert config == {"commands": "commands/town01_wet_agree.json", "hold_accel": -2.0,
                      "map_path": "/maps/Town01", "sim": "isaac", "vehicle": "tesla_model3",
                      "use_sim_time": True, "entity": "ego", "seed": 1, "run_dir": str(tmp_path)}


@pytest.fixture
def agent_warnings():
    """The scensim_agent logger's WARNs, read with a handler of its own: launch_testing's logger
    class, when installed, does not propagate to pytest's capture."""
    lines, logger = _Lines(), logging.getLogger("scensim_agent")
    lines.setLevel(logging.WARNING)
    logger.addHandler(lines)
    try:
        yield lines.lines
    finally:
        logger.removeHandler(lines)


def test_a_key_a_later_config_replaces_is_warned(tmp_path, agent_warnings):
    """scensim #386: the launch's config comes last and wins, so a key the user's config also
    names is replaced; the agent says so, naming the key and both files."""
    user = tmp_path / "replay.pilot.json"
    user.write_text(json.dumps({"commands": "c.json", "use_sim_time": False, "sim": "carla"}))
    launch = tmp_path / "command-ego.json"
    launch.write_text(json.dumps({"use_sim_time": True, "sim": "isaac", "map_path": "/m"}))
    _, config = scensim_agent.parse_args(Minimal, ["--config", str(user), "--config", str(launch)])
    assert (config["use_sim_time"], config["sim"], config["commands"]) == (True, "isaac", "c.json")
    warned = agent_warnings
    assert len(warned) == 2
    for key in ("sim", "use_sim_time"):
        (line,) = [w for w in warned if f"'{key}'" in w]
        assert str(user) in line and str(launch) in line


def test_configs_that_share_no_key_warn_nothing(tmp_path, agent_warnings):
    a, b = tmp_path / "a.json", tmp_path / "b.json"
    a.write_text(json.dumps({"x": 1}))
    b.write_text(json.dumps({"y": 2}))
    scensim_agent.parse_args(Minimal, ["--config", str(a), "--config", str(b)])
    assert agent_warnings == []


def test_one_config_is_read_as_before(tmp_path):
    only = tmp_path / "agent.json"
    only.write_text(json.dumps({"speed": 3.0}))
    _, config = scensim_agent.parse_args(Minimal, ["--config", str(only)])
    assert config == {"speed": 3.0}


def test_seed_and_run_dir_are_optional():
    _, config = scensim_agent.parse_args(Minimal, [])
    agent = Minimal(config)
    assert (agent.entity, agent.seed, agent.run_dir) == ("ego", None, None)


def test_a_bad_seed_is_a_usage_error():
    with pytest.raises(SystemExit):
        scensim_agent.parse_args(Minimal, ["--seed", "soon"])



DBL_MAX = 1.7976931348623157e308  # what SSv2 sends for a controller without maxSpeed


class _Lines(logging.Handler):
    def __init__(self):
        super().__init__()
        self.lines = []

    def emit(self, record):
        self.lines.append(record.getMessage())


@pytest.mark.parametrize("sent, limit", [
    (7.0, 7.0), (0.0, 0.0), (None, None),
    # scensim #323: SSv2 sends DBL_MAX for a controller without maxSpeed; as a number it is a
    # limit nothing reaches, so it, and anything not finite, is no limit
    (DBL_MAX, None), (float("inf"), None), (float("nan"), None)])
def test_a_speed_limit_of_dbl_max_or_not_finite_is_no_limit(sent, limit):
    a, lines = Minimal(), _Lines()
    log = logging.Logger("test_agent")  # its own: launch_testing's logger class does not propagate
    log.addHandler(lines)
    assert Client(a, "127.0.0.1", 1, logger=log).execute(
        P.SET_SPEED_LIMIT, {"mps": sent})[0] == P.OK
    assert a.limit == limit
    # the value received is logged as it came, beside the limit the agent took
    assert (f"set_speed_limit {sent!r} received: limit "
            + ("none" if limit is None else repr(limit))) in lines.lines
