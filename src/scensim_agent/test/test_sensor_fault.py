"""scensim #198, plan task R2: the agent protocol's `sensor_fault` command (optional, a
capability) and the `sensor_faults_done` the agent reports in its state."""
import json

import pytest

import scensim_agent
from scensim_agent import protocol as P
from scensim_agent.client import Client

ARGS = {"id": "r1-f1", "kind": "sensor_dropout", "sensor": "top", "duration_s": 1.5}


class Plain(scensim_agent.Agent):
    def on_goal(self, goal, waypoints):
        pass

    def on_stop(self):
        pass

    def on_speed_limit(self, mps):
        pass


class Faulting(Plain):
    def __init__(self, answer):
        super().__init__()
        self.answer, self.calls = answer, []

    def on_sensor_fault(self, fault_id, kind, sensor, duration_s):
        self.calls.append((fault_id, kind, sensor, duration_s))
        return self.answer


def test_sensor_fault_is_an_optional_command_with_checked_args():
    assert P.SENSOR_FAULT in P.OPTIONAL_COMMANDS and P.SENSOR_FAULT not in P.REQUIRED_COMMANDS
    P.validate(P.command_for(1, "ego", P.SENSOR_FAULT, **ARGS))
    for bad in ({**ARGS, "duration_s": 0}, {**ARGS, "duration_s": "1"},
                {k: v for k, v in ARGS.items() if k != "sensor"}, {**ARGS, "id": 3}):
        with pytest.raises(P.ProtocolError):
            P.validate(P.command_for(1, "ego", P.SENSOR_FAULT, **bad))


def test_overriding_the_hook_offers_the_capability():
    assert P.SENSOR_FAULT not in Plain().capabilities()
    assert P.SENSOR_FAULT in Faulting({}).capabilities()


def test_an_applied_fault_answers_ok_with_its_window():
    a = Faulting({"applied": True, "reason": "", "onset_sim_ns": 10, "end_sim_ns": 20})
    status, text = Client(a, "127.0.0.1", 1).execute(P.SENSOR_FAULT, ARGS)
    assert status == P.OK and json.loads(text) == {"onset_sim_ns": 10, "end_sim_ns": 20}
    assert a.calls == [("r1-f1", "sensor_dropout", "top", 1.5)]


def test_a_refused_fault_answers_failed_with_the_reason():
    a = Faulting({"applied": False, "reason": "no sensor 'lidar_top'", "onset_sim_ns": 0,
                  "end_sim_ns": 0})
    status, text = Client(a, "127.0.0.1", 1).execute(P.SENSOR_FAULT, ARGS)
    assert (status, text) == (P.FAILED, "no sensor 'lidar_top'")


def test_an_agent_without_the_hook_answers_unsupported():
    status, _ = Client(Plain(), "127.0.0.1", 1).execute(P.SENSOR_FAULT, ARGS)
    assert status == P.UNSUPPORTED


def test_an_ended_fault_rides_in_the_state():
    a = Faulting({})
    a.sensor_fault_done("r1-f1", "top", 30)
    st = a.state_message()
    P.validate(st)
    assert st["sensor_faults_done"] == [{"id": "r1-f1", "sensor": "top", "affected": 30}]
    with pytest.raises(P.ProtocolError):
        P.validate({**st, "sensor_faults_done": [{"id": "x"}]})
