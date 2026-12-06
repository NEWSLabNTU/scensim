"""scensim #198, plan task R4: the Autoware vehicle agent forwards a sensor fault to its
vehicle side's fault service (through its port) and reports an ended one."""
import pytest

from scensim_agent import Failed
from scensim_agent import protocol as P
from scensim_agent.adapters import autoware as C
from fake_autoware import Clock, FakeAutoware


class FaultyAutoware(FakeAutoware):
    sensor_faults_offered = True

    def __init__(self, clock, answer):
        super().__init__(clock)
        self.answer, self.asked = answer, []

    def sensor_fault(self, fault_id, kind, sensor, duration_s):
        self.asked.append((fault_id, kind, sensor, duration_s))
        return self.answer


def agent_with(port):
    clock = Clock()
    return C.AutowareAgent({}, port=port, clock=clock, sleep=clock.sleep)


def test_a_fault_goes_to_the_port_and_its_window_comes_back():
    port = FaultyAutoware(Clock(), {"applied": True, "reason": "", "onset_sim_ns": 1,
                                    "end_sim_ns": 2})
    a = agent_with(port)
    assert P.SENSOR_FAULT in a.capabilities()
    assert a.on_sensor_fault("r1-f1", "sensor_dropout", "top", 1.5)["onset_sim_ns"] == 1
    assert port.asked == [("r1-f1", "sensor_dropout", "top", 1.5)]


def test_the_port_reports_an_ended_fault_into_the_agents_state():
    port = FaultyAutoware(Clock(), {})
    a = agent_with(port)
    port.on_sensor_fault_done("r1-f1", "top", 30)
    assert a.state_message()["sensor_faults_done"] == [{"id": "r1-f1", "sensor": "top",
                                                         "affected": 30}]


def test_without_a_fault_service_there_is_no_capability():
    a = agent_with(FakeAutoware(Clock()))
    assert P.SENSOR_FAULT not in a.capabilities()
    with pytest.raises((Failed, NotImplementedError)):
        a.on_sensor_fault("r1-f1", "sensor_dropout", "top", 1.5)
