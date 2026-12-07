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


# --- scensim #196 R2: an actuator fault's value through the port ----------------------------

class ValuedAutoware(FakeAutoware):
    sensor_faults_offered = True

    def __init__(self, clock):
        super().__init__(clock)
        self.asked = []

    def sensor_fault(self, fault_id, kind, sensor, duration_s, value=None):
        self.asked.append((fault_id, kind, sensor, duration_s, value))
        return {"applied": True, "reason": "", "onset_sim_ns": 1, "end_sim_ns": 2}


def test_the_value_goes_to_the_port():
    port = ValuedAutoware(Clock())
    a = agent_with(port)
    a.on_sensor_fault("r1-f2", "brake_loss", "brake", 2.0, value=0.3)
    a.on_sensor_fault("r1-f3", "steer_stuck", "steering", 1.0)
    assert port.asked == [("r1-f2", "brake_loss", "brake", 2.0, 0.3),
                          ("r1-f3", "steer_stuck", "steering", 1.0, None)]


def test_the_ports_done_record_keeps_value_and_approximation():
    port = ValuedAutoware(Clock())
    a = agent_with(port)
    port.on_sensor_fault_done("r1-f2", "brake", 40, value=0.3,
                              approximation="brake x remaining")
    assert a.state_message()["sensor_faults_done"] == [
        {"id": "r1-f2", "sensor": "brake", "affected": 40, "value": 0.3,
         "approximation": "brake x remaining"}]


def _ros_port():
    pytest.importorskip("rclpy")
    pytest.importorskip("autoware_adapi_v1_msgs")
    pytest.importorskip("sim_vehicle_interfaces")
    from scensim_agent.adapters import autoware_ros as R
    port = R.AutowarePort.__new__(R.AutowarePort)
    port.calls, port.done = [], []

    def call(name, request, timeout=None):
        port.calls.append((name, request))
        return None, "no service"
    port._call = call
    port.on_sensor_fault_done = lambda *a, **k: port.done.append((a, k))
    return R, port


def test_the_ros_request_carries_the_value_nan_for_none():
    import math
    _, port = _ros_port()
    port.sensor_fault("r1-f2", "brake_loss", "brake.front", 2.0, value=0.3)
    port.sensor_fault("r1-f3", "steer_stuck", "steering", 1.0, value=None)
    port.sensor_fault("r1-f4", "sensor_dropout", "top", 1.5)
    (n1, r1), (_, r2), (_, r3) = port.calls
    assert n1 == "sensor_fault" and (r1.kind, r1.sensor, r1.value) == ("brake_loss",
                                                                       "brake.front", 0.3)
    assert math.isnan(r2.value) and math.isnan(r3.value)


def test_the_ros_done_record_keeps_value_and_approximation_where_it_has_them():
    from types import SimpleNamespace as NS
    _, port = _ros_port()
    port._on_fault_done(NS(data='{"id": "a", "sensor": "brake", "affected": 40, '
                                '"kind": "brake_loss", "value": 0.3, '
                                '"approximation": "brake x remaining"}'))
    port._on_fault_done(NS(data='{"id": "b", "sensor": "top", "affected": 30}'))
    assert port.done == [(("a", "brake", 40), {"value": 0.3,
                                               "approximation": "brake x remaining"}),
                         (("b", "top", 30), {})]
