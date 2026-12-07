"""scensim #198, plan task R3: the relay forwards a commander's `sensor_fault` to the entity's
agent and keeps a ledger of every fault, refused ones included, which a query returns."""
import json

from scensim_agent import protocol as P

from test_server import FakeAgent, FakeCommander, server, wait_until  # noqa: F401

ARGS = {"id": "r1-f1", "kind": "sensor_dropout", "sensor": "top", "duration_s": 1.5}
CAPS = P.REQUIRED_COMMANDS + (P.SENSOR_FAULT,)


def ledger(commander, entity, rid):
    commander.send(P.query(rid, entity))
    return commander.recv().get("sensor_faults")


def test_an_applied_fault_is_forwarded_and_kept(server):  # noqa: F811
    agent = FakeAgent(server.port, entity="ego", capabilities=CAPS)
    commander = FakeCommander(server.port)
    commander.send(P.command_for(1, "ego", P.SENSOR_FAULT, timeout=5.0, **ARGS))
    command = agent.recv()
    assert command["command"] == P.SENSOR_FAULT and command["args"] == ARGS
    agent.send(P.reply(command["id"], P.OK, json.dumps({"onset_sim_ns": 10,
                                                        "end_sim_ns": 20})))
    assert commander.recv()["status"] == P.OK
    assert ledger(commander, "ego", 2) == [{**ARGS, "status": "applied", "reason": "",
                                            "onset_sim_ns": 10, "end_sim_ns": 20}]
    # the agent reports it ended: the ledger completes the entry
    agent.send({**P.state(P.DRIVING), "sensor_faults_done": [{"id": "r1-f1", "sensor": "top",
                                                              "affected": 30}]})
    assert wait_until(lambda: (ledger(commander, "ego", 3) or [{}])[0].get("affected") == 30)
    agent.close()
    commander.close()


def test_refused_faults_are_kept_with_their_reason(server):  # noqa: F811
    commander = FakeCommander(server.port)
    commander.send(P.command_for(1, "ego", P.SENSOR_FAULT, timeout=1.0, **ARGS))
    assert commander.recv()["status"] == P.FAILED
    plain = FakeAgent(server.port, entity="ego")      # no sensor_fault capability
    commander.send(P.command_for(2, "ego", P.SENSOR_FAULT, timeout=1.0,
                                 **{**ARGS, "id": "r1-f2"}))
    assert commander.recv()["status"] == P.UNSUPPORTED
    plain.close()
    agent = FakeAgent(server.port, entity="ego", capabilities=CAPS)
    commander.send(P.command_for(3, "ego", P.SENSOR_FAULT, timeout=5.0,
                                 **{**ARGS, "id": "r1-f3", "sensor": "lidar_top"}))
    command = agent.recv()
    agent.send(P.reply(command["id"], P.FAILED, "no sensor 'lidar_top'"))
    assert commander.recv()["status"] == P.FAILED
    got = {e["id"]: e for e in ledger(commander, "ego", 4)}
    assert got["r1-f1"]["status"] == "refused" and "no agent" in got["r1-f1"]["reason"]
    assert got["r1-f2"]["status"] == "refused" and "sensor_fault" in got["r1-f2"]["reason"]
    assert got["r1-f3"]["reason"] == "no sensor 'lidar_top'"
    agent.close()
    commander.close()


# --- scensim #196 R2: an actuator fault's value, and its done record's -----------------------

ACT = {"id": "r1-f4", "kind": "brake_loss", "sensor": "brake", "duration_s": 2.0, "value": 0.3}


def test_an_actuator_faults_value_is_forwarded_and_kept(server):  # noqa: F811
    agent = FakeAgent(server.port, entity="ego", capabilities=CAPS)
    commander = FakeCommander(server.port)
    commander.send(P.command_for(1, "ego", P.SENSOR_FAULT, timeout=5.0, **ACT))
    command = agent.recv()
    assert command["args"] == ACT
    agent.send(P.reply(command["id"], P.OK, json.dumps({"onset_sim_ns": 10,
                                                        "end_sim_ns": 20})))
    assert commander.recv()["status"] == P.OK
    assert ledger(commander, "ego", 2) == [{**ACT, "status": "applied", "reason": "",
                                            "onset_sim_ns": 10, "end_sim_ns": 20}]
    # the vehicle side's record: the value it ran with and what it did in the fault's place
    agent.send({**P.state(P.DRIVING), "sensor_faults_done": [
        {"id": "r1-f4", "sensor": "brake", "affected": 40, "value": 0.25,
         "approximation": "brake x remaining"}]})
    assert wait_until(lambda: "affected" in (ledger(commander, "ego", 3) or [{}])[0])
    (e,) = ledger(commander, "ego", 4)
    assert (e["affected"], e["value"], e["approximation"]) == (40, 0.25, "brake x remaining")
    agent.close()
    commander.close()


def test_a_sensor_faults_entry_has_no_value_of_its_own(server):  # noqa: F811
    """A #198 commander sends no value; the ledger keeps the entry as it came, value null."""
    agent = FakeAgent(server.port, entity="ego", capabilities=CAPS)
    commander = FakeCommander(server.port)
    commander.send(P.command_for(1, "ego", P.SENSOR_FAULT, timeout=5.0, **ARGS))
    command = agent.recv()
    agent.send(P.reply(command["id"], P.OK, json.dumps({"onset_sim_ns": 10,
                                                        "end_sim_ns": 20})))
    commander.recv()
    (e,) = ledger(commander, "ego", 2)
    assert "value" not in e or e["value"] is None
    agent.close()
    commander.close()
