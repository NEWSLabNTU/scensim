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
