"""The relay and story_start (scensim #201 item 3).

A lockstep pilot holds its goal until a frame named from the storyboard's start, which the
bridge sends as `story_start`. Without the capabilities to do that it would take the goal on
whichever frame its message reaches, so the relay refuses it at registration, naming what is
missing (T4). The relay adds its `story_start_frames` to the bridge's story_start."""

import json
import socket
import threading
import time

import pytest

from scensim_agent import protocol as P
from scenario_agent_relay.server import AgentServer


@pytest.fixture
def server():
    s = AgentServer("127.0.0.1", 0, peer_timeout=0.6, heartbeat_period=0.2)
    s.start()
    yield s
    s.stop()


def register(port, capabilities, lockstep):
    sock = socket.create_connection(("127.0.0.1", port), timeout=5)
    sock.sendall(P.encode(P.register("ego", capabilities, "fake", lockstep=lockstep)))
    reader = P.LineReader()
    while True:
        data = sock.recv(65536)
        if not data:
            raise ConnectionError("closed")
        for line in reader.feed(data):
            message = P.decode(line)
            if message["type"] != P.HEARTBEAT:
                return sock, reader, message


ALL = list(P.REQUIRED_COMMANDS) + [P.AT_FRAME, P.STORY_START]


@pytest.mark.parametrize("missing", [P.AT_FRAME, P.STORY_START])
def test_a_lockstep_pilot_without_the_capability_is_refused_by_name(server, missing):
    sock, _, message = register(server.port, [c for c in ALL if c != missing], lockstep=True)
    assert message["type"] == P.ERROR
    assert missing in message["reason"] and "lockstep" in message["reason"]
    assert server.session("ego") is None
    sock.close()


def test_a_lockstep_pilot_with_both_registers(server):
    sock, _, message = register(server.port, ALL, lockstep=True)
    assert message["type"] == P.REGISTERED
    sock.close()


def test_a_free_running_agent_needs_neither(server):
    sock, _, message = register(server.port, list(P.REQUIRED_COMMANDS), lockstep=False)
    assert message["type"] == P.REGISTERED
    sock.close()


def test_story_start_reaches_the_pilot_with_the_relays_frames():
    s = AgentServer("127.0.0.1", 0, peer_timeout=0.6, heartbeat_period=0.2,
                    story_start_frames=4)
    s.start()
    try:
        sock, reader, message = register(s.port, ALL, lockstep=True)
        assert message["type"] == P.REGISTERED
        result = {}
        t = threading.Thread(target=lambda: result.setdefault(
            "r", s.command("ego", P.STORY_START, 2.0, at_ns=1_029_332_934_389,
                           period_ns=50_000_000)))
        t.start()
        got = None
        deadline = time.monotonic() + 3
        while got is None and time.monotonic() < deadline:
            for line in reader.feed(sock.recv(65536)):
                m = P.decode(line)
                if m["type"] == P.COMMAND:
                    got = m
        assert got["command"] == P.STORY_START
        assert got["args"] == {"at_ns": 1_029_332_934_389, "period_ns": 50_000_000,
                               "frames": 4}
        sock.sendall(P.encode(P.reply(got["id"], P.OK, "")))
        t.join(3)
        assert result["r"][0] == P.OK
        sock.close()
    finally:
        s.stop()


def test_story_start_is_not_sent_to_an_agent_that_does_not_offer_it(server):
    sock, _, message = register(server.port, list(P.REQUIRED_COMMANDS), lockstep=False)
    assert message["type"] == P.REGISTERED
    status, why = server.command("ego", P.STORY_START, 1.0, at_ns=1, period_ns=50_000_000)
    assert status == P.UNSUPPORTED and P.STORY_START in why
    sock.close()


def test_story_start_args_are_validated():
    with pytest.raises(P.ProtocolError):
        P.validate({"v": 2, "type": P.COMMAND, "id": 1, "command": P.STORY_START,
                    "args": {"at_ns": "soon", "period_ns": 50_000_000}})
    P.validate({"v": 2, "type": P.COMMAND, "id": 1, "command": P.STORY_START,
                "args": {"at_ns": 1, "period_ns": 50_000_000, "frames": 4}})
    assert json.loads(P.encode(P.register("ego", ALL, "x", lockstep=True)))["lockstep"] is True


def _answer(sock, reader, until):
    """Answer every command OK until one named `until` has come; the names, in order."""
    names = []
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        for line in reader.feed(sock.recv(65536)):
            m = P.decode(line)
            if m["type"] == P.COMMAND:
                names.append(m["command"])
                sock.sendall(P.encode(P.reply(m["id"], P.OK, "")))
                if m["command"] == until:
                    return names
            elif m["type"] == P.HEARTBEAT:
                sock.sendall(P.encode(P.state(phase=P.DRIVING)))
    return names


def test_a_pilot_registering_again_gets_story_start_before_its_goal_handed_back(server):
    # a restarted lockstep pilot handed its goal back without the story's start would hold
    # it for ever (T5); a goal after story_start takes effect on arrival
    goal = {"x": 1.0, "y": 0.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}
    sock, reader, message = register(server.port, ALL, lockstep=True)
    sock.sendall(P.encode(P.state(phase=P.IDLE)))
    for name, args in ((P.STORY_START, {"at_ns": 5, "period_ns": 50_000_000}),
                       (P.SET_GOAL, {"goal": goal, "waypoints": []})):
        t = threading.Thread(target=lambda n=name, a=args: server.command("ego", n, 2.0, **a))
        t.start()
        _answer(sock, reader, name)
        t.join(3)
    sock.close()
    sock, reader, message = register(server.port, ALL, lockstep=True)
    assert message["type"] == P.REGISTERED
    sock.sendall(P.encode(P.state(phase=P.IDLE)))
    names = _answer(sock, reader, P.SET_GOAL)
    assert names.index(P.STORY_START) < names.index(P.SET_GOAL)
    sock.close()
