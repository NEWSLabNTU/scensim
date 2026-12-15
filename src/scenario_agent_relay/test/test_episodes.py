"""SSv2's initialize -> reset (v2) or teleported (v1), with the reset bounded (roadmap 030)."""

import socket
import threading
import time

import pytest

import scensim_agent
from scensim_agent import protocol as P
from scenario_agent_relay.episodes import Episodes
from scenario_agent_relay.server import AgentServer

POSE = {"x": 1.0, "y": 2.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}


class SlowReset(scensim_agent.Agent):
    def __init__(self, seconds=0.0, fail=False):
        super().__init__({"entity": "ego"})
        self.seconds, self.fail = seconds, fail
        self.resets = []

    def on_reset(self, ep):
        self.resets.append(ep)
        time.sleep(self.seconds)
        if self.fail:
            raise scensim_agent.Failed("localization did not converge")

    def on_stop(self):
        pass


class NoReset(scensim_agent.Agent):
    def __init__(self):
        super().__init__({"entity": "ego"})
        self.teleports = 0

    def on_stop(self):
        pass


def wait_until(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def relay():
    s = AgentServer("127.0.0.1", 0)
    s.start()
    yield s
    s.stop()


def run(relay, agent):
    client = scensim_agent.Client(agent, "127.0.0.1", relay.port)
    threading.Thread(target=client.run, daemon=True).start()
    assert wait_until(lambda: relay.session("ego") is not None)
    return client


def test_a_quick_reset_is_answered_with_its_outcome(relay):
    agent = SlowReset()
    client = run(relay, agent)
    status, _ = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.OK and len(agent.resets) == 1
    assert agent.resets[0].episode.startswith("ego-1-") and agent.resets[0].pose == POSE
    record = relay.last_reset("ego")
    assert record["status"] == P.OK and record["seconds"] is not None
    client.stop()


def test_a_failed_reset_fails_the_initialize(relay):
    client = run(relay, SlowReset(fail=True))
    status, message = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.FAILED and "converge" in message
    assert relay.last_reset("ego")["status"] == P.FAILED
    client.stop()


def test_a_finished_reset_is_stamped_with_its_wall_time(relay):
    # issue 197: scensim's run tells this run's failed reset from an earlier one by it
    client = run(relay, SlowReset(fail=True))
    before = time.time()
    Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    record = relay.last_reset("ego")
    assert record["status"] == P.FAILED and before <= record["at"] <= time.time()
    client.stop()


def test_a_slow_reset_answers_ok_then_goes_on_and_a_retry_joins_it(relay):
    agent = SlowReset(seconds=1.5)
    client = run(relay, agent)
    episodes = Episodes(relay, reset_timeout=10.0)
    status, message = episodes.initialize("ego", POSE, reply_window=0.3)
    assert status == P.OK and "in progress" in message
    # Meanwhile the agent shows INITIALIZING, which holds the concealer.
    assert wait_until(lambda: (relay.session("ego").state or {}).get("phase") == P.INITIALIZING)
    status, _ = episodes.initialize("ego", POSE, reply_window=3.0)  # the concealer's retry
    assert status == P.OK and len(agent.resets) == 1
    assert wait_until(lambda: (relay.session("ego").state or {}).get("phase") == P.IDLE)
    client.stop()


def test_a_reset_past_its_timeout_is_recorded(relay):
    client = run(relay, SlowReset(seconds=2.0))
    episodes = Episodes(relay, reset_timeout=0.5)
    status, _ = episodes.initialize("ego", POSE, reply_window=1.5)
    assert status == P.FAILED
    record = relay.last_reset("ego")
    assert record["timed_out"] and record["status"] == P.FAILED
    client.stop()


def test_an_agent_without_reset_gets_teleported(relay):
    agent = NoReset()
    client = run(relay, agent)
    assert P.RESET not in relay.session("ego").capabilities
    status, message = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.OK and message == "nothing to do"  # the SDK's answer to teleported
    assert relay.last_reset("ego") is None
    client.stop()


class Recorder(scensim_agent.Agent):
    """What reaches the agent, in order: its resets and speed limits."""

    def __init__(self):
        super().__init__({"entity": "ego"})
        self.events = []

    def on_reset(self, ep):
        self.events.append(("reset",))

    def on_speed_limit(self, mps):
        self.events.append(("speed_limit", mps))

    def on_stop(self):
        pass


def test_a_speed_limit_sent_before_the_reset_reaches_the_agent_after_it(relay):
    """#323: SSv2's concealer sets the ego's limit before its initialize; the reset clears it,
    so the relay sends it again once the reset returns OK."""
    agent = Recorder()
    client = run(relay, agent)
    assert relay.command("ego", P.SET_SPEED_LIMIT, 2.0, mps=7.0)[0] == P.OK
    status, _ = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.OK
    assert wait_until(lambda: len(agent.events) == 3)
    assert agent.events == [("speed_limit", 7.0), ("reset",), ("speed_limit", 7.0)]
    client.stop()


def test_a_reset_without_a_speed_limit_sends_none(relay):
    agent = Recorder()
    client = run(relay, agent)
    status, _ = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.OK
    time.sleep(0.2)
    assert agent.events == [("reset",)]
    client.stop()


def test_the_last_episodes_speed_limit_is_not_carried_into_the_next(relay):
    """An episode's end forgets its limit: the next reset sends none."""
    agent = Recorder()
    client = run(relay, agent)
    assert relay.command("ego", P.SET_SPEED_LIMIT, 2.0, mps=7.0)[0] == P.OK
    assert relay.command("ego", P.EPISODE_END, 2.0, episode="e1",
                         result={"passed": True})[0] == P.OK
    status, _ = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.OK
    time.sleep(0.2)
    assert agent.events == [("speed_limit", 7.0), ("reset",)]
    client.stop()


def test_a_failed_reset_sends_no_speed_limit(relay):
    agent = Recorder()
    agent.on_reset = lambda ep: (_ for _ in ()).throw(scensim_agent.Failed("no pose"))
    client = run(relay, agent)
    assert relay.command("ego", P.SET_SPEED_LIMIT, 2.0, mps=7.0)[0] == P.OK
    status, _ = Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    assert status == P.FAILED
    time.sleep(0.2)
    assert agent.events == [("speed_limit", 7.0)]
    client.stop()


def test_the_simple_pilot_keeps_a_limit_set_before_its_reset(relay):
    """#323, the agent side of the same order: the simple pilot behind the relay drives the
    episode under the limit SSv2 set before its initialize."""
    from scensim_agent.adapters.simple_pilot import SimplePilotAgent
    agent = SimplePilotAgent({"entity": "ego", "world": "fake", "fake_realtime": False})
    agent.world.advance(0.05)
    client = run(relay, agent)
    try:
        assert relay.command("ego", P.SET_SPEED_LIMIT, 2.0, mps=7.0)[0] == P.OK
        assert agent.ctl.limit == 7.0
        pose = dict(POSE, x=5.0, y=0.0)
        status, _ = Episodes(relay).initialize("ego", pose, reply_window=5.0)
        assert status == P.OK
        assert wait_until(lambda: agent.ctl.limit == 7.0)
    finally:
        client.stop()
        agent.close()


def test_no_agent(relay):
    status, message = Episodes(relay).initialize("ego", POSE, reply_window=0.1)
    assert status is None and "no agent" in message


def test_a_commander_query_carries_the_last_reset(relay):
    client = run(relay, SlowReset())
    Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    sock = socket.create_connection(("127.0.0.1", relay.port), timeout=5)
    sock.sendall(P.encode(P.register_commander("test")))
    sock.sendall(P.encode(P.query(1, "ego")))
    reader, replies = P.LineReader(), []
    while len(replies) < 2:
        replies += [P.decode(line) for line in reader.feed(sock.recv(65536))]
    answer = replies[1]
    assert answer["type"] == P.REPLY and answer["reset"]["status"] == P.OK
    sock.close()
    client.stop()


class Ender(SlowReset):
    def __init__(self):
        super().__init__()
        self.ends = []

    def on_episode_end(self, ep, result):
        self.ends.append((ep.episode, result))


def test_episode_end_through_a_commander_reaches_the_agent(relay):
    from scensim_agent.commander import Commander
    agent = Ender()
    client = run(relay, agent)
    Episodes(relay).initialize("ego", POSE, reply_window=2.0)
    with Commander(f"tcp://127.0.0.1:{relay.port}", "run_suite") as c:
        reply = c.episode_end("ego", passed=False, failures=["carla_contact"], contacts=1)
        assert reply["status"] == P.OK
        assert c.query("ego")["reset"]["status"] == P.OK
        assert c.episode_end("nobody", passed=True)["registered"] is False
    ((episode, result),) = agent.ends
    assert episode == agent.resets[0].episode
    assert result == {"passed": False, "failures": ["carla_contact"], "contacts": 1}
    client.stop()
