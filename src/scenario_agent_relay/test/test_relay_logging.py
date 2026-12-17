import pytest

import rclpy.logging

from scensim_agent import protocol as P
from scenario_agent_relay.relay_node import RelayNode


class _Server:
    def __init__(self, replies):
        self.replies = list(replies)

    def command(self, entity, name, timeout, **args):
        return self.replies.pop(0)


class _Node:
    """Just what RelayNode._command touches."""

    entity = "ego"

    def __init__(self, replies):
        self.server = _Server(replies)
        self._logger = rclpy.logging.get_logger("test_relay_logging")

    def get_logger(self):
        return self._logger


def test_command_logs_ok_then_failure_without_raising():
    # rclpy raises "Logger severity cannot be changed between calls" when one source line
    # logs at two severities; a non-OK reply after an OK one used to kill the relay.
    node = _Node([(P.OK, ""), ("ERROR", "not ready"), (P.OK, "")])
    for _ in range(3):
        RelayNode._command(node, "set_speed_limit", 1.0)


class _Closing:
    """Just what RelayNode._publish_all touches; publishing at all is the failure."""

    closing = True

    def _publish_all_locked(self):
        raise AssertionError("published while closing")


def test_a_closing_relay_publishes_nothing():
    # Ctrl-C shuts the context down, then main() stops the server, whose closed sessions
    # call _on_presence -> _publish_all: a publish there raised RCLError, exit 1 (079 F1)
    RelayNode._publish_all(_Closing())


class _Recording:
    def __init__(self):
        self.sent = []

    def command(self, entity, name, timeout, **args):
        self.sent.append((name, args))
        return P.OK, ""


class _LimitNode(_Node):
    """Just what RelayNode._on_velocity_limit touches."""

    _command = RelayNode._command
    _tier4 = staticmethod(RelayNode._tier4)

    def __init__(self):
        super().__init__([])
        self.server = _Recording()


@pytest.mark.parametrize("velocity, mps", [
    (7.0, 7.0),
    # scensim #323: SSv2 sends DBL_MAX for a controller without maxSpeed; the service's
    # velocity is a float32, and DBL_MAX converted to a float32 is inf
    (float("inf"), None), (float("nan"), None)])
def test_velocity_limit_dbl_max_or_not_finite_is_no_limit_and_logged(velocity, mps, monkeypatch):
    from tier4_external_api_msgs.srv import SetVelocityLimit
    node = _LimitNode()
    lines = []
    monkeypatch.setattr(node._logger, "info", lambda text, *a, **k: lines.append(text))
    response = RelayNode._on_velocity_limit(
        node, SetVelocityLimit.Request(velocity=velocity), SetVelocityLimit.Response())
    assert node.server.sent == [(P.SET_SPEED_LIMIT, {"mps": mps})]
    assert response.status.code == response.status.SUCCESS
    assert lines[0] == (f"velocity_limit {float(velocity)!r} received: set_speed_limit "
                        + ("none" if mps is None else repr(mps)))
