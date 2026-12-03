"""Issue 268: the zenoh lane's `ros2 topic echo` must end, whatever the echo does.

`timeout 8` without `-k` only sends SIGTERM; an echo that ignores it ran for 2254 s on a gate
and `just test` never ended. These run the lane's own `_echo` against stub `ros2` commands on
PATH, so they need neither ROS nor rmw_zenoh_cpp:

- one that ignores SIGTERM (as the echo did): `timeout -k` must kill it shortly after;
- one that leaves a child holding the output pipe open after it exits: the backstop around the
  command must fail the test with a named message instead of waiting for EOF.

Each call runs in a thread joined with a bound, so a hang fails the test instead of the run."""
import os
import signal
import threading
import time

import pytest

from test_zenoh_lane import _echo

IGNORES_SIGTERM = """#!/bin/bash
echo $$ >> "$STUB_PIDS"
trap '' TERM INT
while :; do sleep 0.2; done
"""

LEAVES_A_CHILD = """#!/bin/bash
sleep 300 &
echo $! >> "$STUB_PIDS"
exit 0
"""


@pytest.fixture
def stub(tmp_path):
    pids = tmp_path / "pids"
    pids.touch()

    def make(body):
        d = tmp_path / "bin"
        d.mkdir(exist_ok=True)
        (d / "ros2").write_text(body)
        (d / "ros2").chmod(0o755)
        return dict(os.environ, PATH=f"{d}:{os.environ['PATH']}", STUB_PIDS=str(pids))

    yield make
    for line in pids.read_text().split():
        try:
            os.kill(int(line), signal.SIGKILL)
        except ProcessLookupError:
            pass


def _bounded(env, timeout, bound):
    """`_echo` in a thread; (seconds taken, result or exception), or None after `bound` s."""
    out = {}

    def go():
        try:
            out["r"] = _echo("true", "/issue_268", env, timeout)
        except BaseException as e:  # noqa: BLE001 (pytest.fail raises a BaseException)
            out["r"] = e

    t0 = time.monotonic()
    t = threading.Thread(target=go, daemon=True)
    t.start()
    t.join(bound)
    if t.is_alive():
        return None
    return time.monotonic() - t0, out["r"]


def test_an_echo_that_ignores_sigterm_is_killed(stub):
    got = _bounded(stub(IGNORES_SIGTERM), timeout=2, bound=30)
    assert got is not None, "_echo still waiting 30 s after a 2 s timeout (issue 268)"
    took, r = got
    assert not isinstance(r, BaseException), r
    # the grace's SIGKILL goes to timeout's whole process group, timeout too: the shell's -9
    assert r.returncode == -signal.SIGKILL, (r.returncode, r.stdout, r.stderr)
    assert took < 10, took


def test_a_child_holding_the_pipe_fails_the_test_by_name(stub):
    got = _bounded(stub(LEAVES_A_CHILD), timeout=2, bound=60)
    assert got is not None, "_echo still waiting 60 s on a pipe held open (issue 268)"
    took, r = got
    assert isinstance(r, pytest.fail.Exception), r
    assert "still running after" in str(r) and "/issue_268" in str(r), str(r)
    assert took < 40, took
