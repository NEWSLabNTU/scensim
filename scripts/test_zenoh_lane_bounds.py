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
import sys
import threading
import time
from pathlib import Path

import pytest

from test_zenoh_lane import KILL_AFTER, _echo, _saw_nothing

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "scensim" / "test"))
from _ceiling import LOAD_SLACK  # noqa: E402

IGNORES_SIGTERM = """#!/bin/bash
echo $$ >> "$STUB_PIDS"
trap '' TERM INT
while :; do sleep 0.2; done
"""

# #124: an echo on a loaded host that takes SIGTERM later than KILL_AFTER (a Cyclone echo at
# load 30), having received nothing; timeout's -k then SIGKILLs it
SLOW_TO_STOP = """#!/bin/bash
echo $$ >> "$STUB_PIDS"
trap 'sleep "$STUB_STOP_S"; exit 0' TERM
echo 'NetworkInterfaceAddress: deprecated element' >&2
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


def test_an_echo_slow_to_stop_that_saw_nothing_saw_nothing(stub, monkeypatch):
    """#124: under load the Cyclone echo took SIGTERM later than KILL_AFTER, so timeout's -k
    SIGKILLed it (-9): it still received nothing, and our timeout ended it."""
    monkeypatch.setenv("STUB_STOP_S", str(KILL_AFTER + LOAD_SLACK))
    got = _bounded(stub(SLOW_TO_STOP), timeout=2, bound=30)
    assert got is not None
    _, r = got
    assert not isinstance(r, BaseException), r
    assert r.returncode == -signal.SIGKILL, (r.returncode, r.stderr)
    assert _saw_nothing(r), (r.returncode, r.stdout, r.stderr)


def test_a_message_seen_is_never_nothing_seen():
    """#124's widening takes -9 as our timeout's end, never a received message."""
    import subprocess
    for rc in (124, -signal.SIGKILL):
        seen = subprocess.CompletedProcess([], rc, "data: zenoh\n---\n", "")
        assert not _saw_nothing(seen), rc
    assert not _saw_nothing(subprocess.CompletedProcess([], 0, "", ""))   # it ended on its own
    assert not _saw_nothing(subprocess.CompletedProcess([], 1, "", "error"))
