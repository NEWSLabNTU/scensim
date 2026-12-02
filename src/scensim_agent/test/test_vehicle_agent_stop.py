"""077 G72: the vehicle agent ends on SIGINT and on SIGTERM, exit 0, in well under
play_launch's 2 s + 5 s to SIGKILL, and without aborting on its way out ("terminate called
without an active exception"). A real process with a live rclpy context, as a launch runs it."""
import os
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest

import _dds_domain   # a domain of this run's own, on localhost (issue 155)


def ceiling(base=120.0):
    """How long to wait for a child to get ready: at least `base` s, longer on a loaded host
    (by the load per core, above 1). A fixed 20-30 s lost to gates at load 105 on 32 cores; it
    costs nothing when the child is ready sooner."""
    try:
        per_core = os.getloadavg()[0] / (os.cpu_count() or 1)
    except OSError:
        per_core = 1.0
    return base * max(1.0, per_core)


vehicle_agent = pytest.importorskip("scensim_agent.adapters.vehicle_agent")


def _free_port():
    with socket.socket() as s:   # nothing listens there once it is closed: the relay is away
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_agent_ends_cleanly_on_a_stop_signal(tmp_path, sig):
    env = dict(os.environ, ROS_DOMAIN_ID=str(_dds_domain.take()), ROS_LOG_DIR=str(tmp_path))
    log = tmp_path / "agent.log"
    with open(log, "w") as out:
        p = subprocess.Popen([sys.executable, "-m", "scensim_agent.adapters.vehicle_agent",
                              "--ros-args", "-p", f"relay:=tcp://127.0.0.1:{_free_port()}"],
                             env=env, stdout=out, stderr=subprocess.STDOUT)
    try:
        deadline = time.time() + ceiling()
        # up: its node, its executor, its step thread, and the relay client retrying
        while "retrying" not in log.read_text() and time.time() < deadline:
            assert p.poll() is None, log.read_text()
            time.sleep(0.2)
        time.sleep(1.0)
        p.send_signal(sig)
        # liveness only, scaled by the load: the path is asserted below (issue 237, rule 2)
        rc = p.wait(timeout=ceiling(base=vehicle_agent.CLOSE_BUDGET + 2.0))
    finally:
        if p.poll() is None:
            p.kill()
    text = log.read_text()
    assert rc == 0, text
    # the close ran its steps within its budget: close_in_order names a step it left behind
    # ("close: still in ..."), which would cost the budget; none here
    assert "close: still in" not in text, text
    assert "terminate called" not in text and "Traceback" not in text, text


def test_a_stuck_step_costs_the_budget_and_no_more():
    """It returns with the stuck step still running and says so (issue 237: the path, not a
    stopwatch); the step ends only when the test releases it."""
    release = threading.Event()
    done, errors = [], []

    def stuck():
        release.wait(30)
        done.append("stuck")

    class Log:
        def warning(self, m):
            pass

        def error(self, m):
            errors.append(m)

    try:
        ok = vehicle_agent.close_in_order([("fine", lambda: done.append("fine")),
                                           ("stuck", stuck),
                                           ("never", lambda: done.append("never"))],
                                          budget=0.5, log=Log())
        assert ok is False and done == ["fine"]
        assert errors == ["close: still in stuck after 0.5 s; exiting without it"]
    finally:
        release.set()


def test_a_failing_step_does_not_stop_the_ones_after_it():
    done = []

    def boom():
        raise RuntimeError("context is invalid")

    assert vehicle_agent.close_in_order([("boom", boom), ("next", lambda: done.append(1))])
    assert done == [1]


def test_the_close_budget_is_well_under_play_launchs_kill():
    assert vehicle_agent.CLOSE_BUDGET + vehicle_agent.JOIN_TIMEOUT < 5.0


def test_a_run_that_raises_still_closes_in_order(tmp_path):
    """An exception out of the run (a relay protocol error, an adapter bug) goes through the
    same close: exit 1, the traceback once, no abort on the way out."""
    code = ("import sys, scensim_agent.adapters.vehicle_agent as v\n"
            "def boom(node, stop):\n"
            "    raise RuntimeError('relay protocol error')\n"
            "v.run_relay = boom\n"
            "v.main()\n")
    env = dict(os.environ, ROS_DOMAIN_ID=str(_dds_domain.take()), ROS_LOG_DIR=str(tmp_path))
    p = subprocess.run([sys.executable, "-c", code, "--ros-args", "-p",
                        f"relay:=tcp://127.0.0.1:{_free_port()}"], env=env,
                       capture_output=True, text=True, timeout=ceiling())
    text = p.stdout + p.stderr
    assert p.returncode == 1, text
    assert text.count("Traceback") == 1 and "relay protocol error" in text
    assert "the agent failed" in text and "terminate called" not in text, text
