"""A world server from a support package, live (roadmap 081 step 5): the fixture package
fixture_world, built by colcon in the fixture workspace, passes the world protocol's
conformance check when scensim starts it as `world: {server: [fixture_world, fake_world]}`
would, and scensim_launch's world_server.launch.py brings it up on the port it is given.

Needs ROS 2 and colcon (as test_build), the conformance check (`scensim_world_check`: set
SCENSIM_WORLD_CHECK to its binary, else `ros2 run scensim_world_check scensim_world_check` must
work) and the world protocol's Python shell (SCENSIM_WORLD_SERVER_PY: the directory holding the
`scensim_world_server` package; default: this repository's submodule), with pyzmq importable
(SCENSIM_TEST_PYDEPS: extra directories for PYTHONPATH, e.g. a `pip install --target` of pyzmq).
Skipped without them.
"""
import os
import shutil
import signal
import socket
import subprocess
import time
from pathlib import Path

import pytest


def ceiling(base=120.0):
    """How long to wait for a child to get ready: at least `base` s, longer on a loaded host
    (by the load per core, above 1). A fixed 20-30 s lost to gates at load 105 on 32 cores; it
    costs nothing when the child is ready sooner."""
    try:
        per_core = os.getloadavg()[0] / (os.cpu_count() or 1)
    except OSError:
        per_core = 1.0
    return base * max(1.0, per_core)


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
SCENSIM_SRC = REPO / "src" / "scensim"
LAUNCH = REPO / "src" / "scensim_launch" / "launch" / "world_server.launch.py"
FIXTURE = HERE / "fixtures" / "ws"
# the sourced distro's ROS 2 (ROS_DISTRO), Humble when none is sourced
ROS = Path(f"/opt/ros/{os.environ.get('ROS_DISTRO') or 'humble'}/setup.bash")
SHELL_PY = Path(os.environ.get("SCENSIM_WORLD_SERVER_PY",
                               REPO / "src" / "scensim_world_protocol" / "scensim_world_server"))


def _check():
    """scensim_world_check: SCENSIM_WORLD_CHECK, else the sourced workspace's; None without."""
    if os.environ.get("SCENSIM_WORLD_CHECK"):
        return os.environ["SCENSIM_WORLD_CHECK"]
    try:
        from ament_index_python.packages import get_package_prefix
        exe = Path(get_package_prefix("scensim_world_check")) / "lib" / "scensim_world_check" \
            / "scensim_world_check"
    except Exception:  # noqa: BLE001 (not built, or no ROS)
        return None
    return str(exe) if exe.is_file() else None


CHECK = _check()
PYDEPS = os.environ.get("SCENSIM_TEST_PYDEPS", "")
PYPATH = ":".join(p for p in (PYDEPS, str(SHELL_PY), str(SCENSIM_SRC)) if p)


def _has_zmq():
    env = dict(os.environ, PYTHONPATH=PYPATH)
    return subprocess.run(["python3", "-c", "import zmq"], env=env,
                          capture_output=True).returncode == 0



def _unavailable(reason):
    """Skip a live test that cannot run here, or fail it where the gate requires the live tests
    (SCENSIM_TEST_REQUIRE_LIVE, issue #154: the gate host once skipped them silently)."""
    if os.environ.get("SCENSIM_TEST_REQUIRE_LIVE"):
        pytest.fail(f"{reason} (SCENSIM_TEST_REQUIRE_LIVE: the gate runs the live tests, never "
                    "skips them; SCENSIM_TEST_PYDEPS names a directory holding pyzmq)")
    pytest.skip(reason)


def _missing():
    """What the live tests lack here, or None."""
    lacks = [what for what, ok in (
        ("ROS 2", ROS.is_file()), ("colcon", shutil.which("colcon") is not None),
        ("the protocol's Python shell", (SHELL_PY / "scensim_world_server").is_dir()),
        ("scensim_world_check (SCENSIM_WORLD_CHECK, or a sourced workspace that has it)",
         bool(CHECK and Path(CHECK).is_file())),
        ("pyzmq (SCENSIM_TEST_PYDEPS)", _has_zmq())) if not ok]
    return "needs " + ", ".join(lacks) if lacks else None


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(scope="module")
def ws(tmp_path_factory):
    if _missing():
        _unavailable(_missing())
    ws = tmp_path_factory.mktemp("own_world") / "ws"
    shutil.copytree(FIXTURE, ws)
    r = subprocess.run(["bash", "-c", f"source {ROS} && colcon build --packages-select "
                                      "fixture_world"], cwd=ws, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ws


def ws_command(ws, script):
    return ["bash", "-c", f"source {ROS} && source {ws}/install/setup.bash && "
                          f"export PYTHONPATH={PYPATH}:$PYTHONPATH && {script}"]


def in_ws(ws, script, timeout=180):
    return subprocess.run(ws_command(ws, script), cwd=ws, capture_output=True, text=True,
                          timeout=timeout)


def test_a_support_packages_world_server_passes_conformance(ws):
    port = free_port()
    r = in_ws(ws, "python3 -c \"from scensim import own_world; "
                  f"ok, report = own_world.conformance(['fixture_world', 'fake_world'], {port}, "
                  f"check=['{CHECK}'], start_timeout={ceiling():.0f}); print(report); "
                  "raise SystemExit(0 if ok else 1)\"")
    assert r.returncode == 0, r.stdout + r.stderr
    assert " 0 failed" in r.stdout
    assert "FAIL" not in r.stdout


def test_the_launch_file_starts_it_on_the_port_it_is_given(ws):
    port = free_port()
    log = open(ws / "launch.log", "w")
    launch = subprocess.Popen(
        ws_command(ws, f"exec ros2 launch {LAUNCH} package:=fixture_world "
                       f"executable:=fake_world port:={port}"),
        cwd=ws, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        r = subprocess.run([CHECK, "hello", f"tcp://127.0.0.1:{port}", "--wait", "60"],
                           capture_output=True, text=True, timeout=120)
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):   # its whole group: launch and server
            try:
                os.killpg(launch.pid, sig)
            except ProcessLookupError:
                break
            for _ in range(50):
                if launch.poll() is not None:
                    break
                time.sleep(0.2)
        launch.wait()
        log.close()
    assert r.returncode == 0, r.stdout + r.stderr + (ws / "launch.log").read_text()
    assert ": up, fake" in r.stdout


# --- issue #154: a gate never skips these live tests ----------------------------------------
def test_a_live_test_that_cannot_run_fails_where_the_gate_requires_it(monkeypatch):
    monkeypatch.setenv("SCENSIM_TEST_REQUIRE_LIVE", "1")
    with pytest.raises(pytest.fail.Exception, match="no pyzmq"):
        _unavailable("no pyzmq")
    monkeypatch.delenv("SCENSIM_TEST_REQUIRE_LIVE")
    with pytest.raises(pytest.skip.Exception, match="no pyzmq"):
        _unavailable("no pyzmq")


def test_the_check_is_found_in_the_sourced_workspace_without_scensim_world_check(monkeypatch):
    monkeypatch.delenv("SCENSIM_WORLD_CHECK", raising=False)
    got = _check()
    assert got is None or got.endswith("/lib/scensim_world_check/scensim_world_check")
