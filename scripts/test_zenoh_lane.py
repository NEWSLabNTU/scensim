"""Roadmap 096 A's zenoh lane on one host, no simulator: a local rmw_zenohd, a publisher started
as the stack starts a zenoh pilot's process (overlay_env.bash with the pilot's --dds set, from
the stack's own Cyclone environment), a subscriber on `scensim seat env`'s exports for that
pilot, and a Cyclone subscriber in the same domain, which must not see it (the scenario side
stays Cyclone: two RMWs share no graph).

Skips, naming why, where rmw_zenoh_cpp is not installed (as the Isaac lane does)."""
import contextlib
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import pytest

from scensim import seat as seatmod, stack

import domain_lock  # scripts/, beside this file (pytest puts it on sys.path)


def _installed() -> bool:
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix("rmw_zenoh_cpp")
        return True
    except Exception:  # noqa: BLE001 (not found, or no ROS environment)
        return False


pytestmark = pytest.mark.skipif(
    not _installed(), reason="rmw_zenoh_cpp is not installed (sudo apt install "
    "ros-humble-rmw-zenoh-cpp): the zenoh lane needs it")

DOMAIN = 10


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _start(argv, env, log):
    return subprocess.Popen(argv, env=env, stdout=open(log, "wb"), stderr=subprocess.STDOUT,
                            start_new_session=True)


def _stop(proc):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            continue


def _daemons() -> dict:
    """{pid: rmw}: this user's ros2 daemons in the lane's domain (issue #96)."""
    out = {}
    for d in Path("/proc").iterdir():
        if not d.name.isdigit():
            continue
        try:
            if d.stat().st_uid != os.getuid():
                continue
            argv = (d / "cmdline").read_bytes().decode(errors="replace").split("\0")
        except OSError:
            continue
        if not any("ros2cli.daemon" in a for a in argv) or "--ros-domain-id" not in argv:
            continue
        if argv[argv.index("--ros-domain-id") + 1] != str(DOMAIN):
            continue
        rmw = "--rmw-implementation"
        out[int(d.name)] = argv[argv.index(rmw) + 1] if rmw in argv else "?"
    return out


def _stop_daemons(env: dict, exports: list):
    """`ros2 daemon stop` after each shell line of `exports`, bounded; one that is not running
    is no error."""
    for line in exports:
        subprocess.run(["bash", "-c", f"{line}; exec timeout -k 2 20 ros2 daemon stop"],
                       env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                       start_new_session=True, timeout=40, check=False)


@contextlib.contextmanager
def _lane(tmp_path):
    """The lane, holding its fixed domain against any other run on this host (#138)."""
    with domain_lock.domain_lock(DOMAIN), _lane_held(tmp_path) as lane:
        yield lane


@contextlib.contextmanager
def _lane_held(tmp_path):
    port = _free_port()
    router = f"tcp/localhost:{port}"
    base = dict(os.environ)
    zenohd = _start(["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
                    dict(base, RMW_IMPLEMENTATION="rmw_zenoh_cpp",
                         ZENOH_CONFIG_OVERRIDE=f'listen/endpoints=["{router}"]'),
                    tmp_path / "zenohd.log")
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", port)) == 0:
                break
        time.sleep(0.2)
    else:
        _stop(zenohd)
        pytest.fail(f"rmw_zenohd did not listen on {router}: "
                    f"{(tmp_path / 'zenohd.log').read_text()[-500:]}")
    # the stack's environment: Cyclone on its profile, the scenario domain
    profile = f"file://{seatmod.cyclone_profile()}"
    rec = {"env": {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "CYCLONEDDS_URI": profile}}
    stack_env = dict(base, RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI=profile,
                     ROS_DOMAIN_ID="18")
    pilot = {"entity": "ego", "rmw": "zenoh", "domain": DOMAIN,
             "zenoh": {"router": router, "runtime": "(net: (worker_threads: 2))"}}
    topic = f"/scensim_zenoh_lane_{os.getpid()}"
    pub = _start(["bash", str(stack.OVERLAY_ENV), *stack.dds_flags(stack.pilot_dds(rec, pilot)),
                  "--", "ros2", "topic", "pub", "-r", "5", topic, "std_msgs/msg/String",
                  "{data: zenoh}"], stack_env, tmp_path / "pub.log")
    try:
        yield {"rec": rec, "pilot": pilot, "topic": topic, "env": stack_env, "profile": profile,
               "tmp": tmp_path}
    finally:
        _stop(pub)
        # the lane's ros2 commands started a ros2 daemon, detached into its own session, which
        # no _stop reaches (#96): stop it in each environment the lane's commands ran in
        _stop_daemons(stack_env, [
            stack.env_exports(stack.pilot_dds(rec, pilot)),
            f"export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID={DOMAIN} "
            f"CYCLONEDDS_URI={profile}"])
        _stop(zenohd)


@pytest.fixture
def lane(tmp_path):
    with _lane(tmp_path) as lane:
        yield lane


KILL_AFTER = 2  # s after the timeout's SIGTERM: an echo may ignore it (issue 268)
BACKSTOP = 20   # s more before the test gives up on the command as a whole


def _echo(shell_prefix: str, topic: str, env: dict, timeout: int):
    """One `ros2 topic echo --once`, which ends in `timeout + KILL_AFTER` s at the latest
    (returncode 124 when SIGTERM ended it; -9 when it took SIGKILL, which timeout sends to
    its whole process group, itself too). If the output is still open
    `BACKSTOP` s after that (a child holding the pipe), its whole process group is killed and
    the test fails by name; `subprocess.run(timeout=)` would kill only `timeout` and leave the
    echo and its children running."""
    cmd = (f"{shell_prefix}; exec timeout -k {KILL_AFTER} {timeout} ros2 topic echo --once "
           f"{topic} std_msgs/msg/String")
    p = subprocess.Popen(["bash", "-c", cmd], env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True, start_new_session=True)
    bound = timeout + KILL_AFTER + BACKSTOP
    try:
        out, err = p.communicate(timeout=bound)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        out, err = p.communicate(timeout=10)
        pytest.fail(f"`ros2 topic echo --once {topic}` still running after {bound} s "
                    f"(`timeout -k {KILL_AFTER} {timeout}` did not end it, or a child held its "
                    f"output); killed its process group. stdout: {out[-400:]!r} stderr: "
                    f"{err[-400:]!r}")
    return subprocess.CompletedProcess(p.args, p.returncode, out, err)


def test_the_pilots_exports_reach_its_process_over_the_router(lane):
    exports = stack.env_exports(stack.pilot_dds(lane["rec"], lane["pilot"]))
    p = _echo(exports, lane["topic"], lane["env"], 30)
    assert p.returncode == 0 and "data: zenoh" in p.stdout, (
        p.stdout + p.stderr + (lane["tmp"] / "pub.log").read_text()[-800:])


def test_cyclone_in_the_same_domain_does_not_see_it(lane):
    """The scenario side's middleware: another graph, whatever the domain."""
    cyclone = (f"export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID={DOMAIN} "
               f"CYCLONEDDS_URI={lane['profile']}")
    p = _echo(cyclone, lane["topic"], lane["env"], 8)
    assert _saw_nothing(p), (p.returncode, p.stdout + p.stderr)


# how our `timeout -k KILL_AFTER` ends an echo: 124 when SIGTERM ended it, -9 when it took
# SIGTERM later than KILL_AFTER and the grace's SIGKILL did (a Cyclone echo at load 30, #124)
ENDED_BY_OUR_TIMEOUT = (124, -signal.SIGKILL)


def _saw_nothing(p) -> bool:
    """An `_echo` that received nothing: our timeout ended it, by SIGTERM or by the -k grace's
    SIGKILL, and no message came. Any other end (it exited on its own, or an error) is not."""
    return p.returncode in ENDED_BY_OUR_TIMEOUT and "data: zenoh" not in p.stdout


def test_the_lane_leaves_no_ros2_daemon(tmp_path):
    """Issue #96: the lane's ros2 commands start a ros2 daemon, which detaches into its own
    session and outlived the gate, its cwd in the gate tree. None in the lane's domain may be
    left once the lane ends (one an earlier test of this module left counts too)."""
    with _lane(tmp_path) as lane:
        exports = stack.env_exports(stack.pilot_dds(lane["rec"], lane["pilot"]))
        p = _echo(exports, lane["topic"], lane["env"], 30)
        assert p.returncode == 0, p.stdout + p.stderr
    assert _daemons() == {}
