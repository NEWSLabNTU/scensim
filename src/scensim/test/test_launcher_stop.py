"""Issue #180: scensim.launcher.stop stops a launch by the launch first, then its group. A
launch started as a script's background job has SIGINT ignored; a group SIGINT then reaches
only its children, which exit, and `ros2 launch` respawns them."""
import os
import signal
import subprocess
import sys
import time

from scensim import groups, launcher


def _ignore_sigint():
    signal.signal(signal.SIGINT, signal.SIG_IGN)


def _start(code, ignore=False):
    return subprocess.Popen([sys.executable, "-c", code], start_new_session=True,
                            preexec_fn=_ignore_sigint if ignore else None)


def _wait_status(p):
    for _ in range(100):
        if os.path.exists(f"/proc/{p.pid}/status"):
            return
        time.sleep(0.01)


SLEEPER = "import time; time.sleep(60)"


def test_sigint_ignored_reads_the_inherited_disposition():
    a, b = _start(SLEEPER, ignore=True), _start(SLEEPER)
    try:
        _wait_status(a), _wait_status(b)
        time.sleep(0.2)
        assert launcher.sigint_ignored(a.pid) is True
        assert launcher.sigint_ignored(b.pid) is False
        assert launcher.first_signal(a.pid) == signal.SIGTERM
        assert launcher.first_signal(b.pid) == signal.SIGINT
        assert launcher.sigint_ignored(2 ** 22 + 7) is False   # no such process
    finally:
        for p in (a, b):
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


# a stand-in launch: it respawns its child whenever the child exits, until it is told to stop
# (a SIGINT it has not ignored, or a SIGTERM), then stops the child and exits
LAUNCH = r"""
import os, signal, subprocess, sys, time
log = sys.argv[1]
stopping = []
def stop(*_):
    stopping.append(1)
signal.signal(signal.SIGTERM, stop)
if signal.getsignal(signal.SIGINT) is not signal.SIG_IGN:
    signal.signal(signal.SIGINT, stop)
CHILD = ("import os, signal, sys, time\n"
         "open(sys.argv[1], 'a').write(f'{os.getpid()} started\\n')\n"
         "signal.signal(signal.SIGINT, lambda *a: sys.exit(0))\n"
         "signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))\n"
         "time.sleep(600)\n")
child = subprocess.Popen([sys.executable, "-c", CHILD, log])
while not stopping:
    if child.poll() is not None:
        time.sleep(0.3)
        if stopping:
            break
        child = subprocess.Popen([sys.executable, "-c", CHILD, log])
    time.sleep(0.05)
if child.poll() is None:
    child.send_signal(signal.SIGINT)
    child.wait()
"""


def _launch(tmp_path, ignore):
    log = tmp_path / "child.log"
    log.write_text("")
    p = subprocess.Popen([sys.executable, "-c", LAUNCH, str(log)], start_new_session=True,
                         preexec_fn=_ignore_sigint if ignore else None)
    for _ in range(200):
        if "started" in log.read_text():
            break
        time.sleep(0.05)
    assert "started" in log.read_text()
    return p, log


def test_a_launch_that_ignores_sigint_stops_without_a_respawn(tmp_path):
    p, log = _launch(tmp_path, ignore=True)
    try:
        assert launcher.stop([p], grace=5.0, term_wait=2.0, kill_wait=2.0)
        time.sleep(0.5)
        assert log.read_text().count("started") == 1, log.read_text()
        assert p.returncode == 0, "the launch stopped itself, it was not killed"
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)
        p.wait()


def test_a_launch_with_sigint_at_its_default_stops_without_a_respawn(tmp_path):
    p, log = _launch(tmp_path, ignore=False)
    try:
        assert launcher.stop([p], grace=5.0, term_wait=2.0, kill_wait=2.0)
        assert log.read_text().count("started") == 1, log.read_text()
        assert p.returncode == 0
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)
        p.wait()


def test_what_the_launch_leaves_in_its_group_gets_sigterm_then_sigkill(tmp_path):
    # a leader that exits at once on SIGINT and leaves a child that ignores SIGTERM: the group
    # SIGTERM, then the SIGKILL, end it
    code = ("import signal, subprocess, sys, time\n"
            "subprocess.Popen([sys.executable, '-c', 'import signal, time; "
            "signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(60)'])\n"
            "time.sleep(60)\n")
    p = _start(code)
    time.sleep(0.5)
    t0 = time.time()
    try:
        assert launcher.stop([p], grace=0.5, term_wait=0.5, kill_wait=2.0)
        assert time.time() - t0 < 5.0
        assert not groups.group_alive(p.pid)
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)
        p.wait()


def test_a_launch_already_gone_leaves_its_group_to_sigterm_at_once():
    # the leader exited (and was reaped) leaving a child: no grace for a launch that is not
    # there, its group gets SIGTERM straight away
    code = ("import subprocess, sys\n"
            "subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n")
    p = _start(code)
    p.wait()
    time.sleep(0.2)
    assert groups.group_alive(p.pid)
    t0 = time.time()
    try:
        assert launcher.stop([p], grace=30.0, term_wait=5.0, kill_wait=2.0)
        assert time.time() - t0 < 5.0
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)


def test_the_shell_helper_stops_alike(tmp_path):
    p, log = _launch(tmp_path, ignore=True)
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..",
                          "scripts", "stop_launch.sh")
    try:
        r = subprocess.run(["bash", script, str(p.pid), "5"], timeout=30)
        p.wait(timeout=5)
        assert r.returncode == 0 and p.returncode == 0
        assert log.read_text().count("started") == 1, log.read_text()
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)


def test_a_pid_or_nothing_is_taken_too():
    p = _start(SLEEPER)
    try:
        time.sleep(0.2)
        assert launcher.stop([p.pid, None], grace=2.0, term_wait=1.0, kill_wait=1.0)
    finally:
        p.wait()


def test_the_shell_helper_is_not_fooled_by_processes_that_come_and_go(tmp_path):
    # its group scan once ran awk over /proc/[0-9]*/stat: a process that exited between the
    # glob and the read aborted awk, the scan said "gone", and the script exited 0 with the
    # launch untouched (the #180 gate on b109f4c3)
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..",
                          "scripts", "stop_launch.sh")
    churn = subprocess.Popen(["bash", "-c", "while :; do /bin/true & /bin/true & wait; done"],
                             start_new_session=True)
    try:
        for _ in range(5):
            p = _start(SLEEPER, ignore=True)
            try:
                _wait_status(p)
                r = subprocess.run(["bash", script, str(p.pid), "5"], timeout=30)
                p.wait(timeout=5)
                assert r.returncode == 0
            finally:
                if groups.group_alive(p.pid):
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
    finally:
        os.killpg(churn.pid, signal.SIGKILL)
        churn.wait()


def test_the_shell_helper_takes_a_scan_it_cannot_read_as_alive(tmp_path):
    # fail safe: when its /proc scan errors (here an awk that always fails), the script must
    # not take the group for gone and exit 0 unsignalled; it escalates to the group's SIGTERM
    # and SIGKILL and, seeing nothing it can trust, exits 1
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..",
                          "scripts", "stop_launch.sh")
    bad = tmp_path / "bin"
    bad.mkdir()
    (bad / "awk").write_text("#!/bin/sh\nexit 2\n")
    (bad / "awk").chmod(0o755)
    env = dict(os.environ, PATH=f"{bad}:{os.environ['PATH']}")
    p = _start(SLEEPER, ignore=True)
    try:
        _wait_status(p)
        r = subprocess.run(["bash", script, str(p.pid), "1"], env=env, timeout=40)
        p.wait(timeout=5)
        assert r.returncode == 1
        assert p.returncode == -signal.SIGTERM
    finally:
        if groups.group_alive(p.pid):
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


class _ExitsDuringTheCheck:
    """A launch leader that exits while stop() looks at its group (issue 216): running when
    polled before groups.group_alive, gone (a zombie, excluded there) after it."""

    def __init__(self):
        self.pid, self.returncode, self.exited = 999999999, None, False

    def poll(self):
        if self.exited and self.returncode is None:
            self.returncode = 0
        return self.returncode


def test_stop_reaps_a_leader_that_exits_while_its_group_is_checked(monkeypatch):
    lead = _ExitsDuringTheCheck()

    def group_alive(pgid):
        lead.exited = True       # it exits now: only its zombie is left, which does not count
        return False

    monkeypatch.setattr(groups, "group_alive", group_alive)
    monkeypatch.setattr(launcher, "_running", lambda pid: False)
    assert launcher.stop([lead], grace=0.1, term_wait=0.1, kill_wait=0.1)
    assert lead.returncode == 0, "stop() said the group was gone but left its leader unreaped"
