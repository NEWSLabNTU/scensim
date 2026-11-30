"""Issue 218: `scensim stack --foreground` started by a script. A command started with `&` in a
non-interactive shell has SIGINT ignored, and an ignored signal stays ignored across exec and
into every child. Real processes, CPU only, a few seconds each."""
import os
import signal
import subprocess
import sys
import textwrap
import time

# run_foreground on ``child`` in a process started with SIGINT ignored, as `cmd &` in a script
HARNESS = textwrap.dedent("""
    import sys
    from scensim.stack_cli import run_foreground
    print("up", flush=True)
    rc = run_foreground(sys.argv[1:], None, sys.stdout, grace=2.0)
    print(f"rc {rc}", flush=True)
    sys.exit(rc)
""")


def _harness(child, tmp_path):
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    out = open(tmp_path / "harness.out", "w")
    p = subprocess.Popen([sys.executable, "-c", HARNESS, *child], env=env, stdout=out,
                         stderr=subprocess.STDOUT, start_new_session=True,
                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    deadline = time.time() + 10
    while "up" not in (tmp_path / "harness.out").read_text() and time.time() < deadline:
        time.sleep(0.05)
    return p


def _child_pid(harness):
    deadline = time.time() + 10
    while time.time() < deadline:
        kids = subprocess.run(["pgrep", "-P", str(harness.pid)], capture_output=True,
                              text=True).stdout.split()
        if kids:
            return int(kids[0])
        time.sleep(0.05)
    raise AssertionError("run_foreground started no child")


def _gone(pid, within):
    deadline = time.time() + within
    while time.time() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.05)
    return False


def _reap(*pids):
    for pid in pids:
        try:
            os.killpg(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass


def test_sigint_stops_a_foreground_stack_started_with_sigint_ignored(tmp_path):
    h = _harness(["sleep", "60"], tmp_path)
    child = _child_pid(h)
    try:
        os.kill(h.pid, signal.SIGINT)
        assert h.wait(timeout=10) == 130, (tmp_path / "harness.out").read_text()
        assert _gone(child, 5)
    finally:
        _reap(h.pid, child)


def test_the_launch_starts_with_sigint_at_its_default(tmp_path):
    seen = tmp_path / "sigint.txt"
    probe = (f"import signal, time; open({str(seen)!r}, 'w').write("
             "str(signal.getsignal(signal.SIGINT))); time.sleep(60)")
    h = _harness([sys.executable, "-c", probe], tmp_path)
    child = _child_pid(h)
    try:
        deadline = time.time() + 10
        while not seen.exists() and time.time() < deadline:
            time.sleep(0.05)
        assert "default_int_handler" in seen.read_text()
    finally:
        _reap(h.pid, child)


def test_the_launch_ends_when_the_foreground_stack_is_killed(tmp_path):
    h = _harness(["sleep", "60"], tmp_path)
    child = _child_pid(h)
    try:
        os.kill(h.pid, signal.SIGKILL)
        h.wait(timeout=5)
        assert _gone(child, 5)
    finally:
        _reap(h.pid, child)


def test_the_normal_stop_signals_the_launch_group_sigint_then_sigterm_then_sigkill(monkeypatch):
    """The ordered stop is unchanged: the death signal is only the fallback when this process
    dies (CLAUDE.md: a launch is stopped by its group, SIGINT first, then SIGTERM)."""
    import io
    import subprocess as sp
    from scensim import stack_cli
    sent = []

    class Proc:
        pid = 4242
        calls = 0

        def wait(self, timeout=None):
            Proc.calls += 1
            if Proc.calls == 1:
                raise KeyboardInterrupt()
            raise sp.TimeoutExpired("launch", timeout)
    monkeypatch.setattr(stack_cli.os, "killpg", lambda pgid, s: sent.append((pgid, s)))
    rc = stack_cli.run_foreground(["x"], {}, io.StringIO(), popen=lambda *a, **k: Proc(),
                                  grace=0.01)
    assert rc == 130
    assert sent == [(4242, signal.SIGINT), (4242, signal.SIGTERM), (4242, signal.SIGKILL)]
