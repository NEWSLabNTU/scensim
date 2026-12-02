"""Issue 156: a pytest that has initialised rclpy must still end on SIGTERM.

`rclpy.init()` installs rclpy's own SIGTERM handler unless told not to, and that handler shuts
the context down without ending the process: a gate or script that stops its tests by SIGTERM
then leaves the pytest running, orphaned. scensim_agent initialises rclpy through
`scensim_agent.ros.init`, with rclpy's signal handlers off, in the library and in its tests."""
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("rclpy")

HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parent / "scensim_agent"
EXIT_WITHIN_S = 10.0

PROBE = '''
import time
from pathlib import Path

import _dds_domain

_dds_domain.take()

from scensim_agent import ros


def test_holds_a_node_and_waits():
    n = ros.RosNode()
    n.start_node("sigterm_probe")
    Path(r"{marker}").write_text("ready")
    time.sleep(120)
'''


def test_a_pytest_holding_an_rclpy_node_ends_on_sigterm(tmp_path):
    marker = tmp_path / "ready"
    (tmp_path / "test_probe.py").write_text(PROBE.format(marker=marker))
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join([str(HERE), str(HERE.parent),
                                         env.get("PYTHONPATH", "")])
    proc = subprocess.Popen([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider",
                             str(tmp_path / "test_probe.py")], env=env, cwd=tmp_path,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            start_new_session=True)
    try:
        deadline = time.monotonic() + 60
        while not marker.exists():
            assert proc.poll() is None, proc.stdout.read().decode()[-2000:]
            assert time.monotonic() < deadline, "the probe never started its node"
            time.sleep(0.2)
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=EXIT_WITHIN_S)
        except subprocess.TimeoutExpired:
            pytest.fail(f"pytest still running {EXIT_WITHIN_S:g} s after SIGTERM "
                        "(rclpy's SIGTERM handler, issue 156)")
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


CALL = re.compile(r"rclpy\.init\(")


def _arguments(text, start):
    """The text of a call's arguments from its opening parenthesis, nested ones and lines
    included."""
    depth, i = 1, start
    while depth and i < len(text):
        depth += {"(": 1, ")": -1}.get(text[i], 0)
        i += 1
    return text[start:i - 1]


def test_no_bare_rclpy_init_in_the_package_or_its_tests():
    """Every rclpy.init in scensim_agent and its tests goes through scensim_agent.ros.init or
    passes signal_handler_options (this file's probe excepted: it names the call it tests)."""
    bad = []
    for f in sorted(list(PACKAGE.rglob("*.py")) + list(HERE.glob("*.py"))):
        if f.name == Path(__file__).name:
            continue
        text = f.read_text()
        for m in CALL.finditer(text):
            if "signal_handler_options" not in _arguments(text, m.end()):
                line = text.count("\n", 0, m.start()) + 1
                bad.append(f"{f.relative_to(HERE.parent)}:{line}: rclpy.init("
                           f"{_arguments(text, m.end())})")
    assert bad == []
