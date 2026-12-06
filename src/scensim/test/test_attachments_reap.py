"""Attachments do not outlive their run (#177): each one's process group goes into the seat's
ledger at start and out at stop, it dies with the scensim process that started it, and the next
run on the seat kills any group the ledger still names, reporting it as a leftover."""
import json
import os
import signal
import subprocess
import sys
import time

import pytest

from scensim import attachments as at
from scensim import results

SLEEPER = [sys.executable, "-c", "import time\nwhile True: time.sleep(0.2)"]
STUBBORN = [sys.executable, "-c",
            "import signal, time\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
            "signal.signal(signal.SIGINT, signal.SIG_IGN)\nwhile True: time.sleep(0.2)"]


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    try:   # a zombie is gone
        with open(f"/proc/{pid}/stat") as f:
            return f.read().split(") ")[1][0] != "Z"
    except OSError:
        return False


def gone_within(pid, s):
    deadline = time.time() + s
    while alive(pid) and time.time() < deadline:
        time.sleep(0.05)
    return not alive(pid)


def spawn(argv, run_dir):
    env = {**os.environ, "SCENSIM_RUN_DIR": str(run_dir)}
    return subprocess.Popen(argv, env=env, start_new_session=True, stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def test_the_ledger_names_a_running_attachment_until_it_is_stopped(tmp_path):
    ledger = tmp_path / "seat-0.attachments.json"
    run_dir = tmp_path / "run"
    a = {"name": "walker", "run": SLEEPER, "stop_timeout": 1}
    r = at.start(a, {**os.environ, "SCENSIM_RUN_DIR": str(run_dir)}, run_dir, tmp_path,
                 ledger=ledger)
    rows = json.loads(ledger.read_text())
    assert [(x["name"], x["pgid"], x["run_dir"]) for x in rows] == \
        [("walker", r.proc.pid, str(run_dir))]
    at.stop(r, ledger=ledger)
    assert json.loads(ledger.read_text()) == []


def test_reap_kills_a_leftover_group_and_reports_it(tmp_path):
    ledger = tmp_path / "seat-0.attachments.json"
    old = tmp_path / "old-run"
    p = spawn(SLEEPER, old)
    q = spawn(STUBBORN, old)
    time.sleep(0.3)
    at.ledger_add(ledger, "walker", p.pid, old)
    at.ledger_add(ledger, "context", q.pid, old)
    got = at.reap(ledger, term_wait=1.0)
    p.wait(timeout=5)
    q.wait(timeout=10)
    by = {x["attachment"]: x for x in got}
    assert set(by) == {"walker", "context"}
    assert by["walker"]["signal"] == "TERM" and by["context"]["signal"] == "KILL"
    for x, proc in (("walker", p), ("context", q)):
        assert by[x]["pgid"] == proc.pid and proc.pid in by[x]["pids"]
        assert by[x]["run_dir"] == str(old) and isinstance(by[x]["t_wall"], float)
    assert json.loads(ledger.read_text()) == []


def test_reap_finds_nothing_on_a_clean_seat_and_skips_a_dead_or_reused_group(tmp_path):
    ledger = tmp_path / "seat-0.attachments.json"
    assert at.reap(ledger) == []                       # no ledger yet: checked, none
    dead = spawn([sys.executable, "-c", "pass"], tmp_path / "a")
    dead.wait(timeout=10)
    other = spawn(SLEEPER, tmp_path / "someone-else")  # a live group the ledger did not start
    try:
        at.ledger_add(ledger, "walker", dead.pid, tmp_path / "a")
        at.ledger_add(ledger, "walker", other.pid, tmp_path / "b")   # pgid reused: not ours
        assert at.reap(ledger) == []
        assert alive(other.pid)
    finally:
        other.kill()
        other.wait()


def test_an_attachment_dies_with_the_scensim_process_that_started_it(tmp_path):
    """The orphans of task 6 r3b: `scensim confirm` was killed and its attachments lived on."""
    out = tmp_path / "child.pid"
    code = ("import os, sys, time\nfrom pathlib import Path\nfrom scensim import attachments as at\n"
            f"r = at.start({{'name': 'walker', 'run': {SLEEPER!r}}}, dict(os.environ), "
            f"Path({str(tmp_path / 'run')!r}), Path({str(tmp_path)!r}))\n"
            f"Path({str(out)!r}).write_text(str(r.proc.pid))\n"
            "time.sleep(60)\n")
    parent = subprocess.Popen([sys.executable, "-c", code], env=dict(os.environ))
    deadline = time.time() + 20
    while not out.is_file() and time.time() < deadline:
        time.sleep(0.05)
    child = int(out.read_text())
    try:
        assert alive(child)
        parent.send_signal(signal.SIGKILL)
        parent.wait()
        assert gone_within(child, 5)
    finally:   # never leave the sleeper behind, red or green
        if alive(child):
            os.kill(child, signal.SIGKILL)


def test_a_result_carries_its_leftovers_checked_or_absent():
    base = {"schema": results.SCHEMA, "run_id": "r", "verdict": "passed"}
    assert results.problems({**base, "leftovers": []}) == []
    ok = {"pgid": 7, "pids": [7, 8], "attachment": "walker", "run_dir": "/x", "signal": "KILL",
          "t_wall": 1.5}
    assert results.problems({**base, "leftovers": [ok]}) == []
    assert results.problems(base) == []                    # an older run: not checked
    for bad in ({**ok, "signal": "HUP"}, {**ok, "pids": "7"}, {k: v for k, v in ok.items()
                                                                 if k != "pgid"}):
        assert any("leftovers" in m for m in results.problems({**base, "leftovers": [bad]}))
    r = results.RunResult(run_id="r", verdict="passed", leftovers=[])
    assert r.to_dict()["leftovers"] == []
