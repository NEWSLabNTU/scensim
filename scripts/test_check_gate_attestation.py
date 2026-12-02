"""scripts/check_gate_attestation.py: the PR body's `gate ok` line names the PR head's tree."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "check_gate_attestation.py"
sys.path.insert(0, str(ROOT / "scripts"))
import check_gate_attestation as att  # noqa: E402

SHA = "dc6676e9ea9fc84da4e6c2a47dfe4f26dc215146"
LINE = (f"gate ok {SHA} tree {{tree}} on newslab-118-server 2026-12-03T01:17:59+08:00: build "
        "test check clean; Isaac lane ran (1404 tests); colcon-cargo-ros2 0.5.5")


@pytest.fixture
def repo(tmp_path):
    """A repository with two commits of different trees and a third of the second's tree."""
    def git(*a):
        return subprocess.run(["git", "-C", str(tmp_path), *a], check=True, capture_output=True,
                              text=True).stdout.strip()
    git("init", "-q")
    git("config", "user.email", "t@t")
    git("config", "user.name", "t")
    (tmp_path / "a").write_text("1")
    git("add", "a")
    git("commit", "-qm", "one")
    (tmp_path / "a").write_text("2")
    git("commit", "-qam", "two")
    git("commit", "-q", "--amend", "-m", "two, reworded")
    return tmp_path, git


def run(repo_dir, *args):
    return subprocess.run([sys.executable, str(SCRIPT), *args], cwd=repo_dir,
                          capture_output=True, text=True, check=False)


def test_a_line_naming_the_heads_tree_attests(repo):
    d, git = repo
    head, tree = git("rev-parse", "HEAD"), git("rev-parse", "HEAD^{tree}")
    body = d / "body"
    body.write_text("Fixes the thing.\n\n" + LINE.format(tree=tree[:8]) + "\n")
    r = run(d, "--head", head, "--body-file", str(body))
    assert r.returncode == 0, r.stdout + r.stderr
    assert f"names this head's tree {tree[:8]}" in r.stdout


def test_the_tree_counts_not_the_commit(repo):
    """A reworded commit keeps its tree: the gate of the old commit still attests it."""
    _d, git = repo
    ok, _ = att.verdict(LINE.format(tree=git("rev-parse", "HEAD^{tree}")[:8]),
                        git("rev-parse", "HEAD^{tree}"))
    assert ok


def test_a_line_naming_another_tree_fails_naming_both(repo):
    d, git = repo
    old, head = git("rev-parse", "HEAD~1^{tree}"), git("rev-parse", "HEAD")
    body = d / "body"
    body.write_text(LINE.format(tree=old[:8]))
    r = run(d, "--head", head, "--body-file", str(body))
    assert r.returncode == 1
    assert old[:8] in r.stdout and git("rev-parse", "HEAD^{tree}")[:8] in r.stdout
    assert "FAILED" in r.stdout


def test_no_line_fails_and_a_failed_gate_never_counts(repo):
    _d, git = repo
    tree = git("rev-parse", "HEAD^{tree}")
    for body in ("", "no gate yet", f"gate FAILED {SHA} at test: tree {tree[:8]}"):
        ok, msg = att.verdict(body, tree)
        assert not ok and "no `gate ok" in msg, body


def test_a_draft_needs_no_line_yet(repo):
    _d, git = repo
    ok, msg = att.verdict("", git("rev-parse", "HEAD^{tree}"), draft=True)
    assert ok and "not yet" in msg and "marked ready" in msg


def test_the_line_may_sit_in_a_code_span_or_block(repo):
    _d, git = repo
    tree = git("rev-parse", "HEAD^{tree}")
    for body in (f"`{LINE.format(tree=tree[:8])}`", f"```\n{LINE.format(tree=tree[:8])}\n```"):
        assert att.verdict(body, tree)[0], body


def test_the_event_payload(repo):
    """On pull_request: body, head and draft from GITHUB_EVENT_PATH."""
    d, git = repo
    head, tree = git("rev-parse", "HEAD"), git("rev-parse", "HEAD^{tree}")
    ev = d / "event.json"
    for draft, body, rc in ((False, LINE.format(tree=tree[:8]), 0), (False, None, 1),
                            (True, None, 0)):
        ev.write_text(json.dumps({"pull_request": {"body": body, "draft": draft,
                                                   "head": {"sha": head}}}))
        r = run(d, "--event", str(ev))
        assert r.returncode == rc, (draft, body, r.stdout, r.stderr)


def test_an_unknown_head_is_a_usage_error(repo):
    d, _git = repo
    body = d / "body"
    body.write_text("")
    r = run(d, "--head", "0" * 40, "--body-file", str(body))
    assert r.returncode == 2 and "not a commit here" in r.stderr
