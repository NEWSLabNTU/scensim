""".github/workflows/automerge.yml (docs/design/pr-workflow-and-github-issues.md, the flow, step 3):
a PR marked ready gets auto-merge armed, with rebase, by the GitHub App's token; a draft never,
nor a PR labelled S-needs-ruling, and labelling an armed PR so disarms it. Its steps' scripts run
here as the runner runs them, against a stub `gh`."""
import json
import os
import stat
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
WF = yaml.safe_load((ROOT / ".github/workflows/automerge.yml").read_text())
STEPS = {s["name"]: s for s in WF["jobs"]["automerge"]["steps"]}


def triggers():
    # PyYAML reads the key `on` as True
    return WF.get("on", WF.get(True))


def test_it_runs_on_the_base_branch_code_for_a_pr_marked_ready_or_pushed_to():
    on = triggers()
    assert list(on) == ["pull_request_target"]
    assert {"ready_for_review", "synchronize", "labeled", "unlabeled"} <= set(on["pull_request_target"]["types"])
    # pull_request_target runs the base branch's workflow with secrets: it must run none of the
    # PR's code, so it checks nothing out
    assert not any("checkout" in s.get("uses", "") for s in STEPS.values())
    assert WF["permissions"] == {}


def test_it_reads_who_from_the_event_not_from_the_pr_code():
    env = STEPS["Decide"]["env"]
    assert env["HEAD_REPO"] == "${{ github.event.pull_request.head.repo.full_name }}"
    assert env["BASE_REPO"] == "${{ github.event.pull_request.base.repo.full_name }}"
    assert env["ASSOCIATION"] == "${{ github.event.pull_request.author_association }}"


def test_it_acts_with_the_app_token():
    tok = STEPS["App token"]
    assert tok["uses"].startswith("actions/create-github-app-token@")
    assert tok["with"] == {"app-id": "${{ vars.SCENSIM_APP_ID }}",
                           "private-key": "${{ secrets.SCENSIM_APP_PRIVATE_KEY }}"}
    assert STEPS["Arm or disarm"]["env"]["GH_TOKEN"] == "${{ steps.token.outputs.token }}"
    assert "--rebase" in STEPS["Arm or disarm"]["run"]


BASE = "NEWSLabNTU/scensim"


def decide(tmp_path, action, draft=False, labels=(), label="", state="open", head=BASE,
           assoc="MEMBER"):
    out = tmp_path / "out"
    out.write_text("")
    env = {"PATH": "/usr/bin:/bin", "ACTION": action, "DRAFT": json.dumps(draft), "STATE": state,
           "LABELS": json.dumps(list(labels)), "LABEL": label,
           "HEAD_REPO": head, "BASE_REPO": BASE, "ASSOCIATION": assoc,
           "GITHUB_OUTPUT": str(out), "GITHUB_STEP_SUMMARY": str(tmp_path / "summary")}
    r = subprocess.run(["bash", "-c", STEPS["Decide"]["run"]], env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return dict(ln.split("=", 1) for ln in out.read_text().split())["do"]


@pytest.mark.parametrize("kw, want", [
    (dict(action="ready_for_review"), "arm"),
    (dict(action="synchronize"), "arm"),
    (dict(action="reopened"), "arm"),
    (dict(action="unlabeled", label="S-needs-ruling"), "arm"),
    (dict(action="synchronize", draft=True), "skip"),
    (dict(action="reopened", draft=True), "skip"),
    (dict(action="synchronize", state="closed"), "skip"),
    (dict(action="ready_for_review", labels=["S-needs-ruling"]), "skip"),
    (dict(action="synchronize", labels=["P1", "S-needs-ruling"]), "skip"),
    (dict(action="labeled", label="S-needs-ruling", labels=["S-needs-ruling"]), "disarm"),
    (dict(action="labeled", label="S-needs-ruling", labels=["S-needs-ruling"], draft=True), "skip"),
    (dict(action="labeled", label="P2", labels=["P2"]), "skip"),
    # who: a branch of this repository, by its owner, a member or a collaborator, and nobody else
    (dict(action="ready_for_review", assoc="OWNER"), "arm"),
    (dict(action="ready_for_review", assoc="COLLABORATOR"), "arm"),
    (dict(action="ready_for_review", assoc="CONTRIBUTOR"), "skip"),
    (dict(action="ready_for_review", assoc="FIRST_TIME_CONTRIBUTOR"), "skip"),
    (dict(action="ready_for_review", assoc="NONE"), "skip"),
    # a fork's PR by an outsider: its code would merge once CI passed
    (dict(action="ready_for_review", head="outsider/scensim", assoc="NONE"), "skip"),
    (dict(action="synchronize", head="outsider/scensim", assoc="NONE"), "skip"),
    # a member's own fork: not armed either. pull_request_target hands this run the App's
    # token, and a fork's branch is outside this repository's rules; a member pushes the branch
    # here and opens the PR from it
    (dict(action="ready_for_review", head="member/scensim", assoc="MEMBER"), "skip"),
    # a fork deleted under its PR: no head repository at all
    (dict(action="ready_for_review", head="", assoc="MEMBER"), "skip"),
    # a fork never disarms either: it was never armed by this workflow
    (dict(action="labeled", label="S-needs-ruling", labels=["S-needs-ruling"], head="outsider/scensim", assoc="NONE"), "skip"),
])
def test_it_arms_a_ready_pr_and_nothing_else(tmp_path, kw, want):
    assert decide(tmp_path, **kw) == want


def act(tmp_path, do, merge_rc=0, armed=True):
    """The arm step against a stub gh: (exit code, the gh calls)."""
    bin_ = tmp_path / "bin"
    bin_.mkdir(parents=True)
    log = tmp_path / "gh.log"
    gh = bin_ / "gh"
    gh.write_text(f"""#!/bin/bash
echo "$*" >> {log}
case "$2" in
  merge) exit {merge_rc} ;;
  view) echo {"true" if armed else "false"} ;;
esac
""")
    gh.chmod(gh.stat().st_mode | stat.S_IEXEC)
    env = {"PATH": f"{bin_}:/usr/bin:/bin", "DO": do, "PR": "https://github.com/o/r/pull/9",
           "GH_TOKEN": "t", "GITHUB_STEP_SUMMARY": str(tmp_path / "summary")}
    r = subprocess.run(["bash", "-c", STEPS["Arm or disarm"]["run"]], env=env, capture_output=True, text=True)
    return r.returncode, log.read_text().splitlines()


def test_arm_enables_auto_merge_with_rebase(tmp_path):
    rc, calls = act(tmp_path, "arm")
    assert rc == 0 and calls[0] == "pr merge --auto --rebase https://github.com/o/r/pull/9"


def test_arming_an_armed_pr_is_not_a_failure_but_a_refusal_otherwise_is(tmp_path):
    assert act(tmp_path / "a", "arm", merge_rc=1, armed=True)[0] == 0
    assert act(tmp_path / "b", "arm", merge_rc=1, armed=False)[0] != 0


def test_disarm_disables_auto_merge(tmp_path):
    rc, calls = act(tmp_path / "a", "disarm", armed=False)
    assert rc == 0 and calls[0] == "pr merge --disable-auto https://github.com/o/r/pull/9"
    assert act(tmp_path / "b", "disarm", merge_rc=1, armed=False)[0] == 0
    assert act(tmp_path / "c", "disarm", merge_rc=1, armed=True)[0] != 0
