""".github/workflows/automerge.yml (docs/design/pr-workflow-and-github-issues.md, the flow, step 3):
a ready PR whose CI has passed is put in the merge queue by the GitHub App's token; a draft
never, nor a PR labelled S-needs-ruling. An auto-merge arm does not do it (issue 273: armed and
green, #16 stayed out of the queue), and the queue takes no PR whose `CI` has not passed, so the
workflow enqueues when CI completes on the PR's current head (CI runs on ready_for_review and
reopened too). No pull_request_target trigger: GitHub's policy for this public repository refuses
it (#153). Its step's script runs here as the runner runs it, against a stub `gh`."""
import json
import stat
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
WF = yaml.safe_load((ROOT / ".github/workflows/automerge.yml").read_text())
STEPS = {s["name"]: s for s in WF["jobs"]["automerge"]["steps"]}
ACT = "Enqueue"
REPO = "NEWSLabNTU/scensim"
HEAD = "a" * 40


def triggers():
    # PyYAML reads the key `on` as True
    return WF.get("on", WF.get(True))


def test_it_runs_only_when_ci_completes():
    # no pull_request_target: refused for this public repository, it left a red startup_failure
    # on every PR (#153)
    on = triggers()
    assert set(on) == {"workflow_run"}
    assert on["workflow_run"] == {"workflows": ["CI"], "types": ["completed"]}


def test_ci_runs_when_a_pr_is_marked_ready_or_reopened():
    # what pull_request_target used to catch: CI's own run on these ends in a workflow_run here
    ci = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())
    types = set(ci.get("on", ci.get(True))["pull_request"]["types"])
    assert {"ready_for_review", "reopened"} <= types


def test_it_runs_none_of_the_prs_code():
    # it runs this repository's default-branch workflow with secrets: it must run none of the
    # PR's code, so it checks nothing out, and reads the PR from the API, not from the event
    assert not any("checkout" in s.get("uses", "") for s in STEPS.values())
    assert WF["permissions"] == {}


def test_it_acts_with_the_app_token():
    tok = STEPS["App token"]
    assert tok["uses"].startswith("actions/create-github-app-token@")
    assert tok["with"] == {"app-id": "${{ vars.SCENSIM_APP_ID }}",
                           "private-key": "${{ secrets.SCENSIM_APP_PRIVATE_KEY }}"}
    assert STEPS[ACT]["env"]["GH_TOKEN"] == "${{ steps.token.outputs.token }}"
    run = STEPS[ACT]["run"]
    assert "enqueuePullRequest" in run and "dequeuePullRequest" not in run
    assert "--auto" not in run


def test_it_takes_a_ci_run_only_of_a_pull_request_that_passed():
    cond = WF["jobs"]["automerge"]["if"]
    assert "github.event.workflow_run.event == 'pull_request'" in cond
    assert "github.event.workflow_run.conclusion == 'success'" in cond


def pr(draft=False, labels=(), state="open", head_repo=REPO, assoc="MEMBER", sha=HEAD):
    return {"number": 9, "node_id": "PR_9", "draft": draft, "state": state,
            "labels": [{"name": n} for n in labels], "author_association": assoc,
            "head": {"sha": sha, "repo": {"full_name": head_repo} if head_repo else None},
            "base": {"repo": {"full_name": REPO}}}


def act(tmp_path, run_sha="", the_pr=None, mutate_rc=0, queued=False):
    """The step against a stub gh: (exit code, the mutations it called, its summary)."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    log = tmp_path / "gh.log"
    log.write_text("")
    (tmp_path / "pr.json").write_text(json.dumps(the_pr or pr()))
    gh = bin_ / "gh"
    gh.write_text(f"""#!/bin/bash
args="$*"
case "$args" in
  "api repos/{REPO}/pulls/9") cat {tmp_path / "pr.json"} ;;
  api\\ graphql*isInMergeQueue*) echo "{"true" if queued else "false"}" ;;
  api\\ graphql*) echo "$args" | grep -oE "(en|de)queuePullRequest" >> {log}; exit {mutate_rc} ;;
  *) echo "unexpected: $args" >&2; exit 99 ;;
esac
""")
    gh.chmod(gh.stat().st_mode | stat.S_IEXEC)
    env = {"PATH": f"{bin_}:/usr/bin:/bin", "GH_TOKEN": "t", "REPO": REPO, "PRS": "9",
           "RUN_SHA": run_sha,
           "GITHUB_STEP_SUMMARY": str(tmp_path / "summary")}
    r = subprocess.run(["bash", "-c", STEPS[ACT]["run"]], env=env, capture_output=True, text=True)
    summary = (tmp_path / "summary").read_text() if (tmp_path / "summary").exists() else ""
    return r.returncode, log.read_text().split(), summary + r.stderr


RUN = dict(run_sha=HEAD)


@pytest.mark.parametrize("kw, want", [
    # CI passed on the PR's head: in the queue
    (dict(RUN), ["enqueuePullRequest"]),
    # a run of a head the PR has moved on from (a push since): its own run will come
    (dict(RUN, run_sha="b" * 40), []),
    # never a draft, a closed PR, or one held for the user's ruling
    (dict(RUN, the_pr=pr(draft=True)), []),
    (dict(RUN, the_pr=pr(state="closed")), []),
    (dict(RUN, the_pr=pr(labels=["P1", "S-needs-ruling"])), []),
    # who: a branch of this repository, by its owner, a member or a collaborator, and nobody else
    (dict(RUN, the_pr=pr(assoc="OWNER")), ["enqueuePullRequest"]),
    (dict(RUN, the_pr=pr(assoc="COLLABORATOR")), ["enqueuePullRequest"]),
    (dict(RUN, the_pr=pr(assoc="CONTRIBUTOR")), []),
    (dict(RUN, the_pr=pr(assoc="FIRST_TIME_CONTRIBUTOR")), []),
    (dict(RUN, the_pr=pr(assoc="NONE")), []),
    # a fork's PR, an outsider's or a member's own (this run holds the App's token, and a
    # fork's branch is outside this repository's rules), or one whose fork is gone
    (dict(RUN, the_pr=pr(head_repo="outsider/scensim", assoc="NONE")), []),
    (dict(RUN, the_pr=pr(head_repo="member/scensim")), []),
    (dict(RUN, the_pr=pr(head_repo="")), []),
])
def test_it_queues_a_ready_green_pr_of_this_repositorys_people_and_nothing_else(tmp_path, kw, want):
    rc, calls, summary = act(tmp_path, **kw)
    assert rc == 0, summary
    assert calls == want, summary


def test_a_refused_enqueue_of_a_pr_already_queued_is_not_a_failure_but_otherwise_is(tmp_path):
    assert act(tmp_path / "a", **RUN, mutate_rc=1, queued=True)[0] == 0
    rc, _, summary = act(tmp_path / "b", **RUN, mutate_rc=1, queued=False)
    assert rc != 0, summary


def test_it_says_why_it_did_nothing(tmp_path):
    _, _, summary = act(tmp_path, **dict(RUN, run_sha="b" * 40))
    assert "head moved" in summary


@pytest.mark.parametrize("run_prs, want", [
    ("[16, 17]", "16 17"),   # the PRs of the run's branch in this repository
    ("[]", ""),              # a fork's run lists none
    ("null", ""),
])
def test_it_finds_the_prs_of_the_ci_run(tmp_path, run_prs, want):
    out = tmp_path / "out"
    out.write_text("")
    env = {"PATH": "/usr/bin:/bin", "RUN_PRS": run_prs,
           "GITHUB_OUTPUT": str(out), "GITHUB_STEP_SUMMARY": str(tmp_path / "summary")}
    r = subprocess.run(["bash", "-c", STEPS["Which PR"]["run"]], env=env, capture_output=True,
                       text=True)
    assert r.returncode == 0, r.stderr
    assert out.read_text() == f"prs={want}\n"


# --- #126: until the App exists (vars.SCENSIM_APP_ID empty), skip cleanly and say so ---------

APP_SET = "vars.SCENSIM_APP_ID != ''"
APP_UNSET = "vars.SCENSIM_APP_ID == ''"


def test_the_automerge_job_runs_only_once_the_app_exists():
    cond = WF["jobs"]["automerge"]["if"]
    assert cond.startswith(APP_SET + " && ("), cond
    assert "pull_request_target" not in cond


def test_without_the_app_one_job_says_automerge_is_disabled_and_passes():
    jobs = WF["jobs"]
    assert set(jobs) == {"automerge", "disabled"}
    off = jobs["disabled"]
    assert off["if"] == APP_UNSET
    assert len(off["steps"]) == 1
    step = off["steps"][0]
    assert "uses" not in step and "secrets." not in json.dumps(off)
    run = step["run"]
    assert "GITHUB_STEP_SUMMARY" in run and "::notice" in run
    assert "SCENSIM_APP_ID" in run and "disabled" in run


def test_the_disabled_message_names_the_enqueue_that_works_here():
    # `gh pr merge --rebase` does not enqueue under this repository's merge queue (#153)
    run = WF["jobs"]["disabled"]["steps"][0]["run"]
    assert "enqueuePullRequest" in run
    assert "gh pr merge" not in run
