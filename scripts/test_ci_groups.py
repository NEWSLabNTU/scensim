"""CI's queue lane runs `just test` in parallel jobs, each `just test only:=<groups>
[shard:=<i>/<n>]` (.github/workflows/ci.yml). The lanes stay in the recipe; these tests keep the
jobs and the recipe's groups from diverging: every group runs in exactly one job, a sharded
group in every shard of its count, and the jobs beside the build only groups that need no
colcon install."""
import os
import re
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent


def recipe_list(name):
    """A bash array of the test recipe: `name=(a b c)`."""
    m = re.search(rf"^    {name}=\(([^)]*)\)$", (ROOT / "justfile").read_text(), re.M)
    assert m, f"no {name}=(...) in the test recipe"
    return m.group(1).split()


def gated_groups():
    """The groups the recipe's lanes are gated on (`if want <group>; then`)."""
    return re.findall(r"^    if want ([a-z-]+); then$", (ROOT / "justfile").read_text(), re.M)


def jobs():
    wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())["jobs"]
    out = {}
    for name in ("queue-build", "queue-rust", "queue-pure", "queue-test"):
        job = wf[name]
        if "strategy" in job:
            m = job["strategy"]["matrix"]
            cells = m.get("include") or [{"only": o} for o in m["only"]]
        else:
            run = "\n".join(s.get("run", "") for s in job["steps"])
            cells = [{"only": o} for o in re.findall(r"^\s*just test only:=(\S+)$", run, re.M)]
        out[name] = [(c["only"].split(","), c.get("shard")) for c in cells]
    return out


def test_every_group_gates_lanes_and_every_gate_is_a_group():
    assert sorted(gated_groups()) == sorted(recipe_list("groups"))
    assert len(set(gated_groups())) == len(gated_groups())
    assert set(recipe_list("pure")) <= set(recipe_list("groups"))


def test_the_queue_jobs_run_every_group_once():
    runs = {}
    for cells in jobs().values():
        for groups, shard in cells:
            for g in groups:
                runs.setdefault(g, []).append(shard)
    assert sorted(runs) == sorted(recipe_list("groups"))
    for g, shards in runs.items():
        if shards == [None]:
            continue
        n = {int(s.split("/")[1]) for s in shards}
        assert len(n) == 1 and None not in shards, (g, shards)
        assert sorted(int(s.split("/")[0]) for s in shards) == list(range(1, n.pop() + 1)), (g, shards)


def test_only_scensim_is_sharded():
    for cells in jobs().values():
        for groups, shard in cells:
            assert shard is None or groups == ["scensim"], (groups, shard)


def test_the_build_job_runs_no_tests():
    """The test jobs wait for the whole build job: a lane in it would delay them all."""
    assert jobs()["queue-build"] == []


def test_the_jobs_beside_the_build_need_no_install():
    for groups, _ in jobs()["queue-pure"]:
        assert set(groups) <= set(recipe_list("pure")), groups


def test_a_docs_only_queue_entry_skips_the_build_and_test_jobs():
    """Issue 272: the image job classifies a merge_group entry (scripts/ci_docs_only.py, the
    queue ref against its base) and every queue job is skipped when it changed only documents;
    `CI` takes a skipped job as passed."""
    wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())["jobs"]
    assert "docs_only" in wf["image"]["outputs"]
    run = "\n".join(s.get("run", "") for s in wf["image"]["steps"])
    assert "scripts/ci_docs_only.py" in run and "merge_group.base_sha" in yaml.safe_dump(wf["image"])
    assert "scripts/check_docs.py" in run   # a docs-only entry still has its documents checked
    for name in ("queue-build", "queue-rust", "queue-pure", "queue-test"):
        assert "image" in wf[name]["needs"], name
        assert "needs.image.outputs.docs_only != 'true'" in wf[name]["if"], name


def run_docs_step(tmp_path, git_script):
    """The image job's classify step, run as CI runs it, against a stub git."""
    wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())["jobs"]
    step = next(s for s in wf["image"]["steps"] if s.get("id") == "docs")
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    (bin_ / "git").write_text("#!/bin/bash\n" + git_script)
    (bin_ / "git").chmod(0o755)
    out, summary = tmp_path / "output", tmp_path / "summary"
    out.write_text("image=x\n")
    env = {"PATH": f"{bin_}:{os.environ['PATH']}", "BASE": "b" * 40, "HEAD_SHA": "h" * 40,
           "GITHUB_OUTPUT": str(out), "GITHUB_STEP_SUMMARY": str(summary)}
    r = subprocess.run(["bash", "-c", step["run"]], cwd=ROOT, env=env, capture_output=True,
                       text=True)
    said = [x for x in out.read_text().splitlines() if x.startswith("docs_only=")]
    return r, said, summary.read_text() if summary.exists() else ""


DIFF = 'if [ "$1" = diff ]; then printf "%s\\n" {}; fi\nexit 0\n'


@pytest.mark.parametrize("paths, want", [
    ("docs/design/architecture.md README.md", "true"),
    ("docs/design/architecture.md justfile", "false"),
])
def test_the_classify_step_says_what_the_entry_changed(tmp_path, paths, want):
    r, said, summary = run_docs_step(tmp_path, DIFF.format(paths))
    assert r.returncode == 0, r.stdout + r.stderr
    assert said == [f"docs_only={want}"], said
    assert ("docs: ok" in summary) == (want == "true"), summary


@pytest.mark.parametrize("git", [
    'if [ "$1" = fetch ]; then echo "fatal: no such commit" >&2; exit 128; fi\nexit 0\n',
    'if [ "$1" = diff ]; then exit 128; fi\nexit 0\n',
])
def test_an_entry_that_cannot_be_diffed_runs_the_whole_lane(tmp_path, git):
    """133: a failed fetch of base_sha (or diff) is never docs-only; the queue jobs run."""
    r, said, summary = run_docs_step(tmp_path, git)
    assert r.returncode == 0, r.stdout + r.stderr
    assert said == ["docs_only=false"], said
    assert "could not diff" in summary, summary


def workflow():
    return yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())


def test_a_queue_run_reads_sccache_and_writes_nothing():
    """#83: a merge_group run's cache entries are scoped to its gh-readonly-queue ref, which no
    later run reads; they only evict main's from the repository's 10 GB. Every job that uses
    sccache is read-only on merge_group and read-write otherwise."""
    jobs = workflow()["jobs"]
    users = [n for n, j in jobs.items()
             if any("sccache-action" in s.get("uses", "") for s in j.get("steps", []))]
    assert users, "no job uses sccache"
    for n in users:
        mode = jobs[n].get("env", {}).get("SCCACHE_GHA_RW_MODE", "")
        assert mode == ("${{ github.event_name == 'merge_group' && 'READ_ONLY' || 'READ_WRITE' }}"), n


def test_a_push_to_main_builds_main_cache_and_nothing_else():
    """#83: the queue's merges start no CI on main, so main's cache, the one queue runs read,
    went stale between nights. A push to main runs the image job (docs-only: nothing to build),
    queue-build and queue-rust (#100: its Rust test build missed 116 of 1160 in every queue
    entry while only queue-build wrote main's scope), in a group of its own that a newer push
    cancels; no other test job, and no `CI` check that could be taken for the queue's."""
    wf = workflow()
    on = wf.get("on", wf.get(True))
    assert on["push"] == {"branches": ["main"]}
    jobs = wf["jobs"]
    assert "push" in yaml.safe_dump(jobs["image"]) and "github.event.before" in yaml.safe_dump(jobs["image"])
    for name in ("queue-build", "queue-rust"):
        assert "github.event_name != 'pull_request'" in jobs[name]["if"], name
        assert "github.event_name != 'push'" not in jobs[name]["if"], name
    for name in ("pr", "queue-pure", "queue-test", "CI"):
        assert "github.event_name != 'push'" in jobs[name]["if"], name
    # queue-rust unpacks the install, so queue-build hands it on for a push too
    handed = [s for s in jobs["queue-build"]["steps"] if s.get("name") in ("Pack the install", "Hand off")]
    assert len(handed) == 2 and not any("push" in s.get("if", "") for s in handed), handed
    group = wf["concurrency"]["group"]
    assert "push" in group and "main-cache" in group
    assert "push" in wf["concurrency"]["cancel-in-progress"]
    # its build job says what it is; on merge_group it is queue-build, as before
    assert jobs["queue-build"]["name"] == "${{ github.event_name == 'push' && 'main cache build' || 'queue-build' }}"
    assert jobs["queue-rust"]["name"] == "${{ github.event_name == 'push' && 'main cache rust' || 'queue-rust' }}"


def _cancels_in_progress(event):
    """ci.yml's `concurrency.cancel-in-progress` for `event`, its `${{ }}` evaluated."""
    expr = str(yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())
               ["concurrency"]["cancel-in-progress"])
    m = re.fullmatch(r"\$\{\{(.*)\}\}", expr.strip())
    if not m:
        return expr.strip().lower() == "true"
    py = (m.group(1).replace("github.event_name", repr(event))
          .replace("||", " or ").replace("&&", " and "))
    return bool(eval(py, {}))  # noqa: S307  ci.yml's own expression, over literals only


def test_a_pull_request_run_is_never_cancelled_in_progress():
    """#119: a newer pull_request run of the same PR (a body edit, `ready`, a push) cancelled the
    running one, whose `CI` then failed or read cancelled: a red required check that blocked the
    merge until rerun (#111). Passing a superseded run instead (#121) let its early success
    stand for an attestation the newer body could fail. So a PR's runs queue: each runs to the
    end and judges its own event; a pending run a newer one replaces is dropped before any job,
    leaving no check. Only a push to main (the build cache) is cancelled in progress."""
    assert not _cancels_in_progress("pull_request")
    assert not _cancels_in_progress("merge_group")
    assert _cancels_in_progress("push")
