#!/usr/bin/env python3
"""The `CI` verdict: ci.yml's aggregator, the one required check (#119).

Every need ran and passed, or was skipped for this event: pass. Otherwise fail, except for a run
the concurrency group cancelled because a newer run of the same head superseded it (a body edit
and `ready`, or two quick events, start two runs of one head and the older is cancelled). That
run passes and names the newer run, which gives the verdict. Without this, the old run's red `CI`
blocked the merge until someone reran it (#111). A run cancelled with no newer run of its head
(cancelled by hand) still fails.

A cancelled run shows here as a need that ended `cancelled`: `cancelled()` reads false in the
always() aggregator itself (#121's run 47304977288).

    RESULTS='["success", ...]' scripts/ci_verdict.py
    (with a cancelled need: GITHUB_REPOSITORY, HEAD_SHA, GITHUB_RUN_ID and GH_TOKEN, for `gh api`)
"""
import json
import os
import subprocess
import sys

NEEDS = 6   # image, pr, queue-build, queue-rust, queue-pure, queue-test


def verdict(results, cancelled, newer):
    """(exit code, why)."""
    if cancelled:
        if newer:
            return 0, (f"superseded: run {newer[-1]}, the newest of this head, gives the "
                       "verdict (this run was cancelled by the concurrency group)")
        return 1, "cancelled, and no newer run of this head gives a verdict: rerun it"
    if len(results) != NEEDS:
        return 1, f"{len(results)} needs reported, {NEEDS} expected"
    bad = [r for r in results if r not in ("success", "skipped")]
    if bad:
        return 1, f"a need ended {', '.join(sorted(set(bad)))}"
    return 0, "every job ran and passed, or was skipped for this event"


def newer(runs, head_sha, run_id):
    """The ids of `runs` (the workflow's runs) of `head_sha` started after run `run_id`."""
    return sorted(r["id"] for r in runs if r["head_sha"] == head_sha and r["id"] > run_id)


def runs_of(repo, head_sha):
    out = subprocess.run(["gh", "api", f"repos/{repo}/actions/workflows/ci.yml/runs?head_sha="
                          f"{head_sha}&per_page=100", "-q", ".workflow_runs"],
                         capture_output=True, text=True, check=True).stdout
    return json.loads(out or "[]")


def main():
    results = json.loads(os.environ["RESULTS"])
    cancelled = "cancelled" in results
    print(f"image, pr, queue-build, queue-rust, queue-pure, queue-test: {results}"
          f"{' (run cancelled)' if cancelled else ''}")
    later = []
    if cancelled:
        sha, run_id = os.environ["HEAD_SHA"], int(os.environ["GITHUB_RUN_ID"])
        later = newer(runs_of(os.environ["GITHUB_REPOSITORY"], sha), sha, run_id)
    code, why = verdict(results, cancelled, later)
    print(why)
    return code


if __name__ == "__main__":
    sys.exit(main())
