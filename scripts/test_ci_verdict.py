"""#119: the `CI` verdict (scripts/ci_verdict.py, the aggregator's one step in ci.yml).

A pull_request run superseded by a newer run of the same head (a body edit and `ready`, or two
quick events) is cancelled by the concurrency group. GitHub then marks the aggregator's job
cancelled, or under always() runs it on cancelled needs: either way a red `CI` that blocked the
merge until someone reran the old run (#111). So the aggregator runs under always(), and a
cancelled run passes only when a newer run of this head exists to give the verdict; a run
cancelled with none (by hand) still fails, as does any failed or cancelled need otherwise."""
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import ci_verdict as V  # noqa: E402

OK = ["success", "skipped", "success", "success", "skipped", "skipped"]


def test_every_need_passed_or_skipped_passes():
    assert V.verdict(OK, cancelled=False, newer=[])[0] == 0


def test_a_failed_need_fails():
    assert V.verdict(["failure"] + OK[1:], cancelled=False, newer=[])[0] == 1


def test_a_missing_need_fails():
    assert V.verdict(OK[1:], cancelled=False, newer=[])[0] == 1


def test_a_superseded_run_passes_and_names_its_successor():
    code, why = V.verdict(["cancelled"] * 6, cancelled=True, newer=[47304197263])
    assert code == 0 and "47304197263" in why


def test_a_run_cancelled_with_no_successor_fails():
    code, why = V.verdict(["cancelled"] * 6, cancelled=True, newer=[])
    assert code == 1 and "rerun" in why


def test_newer_runs_are_this_heads_later_ones():
    runs = [{"id": 5, "head_sha": "a"}, {"id": 9, "head_sha": "a"}, {"id": 12, "head_sha": "b"},
            {"id": 3, "head_sha": "a"}]
    assert V.newer(runs, "a", 5) == [9]


def test_the_aggregator_runs_on_cancellation_and_asks_the_script():
    wf = yaml.safe_load((HERE.parent / ".github/workflows/ci.yml").read_text())
    job = wf["jobs"]["CI"]
    assert "always()" in str(job["if"]) and "push" in str(job["if"])
    run = "\n".join(s.get("run", "") for s in job["steps"])
    assert "scripts/ci_verdict.py" in run
    assert wf["permissions"].get("actions") == "read"   # to list this head's runs


def test_a_cancelled_need_is_how_a_cancelled_run_shows(monkeypatch):
    """cancelled() read false in the always() aggregator of #121's cancelled run 47304977288,
    whose needs read success, cancelled, then skipped: the script reads the needs."""
    monkeypatch.setenv("RESULTS", '["success", "cancelled", "skipped", "skipped", "skipped", '
                                  '"skipped"]')
    monkeypatch.setenv("HEAD_SHA", "a")
    monkeypatch.setenv("GITHUB_RUN_ID", "5")
    monkeypatch.setenv("GITHUB_REPOSITORY", "o/r")
    monkeypatch.setattr(V, "runs_of", lambda repo, sha: [{"id": 9, "head_sha": "a"}])
    assert V.main() == 0
    monkeypatch.setattr(V, "runs_of", lambda repo, sha: [])
    assert V.main() == 1
