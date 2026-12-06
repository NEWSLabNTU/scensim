"""Issue 202: a run whose simple pilot drove on the car's true pose is never cited as an
evaluation. results.not_evaluable says why (None: it may be); the tools that cite runs refuse
such a run, naming it. The fixtures (data/not_evaluable) are shared with the copies of the check
in scensim_sampler and scripts/t3.py, which cannot import scensim."""
import io
import json
import shutil
from pathlib import Path

import pytest

from scensim import results, runs

DATA = Path(__file__).parent / "data" / "not_evaluable"
EXPECTED = {k: v for k, v in json.loads((DATA / "expected.json").read_text()).items()
            if not k.startswith("_")}


@pytest.mark.parametrize("name", sorted(EXPECTED))
def test_each_fixture(name):
    assert results.not_evaluable(DATA / name) == EXPECTED[name]


def test_a_result_already_read_is_used():
    r = {"verdict": "passed", "pose_source": {"ego": "truth_debug", "npc": "sensors"}}
    assert results.not_evaluable(DATA / "clean", r) == (
        "its simple pilot drove on the car's true pose (pose_source truth_debug: ego)")


def test_refuse_names_every_such_run(tmp_path):
    for name in ("clean", "pose", "label"):
        shutil.copytree(DATA / name, tmp_path / name)
    with pytest.raises(results.NotEvaluable) as e:
        results.refuse_not_evaluable([tmp_path / n for n in ("clean", "pose", "label")],
                                     "runs coverage")
    assert str(e.value) == (
        "runs coverage cites no run whose pilot drove on the car's true pose (issue 202); "
        f"leave out: {tmp_path / 'pose'} ({EXPECTED['pose']}); "
        f"{tmp_path / 'label'} ({EXPECTED['label']})")
    results.refuse_not_evaluable([tmp_path / "clean"], "runs coverage")


def test_runs_list_marks_a_truth_fed_run():
    assert runs.verdict_text(json.loads((DATA / "label" / "result.json").read_text()),
                             DATA / "label") == "passed (truth-fed)"
    assert runs.verdict_text(json.loads((DATA / "pose" / "result.json").read_text()),
                             DATA / "pose") == "passed (debug)"
    assert runs.verdict_text(json.loads((DATA / "clean" / "result.json").read_text()),
                             DATA / "clean") == "passed"


def _args(**kw):
    import argparse
    return argparse.Namespace(**kw)


def test_runs_fidelity_refuses_a_truth_fed_run(tmp_path):
    shutil.copytree(DATA / "label", tmp_path / "label")
    with pytest.raises(results.NotEvaluable, match="runs fidelity cites no run"):
        runs.cmd_fidelity(_args(dirs=[str(tmp_path)], json=None), io.StringIO())


def test_runs_coverage_refuses_a_truth_fed_run(tmp_path):
    pytest.importorskip("scensim_sampler")
    shutil.copytree(DATA / "pose", tmp_path / "pose")
    with pytest.raises(results.NotEvaluable, match="runs coverage cites no run"):
        runs.cmd_coverage(_args(dirs=[str(tmp_path)], failure="verdict", catalogue=None, t=None,
                                json=None), io.StringIO())


def _lines_dir(tmp_path, run):
    d = tmp_path / "stream"
    d.mkdir()
    (d / "runs.jsonl").write_text(json.dumps({"index": 0, "run_dir": str(DATA / run)}) + "\n")
    return d


def test_a_confirm_report_refuses_a_truth_fed_run(tmp_path):
    from scensim import confirm
    with pytest.raises(results.NotEvaluable, match="confirm cites no run"):
        confirm.report(_lines_dir(tmp_path, "pose"))


def test_a_claim_report_refuses_a_truth_fed_run(tmp_path):
    pytest.importorskip("scensim_sampler")
    from scensim import claim_report
    with pytest.raises(results.NotEvaluable, match="claim cites no run"):
        claim_report.report(_lines_dir(tmp_path, "label"))


def test_a_search_outcome_refuses_a_truth_fed_run():
    from scensim import search_seats
    with pytest.raises(results.NotEvaluable, match="search cites no run"):
        search_seats.outcome_of(DATA / "debugopt", {}, [], {})


def test_a_claim_draw_refuses_a_truth_fed_run():
    from scensim import claim_run
    with pytest.raises(results.NotEvaluable, match="claim cites no run"):
        claim_run.check_draw(DATA / "pose", None)
    claim_run.check_draw(DATA / "clean", None)
    claim_run.check_draw(None, None)   # a lost draw is the claim's to count, not refused
