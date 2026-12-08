"""Issues 202 and 234: a run whose pilot read any ground truth (its pose, another road user, its
own state; any debug option) is never cited as an evaluation. results.not_evaluable says why (None: it may be); the tools that cite runs refuse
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
        "runs coverage cites no run whose pilot read the ground truth (issues 202, 234); "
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


# --- issue 234: every truth mark, and the JSON documents built from such runs ----------------

def test_every_debug_option_is_a_truth_mark():
    assert set(results.DEBUG_OPTIONS) == {
        "direct_localization", "aeb_ttc_truth_debug", "pilot_truth_pose", "lead_truth_debug",
        "ego_state_truth_debug"}


@pytest.mark.parametrize("doc,want", [
    ({"success_rate": 0.9}, None),
    ({"debug": []}, None),
    ({"debug": ["lead_truth_debug"]}, "a debug run, its pilot read the ground truth "
                                      "(lead_truth_debug)"),
    ({"debug": True}, "a debug report: built from runs whose pilot read the ground truth"),
    ({"debug_source": {"why": "elites chosen by a truth-fed search (#225)"}},
     "a debug source: elites chosen by a truth-fed search (#225)"),
])
def test_a_document_built_from_truth_fed_runs_is_not_evaluable(doc, want):
    """An RL evaluation's JSON (eval_leadbrake, eval_drift), a search's or an explore's report,
    a confirm's report: readable, never cited."""
    assert results.not_evaluable_doc(doc) == want


def test_refuse_a_document_names_it(tmp_path):
    p = tmp_path / "eval.json"
    p.write_text('{"debug": ["ego_state_truth_debug"]}')
    with pytest.raises(results.NotEvaluable) as e:
        results.refuse_not_evaluable_doc(p, "claim")
    assert str(e.value) == (
        f"claim cites no document built from runs whose pilot read the ground truth (issue 234): "
        f"{p} (a debug run, its pilot read the ground truth (ego_state_truth_debug))")
    clean = tmp_path / "clean.json"
    clean.write_text('{"success_rate": 1.0}')
    results.refuse_not_evaluable_doc(clean, "claim")



# issue 259 (133's check, 2026-12-08): a mark need not be one of DEBUG_OPTIONS; another
# simulator's runner writes its own (E1c's esmini runner: aeb_storyboard_truth)
UNLISTED = "aeb_storyboard_truth"


def test_an_unlisted_mark_is_refused_on_a_run():
    assert UNLISTED not in results.DEBUG_OPTIONS
    assert UNLISTED in results.not_evaluable(".", {"verdict": "passed", "debug": [UNLISTED]})


def test_an_unlisted_mark_is_refused_on_a_document():
    assert UNLISTED in results.not_evaluable_doc({"debug": [UNLISTED]})


def test_a_debug_coverage_report_is_refused():
    rep = {"schema": "scensim.coverage/1", "debug": True, "debug_options": [UNLISTED]}
    assert results.not_evaluable_doc(rep)
