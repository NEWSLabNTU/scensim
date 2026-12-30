"""The strike's direction (scensim #411): which face of the ego's declared box another entity's
box first meets, as a label on outcomes, on box_gap's record, and in confirm's report, so front
and flank strikes are read separately. A label only: no verdict and no search changes.

The traces in data/strike are real, copied verbatim (gzip): four batch slots of task 6 r3's
search (one front strike, one flank strike after the walker had been ahead, one flank strike
without, and record 425cd2bb's), and 425cd2bb's seats repeat 0 (#201 round 4), whose
aeb_ttc never braked (#411). task6_r3_failure_strikes.jsonl is truth.strike over all 606
of r3's batch failures (494 front, 30 flank after ahead, 82 flank never ahead); their traces
(1.3 GB) are not in the repository."""
import collections
import gzip
import json
import shutil
from pathlib import Path

import pytest

from scensim import confirm as C
from scensim import judges
from scensim import truth as T

DATA = Path(__file__).parent / "data" / "strike"
R3 = DATA / "task6_r3_failure_strikes.jsonl"


def trace(name, tmp_path):
    p = tmp_path / name.replace(".gz", "")
    with gzip.open(DATA / name, "rb") as src, open(p, "wb") as dst:
        shutil.copyfileobj(src, dst)
    return T._module("gap_trace").load_trace(p)


@pytest.mark.parametrize("name, label", [
    ("batch_front_156f93e8.truth.jsonl.gz", "front"),
    ("batch_side_after_ahead_406470fb.truth.jsonl.gz", "side_after_ahead"),
    ("batch_side_never_ahead_8c913f0d.truth.jsonl.gz", "side_never_ahead"),
    ("batch_425cd2bb.truth.jsonl.gz", "side_never_ahead"),
    ("seats_425cd2bb_repeat0.gap_trace.jsonl.gz", "side_never_ahead"),
])
def test_a_real_strike_is_labelled_by_the_face_it_comes_through(tmp_path, name, label):
    assert T.strike([trace(name, tmp_path)], "walker") == label


def test_an_entity_the_ego_never_meets_has_no_strike(tmp_path):
    t = trace("batch_front_156f93e8.truth.jsonl.gz", tmp_path)
    assert T.strike([t], "van") is None            # parked beside the road, never met
    assert T.strike([t], "nobody") is None


def test_box_gap_names_the_strike_of_a_failure(tmp_path):
    rec = judges.box_gap_of([trace("seats_425cd2bb_repeat0.gap_trace.jsonl.gz", tmp_path)])
    assert rec["verdict"] == "failed" and rec["closest"]["entity"] == "walker"
    assert rec["closest"]["strike"] == "side_never_ahead"


def test_a_batch_slot_outcome_names_its_strike(tmp_path):
    d = tmp_path / "slot_134_ep0"
    d.mkdir()
    with gzip.open(DATA / "batch_425cd2bb.truth.jsonl.gz", "rb") as src, \
            open(d / "truth.jsonl", "wb") as dst:
        shutil.copyfileobj(src, dst)
    (d / "sample.json").write_text(json.dumps({"id": "425cd2bb"}))
    o = T.slot_outcome(d)["outcome"]
    assert o["failed"] and o["strike"] == "side_never_ahead"


def test_r3_s_failures_by_strike():
    rows = [json.loads(x) for x in R3.read_text().splitlines()]
    assert len(rows) == 606
    assert collections.Counter(r["strike"] for r in rows) == {
        "front": 494, "side_after_ahead": 30, "side_never_ahead": 82}
    assert set(r["strike"] for r in rows) <= set(T.STRIKES)


def r3_confirm(tmp_path, k=3):
    """A confirm opened on r3's failures as a batch's outcomes, each row with its strike."""
    rows = [json.loads(x) for x in R3.read_text().splitlines()]
    out = tmp_path / "outcomes.jsonl"
    out.write_text("".join(json.dumps({"record": r["record"], "outcome": {
        "score": -0.5, "failed": True, "error": False, "strike": r["strike"]}}) + "\n"
        for r in rows))
    recs = tmp_path / "records.jsonl"
    recs.write_text("".join(json.dumps({"id": r["record"], "values": {}}) + "\n" for r in rows))
    return C.open_confirm(out, [recs], tmp_path / "confirms", k=k, pass_sample=0, cid="r3"), rows


def test_confirm_keeps_each_flagged_record_s_strike_and_reports_by_strike(tmp_path):
    d, rows = r3_confirm(tmp_path)
    plan = C.load_plan(d)
    assert plan["strike"] == {r["record"]: r["strike"] for r in rows}
    rep = C.report(d)
    by = rep["by_strike"]
    assert {s: by[s]["flagged"] for s in by} == {
        "front": 494, "side_after_ahead": 30, "side_never_ahead": 82}
    assert all(by[s]["flagged_reproduce"]["of"] == 0 for s in by)   # nothing run yet


def test_the_agreement_by_strike_counts_each_group_s_reproductions(tmp_path):
    out = tmp_path / "outcomes.jsonl"
    labels = {"f1": "front", "f2": "front", "s1": "side_never_ahead"}
    out.write_text("".join(json.dumps({"record": r, "outcome": {
        "score": -0.5, "error": False, "strike": s}}) + "\n" for r, s in labels.items()))
    recs = tmp_path / "records.jsonl"
    recs.write_text("".join(json.dumps({"id": r, "values": {}}) + "\n" for r in labels))
    d = C.open_confirm(out, [recs], tmp_path / "confirms", k=1, pass_sample=0, cid="c")

    class Runner:
        def __call__(self, record, repeat, attempt):
            kind = "failed" if record["id"] in ("f1", "s1") else "passed"
            return {"run_dir": f"/runs/{record['id']}", "sample": {}, "host": "h", "seat": 0,
                    "result": {"verdict": kind, "reason": ""}}
    C.run_confirm(d, Runner())
    rep = C.report(d)
    fr, sd = rep["by_strike"]["front"], rep["by_strike"]["side_never_ahead"]
    assert (fr["flagged"], fr["flagged_reproduce"]["count"], fr["flagged_reproduce"]["of"]) == \
        (2, 1, 2)
    assert (sd["flagged"], sd["flagged_reproduce"]["count"], sd["flagged_reproduce"]["of"]) == \
        (1, 1, 1)
    # the pooled shares are as before
    assert rep["agreement"]["flagged_reproduce"]["count"] == 2


def test_a_confirm_without_strikes_reports_none_by_strike(tmp_path):
    out = tmp_path / "outcomes.jsonl"
    out.write_text(json.dumps({"record": "f1", "outcome": {"score": -0.5, "error": False}})
                   + "\n")
    recs = tmp_path / "records.jsonl"
    recs.write_text(json.dumps({"id": "f1", "values": {}}) + "\n")
    d = C.open_confirm(out, [recs], tmp_path / "confirms", k=1, pass_sample=0, cid="c")
    assert C.report(d)["by_strike"] == {"unlabelled": {
        "flagged": 1, "flagged_reproduce": C._share(0, 0)}}
