"""Confirm (testing framework step 8, task 5; testing-framework.md section 2.6): flagged records
and a sample of passed ones rerun k = 3 times on seats, x/3, reproduced (x >= 1), stable
(x = 3), fixed after 8 passes in a row, the agreement both ways, with a pass sample frozen at
open. A fake runner stands for seats: each call returns the next canned outcome of its record."""
import json
import random

import pytest

from scensim import confirm as C

HARNESS = "The simulator reported a failed frame at 12"     # error_classes.yaml: harness
UNATTRIBUTED = "something nobody named"                      # no rule: unattributed
PILOT = "pilot ego: its reset failed: no answer"             # the ego's pilot: pilot


def result(kind):
    if kind == "passed":
        return {"verdict": "passed", "reason": ""}
    if kind == "failed":
        return {"verdict": "failed", "reason": "the ego's box meets walker"}
    reason = {"harness": HARNESS, "unattributed": UNATTRIBUTED, "pilot": PILOT}[kind]
    return {"verdict": "error", "reason": reason}


class FakeRunner:
    """Seats, canned: `plan` {record id: [kind, ...]} consumed in call order per record."""

    def __init__(self, plan):
        self.plan = {k: list(v) for k, v in plan.items()}
        self.calls = []

    def __call__(self, record, repeat, attempt):
        rid = record["id"]
        self.calls.append((rid, repeat, attempt))
        kind = self.plan[rid].pop(0)
        return {"run_dir": f"/runs/{rid}-{repeat}-{attempt}", "result": result(kind),
                "sample": {}, "host": "h243", "seat": 0}


def records_file(tmp, ids):
    tmp.mkdir(parents=True, exist_ok=True)
    p = tmp / "records.jsonl"
    p.write_text("".join(json.dumps({"id": i, "values": {"v": n}}) + "\n"
                         for n, i in enumerate(ids)))
    return p


def outcomes_file(tmp, failed, passed):
    p = tmp / "out.jsonl"
    rows = [{"record": i, "outcome": {"score": -0.5, "error": False}} for i in failed]
    rows += [{"record": i, "outcome": {"score": 2.0, "error": False}} for i in passed]
    p.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return p


def opened(tmp, failed=("f1",), passed=("p1", "p2", "p3"), pass_sample=2, seed=0, k=3):
    recs = records_file(tmp, list(failed) + list(passed))
    return C.open_confirm(outcomes_file(tmp, failed, passed), [recs], tmp / "confirms",
                          k=k, pass_sample=pass_sample, seed=seed, cid="c1")


def test_x_of_k(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)
    C.run_confirm(d, FakeRunner({"f1": ["failed", "passed", "failed"]}))
    r = C.report(d)["flagged"]["records"]["f1"]
    assert (r["x"], r["k"], r["reproduced"], r["stable"]) == (2, 3, True, False)


def test_unattributed_does_not_reproduce(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)
    C.run_confirm(d, FakeRunner({"f1": ["unattributed"] * 3}))
    r = C.report(d)["flagged"]["records"]["f1"]
    assert r["x"] == 0 and not r["reproduced"] and r["outcomes"] == ["unattributed"] * 3


def test_a_pilot_error_reproduces(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)
    C.run_confirm(d, FakeRunner({"f1": ["pilot", "passed", "passed"]}))
    assert C.report(d)["flagged"]["records"]["f1"]["x"] == 1


def test_any_non_pass_breaks_fixed():
    seq = ["passed"] * 7 + ["unattributed"] + ["passed"] * 8
    assert C.fixed_after(seq) == len(seq) - 1             # the second run of 8, not the first
    assert C.fixed_after(["passed"] * 7 + ["harness"] + ["passed"] * 7) is None
    assert C.fixed_after(["passed"] * 8) == 7


def test_until_fixed_stops_at_a_failure_or_eight_passes(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)
    seq = ["passed"] * 7 + ["unattributed"] + ["passed"] * 8
    got = C.until_fixed(d, "f1", FakeRunner({"f1": list(seq)}))
    assert got["fixed"] is True and got["runs"] == 16 and got["stream"] == "confirm"
    d2 = opened(tmp_path / "b", passed=(), pass_sample=0)
    got = C.until_fixed(d2, "f1", FakeRunner({"f1": ["passed"] * 3 + ["failed"]}))
    assert got["fixed"] is False and got["reproduced"] is True and got["runs"] == 4


def test_harness_rerun(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)
    fake = FakeRunner({"f1": ["harness", "failed", "harness", "harness", "harness", "passed"]})
    C.run_confirm(d, fake)
    assert [c[1:] for c in fake.calls] == [(0, 0), (0, 1), (1, 0), (1, 1), (1, 2), (2, 0)]
    r = C.report(d)["flagged"]["records"]["f1"]
    assert r["outcomes"] == ["failed", "void", "passed"] and r["void"] == 1
    assert (r["x"], r["k"]) == (1, 2)                     # a void slot is not judged
    lines = [json.loads(x) for x in (d / C.RUNS).read_text().splitlines()]
    assert len(lines) == 6 and all(x["stream"] == "confirm" for x in lines)
    assert {x["host"] for x in lines} == {"h243"} and {x["seat"] for x in lines} == {0}


def test_pass_sample_frozen(tmp_path):
    d = opened(tmp_path, pass_sample=2)
    plan = json.loads((d / C.PLAN).read_text())
    assert len(plan["pass_sample"]["ids"]) == 2 and plan["pass_sample"]["seed"] == 0
    C.run_confirm(d, FakeRunner({i: ["passed"] * 3 for i in ("f1", "p1", "p2", "p3")}))
    plan["pass_sample"]["ids"] = ["p1", "p3"]
    (d / C.PLAN).write_text(json.dumps(plan))
    with pytest.raises(C.ConfirmRefused, match="sha256"):
        C.run_confirm(d, FakeRunner({}))


def test_the_pass_sample_is_drawn_at_open_from_its_seed(tmp_path):
    a = opened(tmp_path / "a", passed=tuple(f"p{i}" for i in range(30)), pass_sample=5, seed=7)
    b = opened(tmp_path / "b", passed=tuple(f"p{i}" for i in range(30)), pass_sample=5, seed=7)
    c = opened(tmp_path / "c", passed=tuple(f"p{i}" for i in range(30)), pass_sample=5, seed=8)
    ids = [json.loads((x / C.PLAN).read_text())["pass_sample"]["ids"] for x in (a, b, c)]
    assert ids[0] == ids[1] and ids[0] != ids[2]


def test_open_refuses_a_record_it_cannot_find_and_a_reused_id(tmp_path):
    recs = records_file(tmp_path, ["f1"])
    out = outcomes_file(tmp_path, ["f1", "f2"], [])
    with pytest.raises(C.ConfirmRefused, match="f2"):
        C.open_confirm(out, [recs], tmp_path / "confirms", k=3, pass_sample=0, seed=0, cid="x")
    opened(tmp_path, passed=(), pass_sample=0)
    with pytest.raises(C.ConfirmRefused, match="already opened"):
        opened(tmp_path, passed=(), pass_sample=0)


def test_a_pass_sample_larger_than_the_passes_is_refused(tmp_path):
    with pytest.raises(C.ConfirmRefused, match="pass sample"):
        opened(tmp_path, passed=("p1",), pass_sample=2)


def test_agreement_both_ways(tmp_path):
    d = opened(tmp_path, failed=("f1", "f2"), passed=("p1", "p2"), pass_sample=2)
    C.run_confirm(d, FakeRunner({"f1": ["failed"] * 3, "f2": ["passed"] * 3,
                                 "p1": ["passed", "failed", "passed"], "p2": ["passed"] * 3}))
    rep = C.report(d)
    assert rep["schema"] == "scensim.confirm/1"
    fl, ps = rep["agreement"]["flagged_reproduce"], rep["agreement"]["passed_fail_on_seats"]
    assert (fl["count"], fl["of"], fl["share"]) == (1, 2, 0.5)
    assert (ps["count"], ps["of"], ps["share"]) == (1, 2, 0.5)
    assert fl["bound"] == ps["bound"] == "one-sided 95 % upper (clopper-pearson)"
    assert 0.5 < fl["upper"] < 1.0 and "interval" not in fl


def test_the_miss_rate_bound_is_one_sided():
    """The plan's number: none of 20 sampled passes failing on seats bounds the miss rate at
    0.139 (one-sided 95 %, Clopper-Pearson: 1 - 0.05^(1/20))."""
    assert abs(C.upper_bound(0, 20) - (1 - 0.05 ** (1 / 20))) < 1e-12
    assert round(C.upper_bound(0, 20), 3) == 0.139
    assert C.upper_bound(20, 20) == 1.0 and C.upper_bound(0, 0) is None


def test_a_run_of_another_system_is_refused(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)

    class TwoSystems(FakeRunner):
        def __call__(self, record, repeat, attempt):
            out = super().__call__(record, repeat, attempt)
            out["result"]["provenance"] = {"swb": f"commit{repeat}"}
            return out
    with pytest.raises(C.ConfirmRefused, match="scensim"):
        C.run_confirm(d, TwoSystems({"f1": ["passed"] * 3}))


def test_resume_runs_only_the_slots_left(tmp_path):
    d = opened(tmp_path, passed=(), pass_sample=0)

    class Stops(FakeRunner):
        def __call__(self, record, repeat, attempt):
            if repeat == 2:
                raise KeyboardInterrupt
            return super().__call__(record, repeat, attempt)
    with pytest.raises(KeyboardInterrupt):
        C.run_confirm(d, Stops({"f1": ["failed", "failed"]}))
    fake = FakeRunner({"f1": ["passed"]})
    C.run_confirm(d, fake)
    assert fake.calls == [("f1", 2, 0)]
    assert C.report(d)["flagged"]["records"]["f1"]["outcomes"] == ["failed", "failed", "passed"]


def test_confirm_acceptance(tmp_path):
    """Seed 0. A mode still failing with chance 1/3 is called fixed in at most 0.05 of 10^4
    regressions (expected (2/3)^8 = 0.039); the x/3 counts over 50 records with chances 0, 1/3
    and 1 match a hand count of the canned outcomes."""
    rng = random.Random(0)
    called = 0
    for _ in range(10_000):
        seq = []
        while True:
            seq.append("failed" if rng.random() < 1 / 3 else "passed")
            if seq[-1] == "failed" or C.fixed_after(seq) is not None:
                break
        called += C.fixed_after(seq) is not None
    assert called / 10_000 <= 0.05
    assert abs(called / 10_000 - (2 / 3) ** 8) < 0.01

    chances = [0.0] * 17 + [1 / 3] * 17 + [1.0] * 16
    ids = [f"f{i:02d}" for i in range(50)]
    canned = {i: ["failed" if rng.random() < p else "passed" for _ in range(3)]
              for i, p in zip(ids, chances)}
    d = opened(tmp_path, failed=tuple(ids), passed=(), pass_sample=0)
    C.run_confirm(d, FakeRunner(canned))
    rep = C.report(d)["flagged"]
    hand = {i: sum(o == "failed" for o in canned[i]) for i in ids}
    assert {i: rep["records"][i]["x"] for i in ids} == hand
    assert rep["x_counts"] == {str(x): sum(v == x for v in hand.values()) for x in range(4)}
    assert rep["reproduced"] == sum(v >= 1 for v in hand.values())
    assert rep["stable"] == sum(v == 3 for v in hand.values())


def test_an_archive_flags_its_elites_at_a_score_at_most_zero(tmp_path):
    """Task 1's archive (scensim.archive/1): its elites at a score at most 0 are flagged, an
    errored or passing elite is not; the pass sample comes from the batch's outcomes."""
    arch = tmp_path / "archive.json"
    arch.write_text(json.dumps({"schema": "scensim.archive/1", "system": {"car": "c1"},
                                "pilot": "surrogate", "elites": [
        {"bin": [0, 0], "elite": {"record_id": "f1", "score": -0.4, "error": False}},
        {"bin": [0, 1], "elite": {"record_id": "f2", "score": 0.0, "error": False}},
        {"bin": [1, 1], "elite": {"record_id": "e1", "score": None, "error": True}},
        {"bin": [1, 0], "elite": {"record_id": "q1", "score": 0.7, "error": False}}]}))
    recs = records_file(tmp_path, ["f1", "f2", "e1", "q1", "p1", "p2"])
    out = outcomes_file(tmp_path, [], ["p1", "p2"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="a",
                       outcomes=out)
    plan = json.loads((d / C.PLAN).read_text())
    assert plan["flagged"] == ["f1", "f2"] and plan["source"]["kind"] == "archive"
    assert plan["pass_sample"]["ids"][0] in ("p1", "p2") and plan["system"] == {"car": "c1"}


def test_the_command(tmp_path, capsys):
    recs = records_file(tmp_path, ["f1", "p1"])
    out = outcomes_file(tmp_path, ["f1"], ["p1"])
    rc = C.main(["--confirms", str(tmp_path / "c"), "open", str(out), "--records", str(recs),
                 "--pass-sample", "1", "--id", "cli"])
    assert rc == 0 and "1 flagged, a pass sample of 1" in capsys.readouterr().out
    C.run_confirm(tmp_path / "c" / "cli", FakeRunner({"f1": ["failed"] * 3, "p1": ["passed"] * 3}))
    assert C.main(["--confirms", str(tmp_path / "c"), "report", "cli", "--json"]) == 0
    rep = json.loads(capsys.readouterr().out)
    assert rep["flagged"]["stable"] == 1 and rep["agreement"]["passed_fail_on_seats"]["count"] == 0
    assert C.main(["--confirms", str(tmp_path / "c"), "report", "nope"]) == 2
    from scensim import cli
    assert cli.COMMANDS["confirm"][0] == "scensim.confirm"
