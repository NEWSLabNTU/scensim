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


SYSTEM = {"car": "c1"}


def explore_archive(tmp, runs, masses=None, system=SYSTEM):
    """An archive as explore writes it (scensim_sampler.archive.save, issue 263: never by hand),
    one parameter descriptor `ttc` in 4 bins over [0, 4); `runs` [(record id, ttc, score)]. With
    `masses` {bin index: mass}, also explore's report (scensim.explore/1) ranking its elites by
    them, as `explore report` does (Archive.ranked)."""
    from scensim_sampler import archive as A
    a = A.Archive((A.Descriptor("ttc", "parameter", 0.0, 4.0, 4, "ttc"),), system, "surrogate")
    for rid, ttc, score in runs:
        a.insert({"record_id": rid, "values": {"ttc": ttc}, "score": score, "error": False,
                  "system": dict(system)})
    tmp.mkdir(parents=True, exist_ok=True)
    arch = tmp / "archive.json"
    A.save(a, arch)
    if masses is None:
        return arch, None
    ranked = a.ranked({(b,): {"mass": m, "se": 0.0} for b, m in masses.items()})
    rep = tmp / "report.json"
    rep.write_text(json.dumps({"schema": "scensim.explore/1", "id": "x", "archive": {
        "system": a.system, "pilot": a.pilot, "ranked": ranked}}))
    return arch, rep


# bins 0..3; f0 fails in bin 0, f2 in bin 2, f3 in bin 3; bin 1's elite passes
RUNS = [("f0", 0.5, -0.2), ("f2", 2.5, -0.1), ("f3", 3.5, 0.0), ("q1", 1.5, 0.7),
        ("w2", 2.6, 0.4)]
MASSES = {0: 0.05, 1: 0.5, 2: 0.3, 3: 0.15}       # by mass: q1 (passes), f2, f3, f0


def test_an_archive_flags_its_elites_at_a_score_at_most_zero(tmp_path):
    """Issue 263: an archive written by explore (its `bins`): the elites at a score at most 0
    are flagged, a passing elite or a beaten run is not; the pass sample comes from the batch's
    outcomes."""
    arch, _ = explore_archive(tmp_path, RUNS)
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1", "p2"])
    out = outcomes_file(tmp_path, [], ["p1", "p2"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="a",
                       outcomes=out)
    plan = json.loads((d / C.PLAN).read_text())
    assert sorted(plan["flagged"]) == ["f0", "f2", "f3"] and plan["source"]["kind"] == "archive"
    assert plan["pass_sample"]["ids"][0] in ("p1", "p2") and plan["system"] == SYSTEM


def test_the_flagged_set_is_at_most_n_by_bin_mass(tmp_path):
    """Issue 263: with explore's report, the flagged set is its ranked failing elites, largest
    bin mass first, cut at --max-flagged; the plan names the report and each one's mass."""
    arch, rep = explore_archive(tmp_path, RUNS, MASSES)
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1", "p2"])
    out = outcomes_file(tmp_path, [], ["p1", "p2"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="a",
                       outcomes=out, ranking=rep)
    plan = json.loads((d / C.PLAN).read_text())
    assert plan["flagged"] == ["f2", "f3", "f0"]
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="b",
                       outcomes=out, ranking=rep, max_flagged=2)
    plan = json.loads((d / C.PLAN).read_text())
    assert plan["flagged"] == ["f2", "f3"]
    assert plan["ranking"]["path"] == str(rep) and len(plan["ranking"]["sha256"]) == 64
    assert plan["ranking"]["mass"] == {"f2": 0.3, "f3": 0.15}



def test_a_never_braking_elite_is_flagged_in_its_named_bin(tmp_path):
    """Issue 257: an archive whose behaviour descriptor names an extra bin (`extra: [never]`):
    a failing run that never braked is the elite of that bin (index 4, after the 4 numeric
    ones), and confirm flags it, with and without explore's ranking (by the mass of its bin's
    parameter part)."""
    from scensim_sampler import archive as A
    a = A.Archive((A.Descriptor("ttc", "parameter", 0.0, 4.0, 4, "ttc"),
                   A.Descriptor("delay", "behaviour", 0.0, 2.0, 4, "brake_onset_delay",
                                extra=("never",))), SYSTEM, "surrogate")
    for rid, ttc, delay, score in (("nv", 0.5, "never", -0.3), ("late", 2.5, 1.9, -0.1),
                                   ("ok", 1.5, 0.2, 0.6)):
        a.insert({"record_id": rid, "values": {"ttc": ttc, "delay": delay}, "score": score,
                  "error": False, "system": dict(SYSTEM)})
    assert [(e["bin"], e["elite"]["record_id"]) for e in a.elites()] == [
        ((0, 4), "nv"), ((1, 0), "ok"), ((2, 3), "late")]
    arch = tmp_path / "archive.json"
    A.save(a, arch)
    ranked = a.ranked({(0,): {"mass": 0.6, "se": 0.0}, (1,): {"mass": 0.3, "se": 0.0},
                       (2,): {"mass": 0.1, "se": 0.0}})
    rep = tmp_path / "report.json"
    rep.write_text(json.dumps({"schema": "scensim.explore/1", "id": "x", "archive": {
        "system": a.system, "pilot": a.pilot, "ranked": ranked}}))
    recs = records_file(tmp_path, ["nv", "late", "ok", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="a",
                       outcomes=out)
    assert sorted(json.loads((d / C.PLAN).read_text())["flagged"]) == ["late", "nv"]
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="b",
                       outcomes=out, ranking=rep, max_flagged=1)
    plan = json.loads((d / C.PLAN).read_text())
    assert plan["flagged"] == ["nv"] and plan["ranking"]["mass"] == {"nv": 0.6}

def test_max_flagged_needs_a_ranking(tmp_path):
    """Issue 263: at most N by bin mass needs explore's ranking; without one, refused (it once
    took the first N in the file's order)."""
    arch, _ = explore_archive(tmp_path, RUNS)
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    with pytest.raises(C.ConfirmRefused, match="ranking"):
        C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, cid="a",
                       outcomes=out, max_flagged=2)
    with pytest.raises(C.ConfirmRefused, match="ranking"):
        C.open_confirm(outcomes_file(tmp_path, ["f0"], ["p1"]), [recs], tmp_path / "confirms",
                       pass_sample=1, cid="b", max_flagged=1)


def test_a_stale_ranking_is_refused(tmp_path):
    """Issue 263: a report whose ranked elite is not its bin's elite in the archive, or whose
    system is not the archive's, is another archive's ranking: refused."""
    _, rep = explore_archive(tmp_path / "old", RUNS, MASSES)
    arch, _ = explore_archive(tmp_path, RUNS + [("f2b", 2.1, -0.9)])     # bin 2's elite moved
    recs = records_file(tmp_path, ["f0", "f2", "f2b", "f3", "q1", "w2", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    with pytest.raises(C.ConfirmRefused, match="f2"):
        C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, cid="a",
                       outcomes=out, ranking=rep)
    _, rep2 = explore_archive(tmp_path / "other", RUNS, MASSES, system={"car": "c2"})
    arch2, _ = explore_archive(tmp_path / "c1", RUNS)
    with pytest.raises(C.ConfirmRefused, match="system"):
        C.open_confirm(arch2, [recs], tmp_path / "confirms", pass_sample=1, cid="b",
                       outcomes=out, ranking=rep2)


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


def test_the_command_takes_a_ranking(tmp_path, capsys):
    """Issue 263: `confirm open <archive> --ranking <explore report> --max-flagged N`."""
    arch, rep = explore_archive(tmp_path, RUNS, MASSES)
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    rc = C.main(["--confirms", str(tmp_path / "c"), "open", str(arch), "--records", str(recs),
                 "--outcomes", str(out), "--ranking", str(rep), "--max-flagged", "1",
                 "--pass-sample", "1", "--id", "cli"])
    assert rc == 0 and "1 flagged, a pass sample of 1" in capsys.readouterr().out
    assert C.load_plan(tmp_path / "c" / "cli")["flagged"] == ["f2"]


def test_a_ranking_that_repeats_a_bin_is_refused(tmp_path):
    """Issue 263 (243's review): a report that names one bin twice and omits another has the
    archive's number of bins but not its bins: another archive's ranking."""
    arch, rep = explore_archive(tmp_path, RUNS, MASSES)
    doc = json.loads(rep.read_text())
    ranked = doc["archive"]["ranked"]
    doc["archive"]["ranked"] = [r for r in ranked if r["bin"] != [0]] + [
        next(r for r in ranked if r["bin"] == [2])]
    rep.write_text(json.dumps(doc))
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    with pytest.raises(C.ConfirmRefused, match="bins"):
        C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, cid="a",
                       outcomes=out, ranking=rep)


def test_the_flagged_order_is_by_mass_whatever_the_report_order(tmp_path):
    """Issue 263 (243's review): confirm orders the ranked elites by (-mass, bin) itself, as
    Archive.ranked does, so an older or edited report's order cannot reorder the flagged set."""
    arch, rep = explore_archive(tmp_path, RUNS, MASSES)
    doc = json.loads(rep.read_text())
    doc["archive"]["ranked"] = list(reversed(doc["archive"]["ranked"]))
    rep.write_text(json.dumps(doc))
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1"])
    out = outcomes_file(tmp_path, [], ["p1"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, cid="a",
                       outcomes=out, ranking=rep, max_flagged=2)
    assert C.load_plan(d)["flagged"] == ["f2", "f3"]


def _sha256(p):
    import hashlib
    return hashlib.sha256(p.read_bytes()).hexdigest()


def test_open_resolves_a_records_relative_scenario_against_its_file(tmp_path, monkeypatch):
    """#174: explore writes a record's scenario path relative to the record file
    (ex/c0/records.jsonl names ../../cells/a.xosc). Confirm copies the record into the plan, so
    open resolves the path against the file it read, checks the sha256, and stores the absolute
    path; the record's id does not cover the path, so it is unchanged. Replayed from any cwd, the
    plan's record finds its scenario."""
    from scensim import sampled
    batch = tmp_path / "batch"
    (batch / "cells").mkdir(parents=True)
    xosc = batch / "cells" / "a.xosc"
    xosc.write_text("<OpenSCENARIO/>\n")
    ex = batch / "ex" / "c0"
    ex.mkdir(parents=True)
    rec = {"id": "f1", "values": {"v": 0},
           "scenario": {"path": "../../cells/a.xosc", "sha256": _sha256(xosc)}}
    (ex / "records.jsonl").write_text(json.dumps(rec) + "\n")
    d = C.open_confirm(outcomes_file(tmp_path, ["f1"], []), [ex / "records.jsonl"],
                       tmp_path / "confirms", k=3, pass_sample=0, seed=0, cid="c")
    got = C.load_plan(d)["records"]["f1"]
    assert got["id"] == "f1" and got["scenario"]["path"] == str(xosc.resolve())
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)
    assert sampled.replay_scenario(got, tmp_path / "project") == xosc.resolve()


def test_open_refuses_a_relative_scenario_whose_file_changed(tmp_path):
    """#174: found beside its record but with another sha256, the scenario is refused at open,
    naming both, not at the first replay."""
    (tmp_path / "a.xosc").write_text("<OpenSCENARIO/>\n")
    rec = {"id": "f1", "values": {"v": 0},
           "scenario": {"path": "a.xosc", "sha256": "0" * 64}}
    (tmp_path / "records.jsonl").write_text(json.dumps(rec) + "\n")
    with pytest.raises(C.ConfirmRefused, match="a.xosc.*sha256"):
        C.open_confirm(outcomes_file(tmp_path, ["f1"], []), [tmp_path / "records.jsonl"],
                       tmp_path / "confirms", k=3, pass_sample=0, seed=0, cid="c")


def test_open_keeps_a_relative_scenario_it_cannot_find_beside_its_record(tmp_path):
    """A record whose scenario is not beside it (one named against the project) is stored as it
    was: replay looks in the project and the cwd, as before."""
    rec = {"id": "f1", "values": {"v": 0},
           "scenario": {"path": "scenarios/a.xosc", "sha256": "0" * 64}}
    (tmp_path / "records.jsonl").write_text(json.dumps(rec) + "\n")
    d = C.open_confirm(outcomes_file(tmp_path, ["f1"], []), [tmp_path / "records.jsonl"],
                       tmp_path / "confirms", k=3, pass_sample=0, seed=0, cid="c")
    assert C.load_plan(d)["records"]["f1"]["scenario"]["path"] == "scenarios/a.xosc"


# --- issue 234: elites chosen by a truth-fed search ---------------------------------------------

DEBUG_WHY = "elites chosen by a truth-fed search (#225)"


def test_a_debug_ranking_is_replayed_but_marks_the_confirm(tmp_path):
    """The user's ruling (2026-12-07, 133's (b)): confirm may replay elites a debug search chose,
    but they are a biased pick for the sensed pilot, so its plan and report carry debug_source
    and no claim tool cites the report (results.not_evaluable_doc)."""
    from scensim import results
    arch, rep = explore_archive(tmp_path, RUNS, MASSES)
    doc = json.loads(rep.read_text())
    doc.update(debug=True, debug_options=["aeb_ttc_truth_debug"])
    rep.write_text(json.dumps(doc))
    recs = records_file(tmp_path, ["f0", "f2", "f3", "q1", "w2", "p1", "p2"])
    out = outcomes_file(tmp_path, [], ["p1", "p2"])
    d = C.open_confirm(arch, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="a",
                       outcomes=out, ranking=rep)
    plan = json.loads((d / C.PLAN).read_text())
    assert plan["debug_source"] == {"why": DEBUG_WHY}
    r = C.report(d)
    assert r["debug_source"] == {"why": DEBUG_WHY}
    assert results.not_evaluable_doc(r) == f"a debug source: {DEBUG_WHY}"


def test_debug_outcome_rows_mark_the_confirm(tmp_path):
    recs = records_file(tmp_path, ["f1", "p1", "p2"])
    p = tmp_path / "out.jsonl"
    rows = [{"record": "f1", "outcome": {"score": -0.5, "error": False,
                                         "debug": ["aeb_ttc_truth_debug"]}},
            {"record": "p1", "outcome": {"score": 2.0, "error": False}},
            {"record": "p2", "outcome": {"score": 2.0, "error": False}}]
    p.write_text("".join(json.dumps(r) + "\n" for r in rows))
    d = C.open_confirm(p, [recs], tmp_path / "confirms", pass_sample=1, seed=0, cid="o")
    assert json.loads((d / C.PLAN).read_text())["debug_source"] == {"why": DEBUG_WHY}


def test_a_clean_source_leaves_no_mark(tmp_path):
    d = opened(tmp_path)
    assert "debug_source" not in json.loads((d / C.PLAN).read_text())
    assert "debug_source" not in C.report(d)
