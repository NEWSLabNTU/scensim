"""The claim report (testing framework step 6; plan task 9; docs/design/testing-framework.md
section 2.4): the verdict, n, failures, errors by class, the all-harness-failed bracket, the
gates and the system under test, from an opened claim's runs.jsonl.

The canned streams are written by hand; the expected verdicts follow from the spec's rules:
zero-failure n = 59 at p0 0.05, the harness gate void when the one-sided 95 % Clopper-Pearson
lower bound on the harness rate exceeds the cap (0.02), the exchangeability gate at 0.01.
"""
import json

from scensim import claim, claim_report
from test_claim_run import SPEC, opened


def stream(d, kinds=None, n=None, scalars=None, host="host139", seat=0):
    """runs.jsonl for a zero-failure claim at p0 0.05: per index a kind (pass, fail, harness,
    pilot, unattributed, lost), every counted run's scalar from `scalars(i)` (default 1.0),
    run until the claim ends or `n` lines."""
    from scensim_sampler import claimtest
    kinds = kinds or {}
    t = claimtest.Test("zero_failure", 0.05, 0.05, None)
    out, i = [], 0
    while t.state == "open" and (n is None or i < n):
        k = kinds.get(i, "pass")
        outcome = {"pass": "passed", "fail": "failed", "harness": None, "pilot": "pilot",
                   "unattributed": "unattributed", "lost": "unattributed"}[k]
        if outcome is not None:
            t.step(outcome)
        cls = {"harness": "harness", "pilot": "pilot", "unattributed": "unattributed",
               "lost": "unattributed"}.get(k)
        scalar = (scalars(i) if scalars else 1.0) if k in ("pass", "fail") else None
        out.append({"index": i, "record_id": f"rec{i}",
                    "run_dir": None if k == "lost" else f"/r/{i}",
                    "stream": "claim", "host": host, "seat": seat, "unbound": [],
                    "error_class": cls, "robustness": None, "outcome": outcome,
                    "scalar": scalar, "state": t.state, "cells": []})
        i += 1
    (d / "runs.jsonl").write_text("".join(json.dumps(x) + "\n" for x in out))
    return out


def test_holds_with_its_counts(tmp_path):
    d = opened(tmp_path)
    stream(d, kinds={3: "harness"})
    rep = claim_report.report(d)
    assert rep["schema"] == "scensim.claim/1"
    assert rep["verdict"] == "holds" and rep["void_reasons"] == []
    assert rep["n"] == 59 and rep["failures"] == 0
    assert rep["errors"] == {"pilot": 0, "harness": 1, "unattributed": 0}
    assert rep["spec_sha256"] == (d / claim.SHA_FILE).read_text().strip()
    assert rep["system"] == claim.load_opened(d).system
    assert claim_report.report_problems(rep) == []


def test_not_shown_at_the_first_failure(tmp_path):
    d = opened(tmp_path)
    stream(d, kinds={20: "pilot"})
    rep = claim_report.report(d)
    assert rep["verdict"] == "not_shown" and rep["n"] == 21 and rep["failures"] == 1
    assert rep["errors"]["pilot"] == 1


def test_void_on_harness_cap(tmp_path):
    """A zero-failure claim's 59 counted runs plus k harness errors: Clopper-Pearson's one-sided
    95 % lower bound on k of 59 + k is 0.0220 at k = 4, over the 0.02 cap: void, naming the cap;
    0.0133 at k = 3, under it. (The plan's 7 in 299 is 2.3 % observed, but its lower bound,
    0.0110, is under the cap: the gate tests the bound, spec section 2.4.)"""
    from scensim_sampler import gates
    assert gates.cp_lower(4, 63) > 0.02 > gates.cp_lower(3, 62)
    d = opened(tmp_path)
    stream(d, kinds={i: "harness" for i in (3, 17, 30, 44)})
    rep = claim_report.report(d)
    assert rep["verdict"] == "void" and any("harness" in r and "0.02" in r
                                            for r in rep["void_reasons"])
    assert rep["gates"]["harness"]["void"] is True
    # the denominator is every draw the claim ran, counted runs and harness errors (plan, main
    # 7c54d6ce): 59 + 4, not 59
    assert {k: rep["gates"]["harness"]["overall"][k] for k in ("k", "n")} == {"k": 4, "n": 63}
    (tmp_path / "b").mkdir()
    d = opened(tmp_path / "b")
    stream(d, kinds={i: "harness" for i in (3, 17, 30)})
    rep = claim_report.report(d)
    assert rep["verdict"] == "holds" and rep["gates"]["harness"]["void"] is False
    assert {k: rep["gates"]["harness"]["overall"][k] for k in ("k", "n")} == {"k": 3, "n": 62}


def test_bracket(tmp_path):
    """A holding claim with 2 harness errors: counted as failures, it is not shown."""
    d = opened(tmp_path)
    stream(d, kinds={5: "harness", 30: "harness"})
    rep = claim_report.report(d)
    assert rep["verdict"] == "holds" and rep["bracket"] == "not_shown"


def test_bracket_without_harness_is_the_verdict(tmp_path):
    d = opened(tmp_path)
    stream(d)
    assert claim_report.report(d)["bracket"] == "holds"


def test_void_on_gate(tmp_path):
    """A step in the scalars between the halves (1.0, then 3.0 from run 30): the early-late test
    finds it at the 0.01 level: void, reason exchangeability."""
    d = opened(tmp_path)
    stream(d, scalars=lambda i: 1.0 + (i % 3) * 0.01 if i < 30 else 3.0 + (i % 3) * 0.01)
    rep = claim_report.report(d)
    assert rep["verdict"] == "void"
    assert any("exchangeability" in r for r in rep["void_reasons"])
    assert rep["gates"]["exchangeability"]["void"] is True


def test_exchangeable_runs_pass_the_gate(tmp_path):
    import random
    rnd = random.Random(3)
    d = opened(tmp_path)
    stream(d, scalars=lambda i: rnd.gauss(2.0, 0.3))
    rep = claim_report.report(d)
    assert rep["gates"]["exchangeability"]["void"] is False and rep["verdict"] == "holds"


def test_an_open_claim_says_so(tmp_path):
    d = opened(tmp_path)
    stream(d, n=10)
    rep = claim_report.report(d)
    assert rep["verdict"] == "open" and rep["n"] == 10
    assert any("not ended" in p for p in claim_report.report_problems(rep))


def test_refuted_is_explained(tmp_path):
    """A mixture claim refuted: the text names the run, the failures, e and 1/alpha'."""
    from scensim_sampler import claimtest
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC.replace("test: zero_failure", "test: mixture\nbudget: 200"))
    d = claim.open_claim(claim.load_spec(p), tmp_path / "claims")
    t = claimtest.Test("mixture", 0.05, 0.05, 200)
    out = []
    for i in range(6):                       # five failures in six runs refutes at p0 0.05
        o = "failed" if i < 5 else "passed"
        t.step(o)
        out.append({"index": i, "record_id": f"r{i}", "run_dir": f"/r/{i}", "stream": "claim",
                    "host": "h", "seat": 0, "unbound": [], "error_class": None,
                    "robustness": None, "outcome": o, "scalar": -1.0 if o == "failed" else 1.0,
                    "state": t.state, "cells": []})
        if t.state != "open":
            break
    (d / "runs.jsonl").write_text("".join(json.dumps(x) + "\n" for x in out))
    rep = claim_report.report(d)
    assert rep["verdict"] == "refuted"
    text = claim_report.format_report(rep)
    assert f"refuted at run {rep['n']} with {rep['failures']} failures" in text
    assert "threshold 20" in text


def test_problems_name_a_broken_report():
    assert any("verdict" in p for p in claim_report.report_problems({"schema": "scensim.claim/1"}))
    assert claim_report.report_problems([]) != []


def test_the_command_writes_json(tmp_path, monkeypatch, capsys):
    from scensim import claim_run, config
    d = opened(tmp_path)
    stream(d)
    monkeypatch.setattr(config, "find_project", lambda start=None: tmp_path)
    j = tmp_path / "rep.json"
    assert claim_run.main(["report", "simple_p05", "--json", str(j)]) == 0
    assert json.loads(j.read_text())["verdict"] == "holds"
    assert "holds" in capsys.readouterr().out
