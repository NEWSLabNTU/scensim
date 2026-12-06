"""The claim report (testing framework step 6; docs/design/testing-framework.md section 2.4; plan
task 9).

    scensim claim report <id> [--json <file>]

`report(claim_dir)` reads an opened claim's spec and its stream (runs.jsonl, scensim.claim_run)
and gives the claim's result, schema `scensim.claim/1`:

- **verdict**: `holds`, `not_shown`, `refuted` or `void` (a gate failed; `void_reasons` names
  each), or `open` while the stream has not ended (`report_problems` says so).
- **n** (the counted runs), **failures** (toward holds: every counted run but a pass),
  **failures_refute** (toward refuted: judged failures and pilot errors; section 2.4, each
  verdict counting errors on its conservative side), **errors** by class, **refused** (runs of
  another system, not counted).
- **bracket**: the verdict again with every harness error counted as a failure, so the reader
  sees what the excluded runs could have changed.
- **gates**: the harness gate (`scensim_sampler.gates.harness_gate` over the critical cells and
  the rest, at the claim's cap) and the exchangeability gate (`exchangeability_gate` on the
  counted runs' scalars, one stack per host and seat). Either void makes the claim void; a void
  claim is run again, its tests' alpha untouched.
- **e**: the tests' log e-values at the end (the mixture's), for the text's refuted line.
- **system** and **spec_sha256**: what the claim is about, as it was opened.
"""
import json
import math
from pathlib import Path

from scensim import claim as claimmod
from scensim import claim_run
from scensim import results as resultsmod

SCHEMA = "scensim.claim/1"
VERDICTS = ("holds", "not_shown", "refuted", "void", "open")
CLASSES = ("pilot", "harness", "unattributed")
REST = "(other cells)"


def _replay(spec, lines, harness_as=None):
    tests = claim_run._tests(spec)
    for x in lines:
        o = x.get("outcome")
        if o is None and harness_as and x.get("error_class") == "harness":
            o = harness_as
        if o is not None:
            claim_run._step(tests, o, x.get("cells") or [])
    return tests


def _harness_gate(spec, lines):
    from scensim_sampler import gates   # noqa: PLC0415
    harness, runs = {}, {}
    for x in lines:
        if x.get("refused"):
            continue
        c = (x.get("cells") or [REST])[0]
        runs[c] = runs.get(c, 0) + 1
        harness[c] = harness.get(c, 0) + (x.get("error_class") == "harness")
    if not runs:
        return {"void": False, "cells": {}, "overall": {"k": 0, "n": 0}, "cap": spec.harness_cap}
    g = gates.harness_gate(harness, runs, spec.harness_cap)
    g["cap"] = spec.harness_cap
    k, n = g["overall"]["k"], g["overall"]["n"]
    g["overall"]["lower"] = gates.cp_lower(k, n)
    return g


def _exchangeability_gate(lines):
    from scensim_sampler import gates   # noqa: PLC0415
    stacks = {}
    for x in lines:
        if x.get("outcome") is not None and x.get("scalar") is not None:
            stacks.setdefault(f"{x.get('host')}:{x.get('seat')}", []).append(float(x["scalar"]))
    if not stacks:
        return {"void": False, "tests": [], "note": "no run with a scalar"}
    return gates.exchangeability_gate(stacks)


def report(claim_dir: Path) -> dict:
    """The claim's result (schema scensim.claim/1)."""
    from scensim_sampler import claimtest   # noqa: PLC0415
    d = Path(claim_dir)
    lines = claim_run._lines(d)
    # issue 202: no draw whose pilot drove on the car's true pose is counted
    resultsmod.refuse_not_evaluable([x.get("run_dir") for x in lines], "claim")
    spec = claimmod.load_opened(d)
    tests = _replay(spec, lines)
    state = claim_run._state(tests)
    counted = [x for x in lines if x.get("outcome") is not None]
    errors = {c: sum(x.get("error_class") == c for x in lines) for c in CLASSES}
    rep = {"schema": SCHEMA, "id": spec.id,
           "spec_sha256": (d / claimmod.SHA_FILE).read_text().strip(), "system": spec.system,
           "test": spec.test, "p0": spec.p0, "alpha": spec.alpha,
           "alpha_prime": claimtest.family_alpha(spec.alpha, len(spec.critical_cells)),
           "n": len(counted),
           "failures": sum(x["outcome"] != "passed" for x in counted),
           "failures_refute": sum(x["outcome"] in ("failed", "pilot") for x in counted),
           "errors": errors, "refused": sum(bool(x.get("refused")) for x in lines),
           "tests": {name: {"state": t.state, "n": t.n, "k_hold": t.k_hold,
                            "k_refute": t.k_refute} for name, t in tests.items()},
           "bracket": claim_run._state(_replay(spec, lines, harness_as="failed"))}
    a = rep["alpha_prime"]
    h = tests["headline"]
    rep["e"] = {"log_mixture": float(claimtest.log_mixture_e(h.n, h.k_hold, spec.p0)),
                "log_refute": float(claimtest.log_refute_e(h.n, h.k_refute, spec.p0)),
                "threshold": 1.0 / a}
    hg, xg = _harness_gate(spec, lines), _exchangeability_gate(lines)
    rep["gates"] = {"harness": hg, "exchangeability": xg}
    reasons = []
    if hg["void"]:
        bad = [f"{c} {v['k']} of {v['n']} (lower bound {v['lower']:.4f})"
               for c, v in hg["cells"].items() if v["lower"] > spec.harness_cap]
        if hg["overall"]["n"] and hg["overall"]["lower"] > spec.harness_cap:
            bad.append(f"overall {hg['overall']['k']} of {hg['overall']['n']} "
                       f"(lower bound {hg['overall']['lower']:.4f})")
        reasons.append(f"harness errors over the cap {spec.harness_cap} (one-sided 95 % "
                       f"Clopper-Pearson): {'; '.join(bad)}")
    if xg["void"]:
        bad = [f"{t['name']} p = {t['p']:.4g}" for t in xg["tests"] if t["p"] <= xg["level_each"]]
        reasons.append(f"exchangeability: {'; '.join(bad)} at or below {xg['level_each']:.4g} "
                       "(the runs are not one sample: run the claim again)")
    rep["void_reasons"] = reasons if state != "open" else []
    rep["verdict"] = "open" if state == "open" else ("void" if reasons else state)
    return rep


def format_report(rep: dict) -> str:
    v = rep["verdict"]
    out = [f"claim {rep['id']}: {v}" + (f" ({'; '.join(rep['void_reasons'])})"
                                         if v == "void" else "")]
    e = rep["e"]
    if v == "refuted" or (v == "void" and rep["tests"]["headline"]["state"] == "refuted"):
        out.append(f"  refuted at run {rep['n']} with {rep['failures_refute']} failures "
                   f"(e = {math.exp(e['log_refute']):.1f}, threshold {e['threshold']:g}): the "
                   f"failure rate is above p0 = {rep['p0']} at confidence "
                   f"1 - {rep['alpha_prime']:g}, not an estimate of it")
    out.append(f"  test {rep['test']} at p0 {rep['p0']}, alpha' {rep['alpha_prime']:g}: "
               f"n {rep['n']}, failures {rep['failures']}")
    out.append("  errors: " + ", ".join(f"{c} {rep['errors'][c]}" for c in CLASSES)
               + (f"; refused (another system) {rep['refused']}" if rep["refused"] else ""))
    out.append(f"  bracket (every harness error a failure): {rep['bracket']}")
    hg, xg = rep["gates"]["harness"], rep["gates"]["exchangeability"]
    out.append(f"  harness gate: {'VOID' if hg['void'] else 'ok'} at cap {hg.get('cap')} "
               f"({hg['overall']['k']} of {hg['overall']['n']})")
    out.append(f"  exchangeability gate: {'VOID' if xg['void'] else 'ok'} ("
               + (", ".join(f"{t['name']} p {t['p']:.3g}" for t in xg["tests"])
                  or xg.get("note", "no test")) + ")")
    for name, t in rep["tests"].items():
        if name != "headline":
            out.append(f"  cell {name}: {t['state']}, n {t['n']}, failures {t['k_hold']}")
    out.append(f"  system: {json.dumps(rep['system'], sort_keys=True)}")
    out.append(f"  spec sha256 {rep['spec_sha256']}")
    return "\n".join(out) + "\n"


def report_problems(rep) -> list:
    """Every problem with a claim report, [] when it is complete and consistent."""
    if not isinstance(rep, dict):
        return ["a claim report is a mapping"]
    out = []
    if rep.get("schema") != SCHEMA:
        out.append(f"schema: {rep.get('schema')!r}, not {SCHEMA}")
    v = rep.get("verdict")
    if v not in VERDICTS:
        out.append(f"verdict: {v!r} is not one of {', '.join(VERDICTS)}")
    if v == "open":
        out.append("verdict open: the claim's stream has not ended")
    if v == "void" and not rep.get("void_reasons"):
        out.append("verdict void without a reason")
    for k in ("n", "failures"):
        if not isinstance(rep.get(k), int) or rep.get(k) < 0:
            out.append(f"{k}: {rep.get(k)!r} is not a count")
    errs = rep.get("errors")
    if not (isinstance(errs, dict) and all(isinstance(errs.get(c), int) for c in CLASSES)):
        out.append(f"errors: expected a count for each of {', '.join(CLASSES)}")
    if rep.get("bracket") not in VERDICTS:
        out.append(f"bracket: {rep.get('bracket')!r}")
    if not isinstance(rep.get("gates"), dict):
        out.append("gates: missing")
    if not isinstance(rep.get("system"), dict):
        out.append("system: missing")
    if not isinstance(rep.get("spec_sha256"), str):
        out.append("spec_sha256: missing")
    return out
