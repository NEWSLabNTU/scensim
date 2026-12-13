"""The coverage report: sample records with their outcomes, grouped by category and cell, in
the three layers of survey-vehicle-risk-taxonomy.md section 4 (docs/design/sample-record.md,
"Coverage").

1. Category coverage: which of the catalogue's categories have runs; the uncovered, by name.
2. Condition coverage: per category, the t-wise coverage of its cell attributes' levels.
3. Criticality: per (category, cell), runs, failures and the failure rate with a 95 % interval.
   A cell drawn from a proposal gets the self-normalised estimate.

A cell, or a t-tuple, is covered after `min_runs` (3) judged runs; errors are not judged
(testing-framework.md section 2.8). A run whose ego, the pilot under test, did not take the
record's seed is judged: it enters the rates and the coverage, marked and counted (decision 2).
A run where any other pilot (an NPC's stack pilot) did not take its seed is not the record's
sample: it is counted apart and listed, not judged.

An outcome is `{failed, contact, error, seeds_not_applied, npc_seeds_not_applied, run}`
(seeds_not_applied: some pilot's seed was not applied; npc_seeds_not_applied: a pilot's other
than the ego's). scensim's runs give it from
their result.json; another simulator's runs give it in a JSONL of `{record, outcome}`. Nothing
here needs a simulator.

Weights between categories (exposure, crash frequencies) are the study's input, not this
module's: an overall rate is given only when the catalogue names `exposure:`.

X is not a risk family (acceptance routes and fixtures): its runs are left out of every layer and
counted apart (`non_risk`), and a catalogue may not list an X category.
"""
import itertools
import json
import math
from pathlib import Path

import yaml

from .record import CATEGORY, FAMILIES, NON_RISK

SCHEMA = "scensim.coverage/1"
FAILURE = ("verdict", "contact", "either")
Z = 1.959963984540054   # 95 %
# the weighted (delta-method) interval's coverage of its nominal 95 %, as measured on
# rare-event tests (sample-record.md, section 8, the table; test_coverage holds one): 0.93 to
# 0.94 with light weights, falling as the weights get heavier, 0.61 at the worst. Printed with
# the interval, and each weighted cell shows n_eff/n; under HEAVY every measured case covered
# 0.90 or less
DELTA_COVERAGE = "0.61-0.94 measured at nominal 95 %, lower with heavier weights"
HEAVY = 0.1   # n_eff / n below this: "heavy weights, likely under-covers"
# the plain estimate (092 K7, sample-record.md section 5): what it estimates, and the judged
# count below which its normal interval was measured to under-cover (0.91-0.94 at n = 50)
JOINT = "P(failure and cell) under the base (sample-record.md section 5)"
COND = "P(failure | cell) under the base (sample-record.md section 5)"
SMALL_N = 100
MISSING_SHOWN = 20


class CoverageError(ValueError):
    pass


def wilson(k, n, z=Z):
    """The Wilson score interval for k of n (n may be an effective, non-integer count)."""
    if n <= 0:
        return None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(max(0.0, p * (1 - p) / n + z * z / (4 * n * n))) / d
    return max(0.0, c - h), min(1.0, c + h)


# --- input ----------------------------------------------------------------------------------

def load_catalogue(path):
    """`{categories, cells, t, exposure}` from a catalogue file (format in the spec)."""
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as e:
        raise CoverageError(f"{path}: {e}") from None
    if not isinstance(doc, dict) or doc.get("catalogue") != 1:
        raise CoverageError(f"{path}: `catalogue: 1` (the format's version) is required")
    extra = set(doc) - {"catalogue", "categories", "cells", "t", "exposure", "note"}
    if extra:
        raise CoverageError(f"{path}: unknown {sorted(extra)}")
    cats = doc.get("categories")
    if not isinstance(cats, list) or not cats:
        raise CoverageError(f"{path}: categories is a non-empty list of category ids")
    for c in cats:
        if not isinstance(c, str) or not CATEGORY.match(c):
            raise CoverageError(f"{path}: {c!r} is not R<family>.<category>.<subtype>")
        if _non_risk(c):
            raise CoverageError(f"{path}: {c} is not a risk family's (X): a catalogue lists the "
                                "risk categories only")
    cells = doc.get("cells") or {}
    if not isinstance(cells, dict):
        raise CoverageError(f"{path}: cells is {{category: {{attribute: [levels]}}}}")
    for c, attrs in cells.items():
        if c not in cats:
            raise CoverageError(f"{path}: cells names {c}, which is not in categories")
        if (not isinstance(attrs, dict) or not attrs
                or any(not isinstance(v, list) or not v for v in attrs.values())):
            raise CoverageError(f"{path}: cells.{c}: {{attribute: [level, ...]}}, each non-empty")
    t = doc.get("t", 2)
    if isinstance(t, bool) or not isinstance(t, int) or t < 1:
        raise CoverageError(f"{path}: t is an integer >= 1")
    exposure = doc.get("exposure")
    if exposure is not None:
        if not isinstance(exposure, dict) or not exposure:
            raise CoverageError(f"{path}: exposure is {{category: weight}}")
        for c, w in exposure.items():
            if c not in cats:
                raise CoverageError(f"{path}: exposure names {c}, which is not in categories")
            if isinstance(w, bool) or not isinstance(w, (int, float)) or w < 0:
                raise CoverageError(f"{path}: exposure.{c}: a number >= 0")
    return {"categories": list(cats), "cells": cells, "t": t, "exposure": exposure,
            "path": str(path)}


def outcomes_from_jsonl(path):
    """`[(record, outcome)]` from a JSONL of `{record, outcome}` (another simulator's runs)."""
    out = []
    for i, line in enumerate(Path(path).read_text().splitlines()):
        if not line.strip():
            continue
        row = json.loads(line)
        if not isinstance(row, dict) or "record" not in row or "outcome" not in row:
            raise CoverageError(f"{path}: line {i + 1}: {{record, outcome}}")
        if not isinstance(row["record"], dict):     # issue 200: a runner's row names it by id
            raise CoverageError(f"{path}: line {i + 1}: {{record, outcome}} with the sample "
                                f"record itself, not {type(row['record']).__name__} "
                                f"{str(row['record'])[:16]!r}")
        o = row["outcome"]
        out.append((row["record"], {"failed": bool(o.get("failed")),
                                    "contact": bool(o.get("contact")),
                                    "error": bool(o.get("error")),
                                    "error_kind": o.get("error_kind") if o.get("error") else None,
                                    "seeds_not_applied": bool(o.get("seeds_not_applied")
                                                              or o.get("npc_seeds_not_applied")),
                                    "npc_seeds_not_applied": bool(o.get("npc_seeds_not_applied")),
                                    # the search's score (092 K11): lower is more critical
                                    "score": o.get("score"),
                                    # issue 259: the runner's debug marks (its pilot read the
                                    # ground truth), any name; the report carries them
                                    "debug": sorted(o.get("debug") or ()),
                                    "run": o.get("run") or f"{Path(path).name}:{i + 1}"}))
    return out


def _unbound_pilots(notes):
    """The entities whose pilot seed was not applied, from result.json's `sample.unbound` notes
    ("pilot <entity>: ...", scensim.sampled.applied_seeds). The pilot under test is taken to be
    the entity named `ego`, as scensim's suites name it (scensim.sampled.car_of reads it so); a
    scenario whose ego is named otherwise gets its own unbound runs set apart, not judged: the
    conservative side (139's review)."""
    return {n[len("pilot "):].split(":", 1)[0] for n in notes
            if isinstance(n, str) and n.startswith("pilot ")}


def _judged(o):
    """A run with an outcome the rates take: not an error, and no NPC pilot's seed unapplied."""
    return not o["error"] and not o.get("npc_seeds_not_applied")


def _contact(run_dir: Path) -> bool:
    for f in sorted((run_dir / "contacts").glob("*.json")):
        try:
            if json.loads(f.read_text()).get("contacts"):
                return True
        except (OSError, ValueError, AttributeError):
            continue
    return False


# --- issue 202: runs no evaluation cites ------------------------------------------------------
# A copy of scensim.results.not_evaluable (scensim_sampler does not import scensim), pinned to the same
# fixtures (src/scensim/test/data/not_evaluable): change the two together.

TRUTH_FED_LABEL = "LABEL-truth-fed.md"
_TRUTH_POSE = "its simple pilot drove on the car's true pose"


def not_evaluable(run_dir, result=None):
    """Why the run at ``run_dir`` may not be cited as an evaluation (issues 202, 234), or None: its
    result names a simple pilot on the car's true pose (pose_source truth_debug, debug option
    pilot_truth_pose), any other debug option (its pilot read the ground truth), or a
    LABEL-truth-fed.md lies beside it."""
    d = Path(run_dir)
    if result is None:
        try:
            result = json.loads((d / "result.json").read_text())
        except (OSError, ValueError):
            result = None
    result = result if isinstance(result, dict) else {}
    truth = sorted(e for e, s in (result.get("pose_source") or {}).items()
                   if s == "truth_debug")
    if truth:
        return f"{_TRUTH_POSE} (pose_source truth_debug: {', '.join(truth)})"
    debug = result.get("debug") or ()
    if "pilot_truth_pose" in debug:
        return f"{_TRUTH_POSE} (debug option pilot_truth_pose)"
    if debug:   # issue 234: any debug option, its pilot read the ground truth
        return f"a debug run, its pilot read the ground truth ({', '.join(sorted(debug))})"
    if (d / TRUTH_FED_LABEL).is_file():
        return f"labelled truth-fed ({TRUTH_FED_LABEL}): {_TRUTH_POSE}"
    return None


def outcomes_from_runs(paths):
    """`[(record, outcome)]` from scensim run directories (or directories of them) that hold a
    sample.json; runs without one are skipped. A replay is marked (`replay`): the report keeps
    it out of every layer, since it is the same sample again, and counts it apart."""
    dirs = []
    for p in map(Path, paths):
        if (p / "result.json").is_file():
            dirs.append(p)
        elif p.is_dir():
            dirs += [c for c in sorted(p.iterdir()) if (c / "result.json").is_file()]
        else:
            raise CoverageError(f"{p}: not a run or a directory of runs")
    bad = [(d, why) for d in dirs for why in [not_evaluable(d)] if why]
    if bad:
        raise CoverageError("coverage cites no run whose pilot read the ground truth "
                            "(issues 202, 234); leave out: "
                            + "; ".join(f"{d} ({why})" for d, why in bad))
    out = []
    for d in dirs:
        if not (d / "sample.json").is_file():
            continue
        r = json.loads((d / "result.json").read_text())
        rec = json.loads((d / "sample.json").read_text())
        notes = (r.get("sample") or {}).get("unbound") or []
        # grouped by what the world applied (093 D7): a bound knob's cell value is the value the
        # run's knobs report applied; a run whose knobs did not apply is an error run already
        kb = r.get("knobs") or {}
        if kb.get("ok") and isinstance(rec.get("cell"), dict):
            def applied(a, v):
                e = (kb.get("knobs") or {}).get(a)
                if e is None:
                    return v
                # a knob applied but not read back (issue 095) is its own cell, named so, until
                # the world reports it: not grouped with the confirmed ones (243)
                # so is a weather knob whose CARLA read-back is not judged (issue 171)
                if ((e.get("surface_map") or {}).get("read") == "unverified"
                        or e.get("weather_read") == "unverified"):
                    return f"{e['value']} (unverified)"
                return e["value"]
            rec = dict(rec, cell={a: applied(a, v) for a, v in rec["cell"].items()})
        out.append((rec, {"failed": r.get("verdict") == "failed", "contact": _contact(d),
                          "error": r.get("verdict") == "error",
                          # why, as a class (scensim's result `error.kind`, roadmap 092 K4);
                          # a result from before it names none
                          "error_kind": ((r.get("error") or {}).get("kind") or "unknown")
                          if r.get("verdict") == "error" else None,
                          "seeds_not_applied": bool(_unbound_pilots(notes)),
                          # a pilot other than the ego, the pilot under test: not the record's
                          # sample, kept out of the rates (133's call on 139's review of T10)
                          "npc_seeds_not_applied": bool(_unbound_pilots(notes) - {"ego"}),
                          "replay": bool(r.get("replay")), "run": d.name}))
    return out


# --- the report -----------------------------------------------------------------------------

def _failed(o, failure):
    if failure == "verdict":
        return o["failed"]
    if failure == "contact":
        return o["contact"]
    return o["failed"] or o["contact"]


def _cell_key(cell):
    return tuple(sorted((str(k), str(v)) for k, v in (cell or {}).items()))


def _rate(rows, failure):
    """`{n, failures, rate, interval, weighted, n_eff}` or `{refused: why}` for one group's
    judgeable rows."""
    if not rows:
        return {"n": 0, "failures": 0, "rate": None, "interval": None, "weighted": False}
    props = {((r.get("proposal") or {}).get("id"), (r.get("base") or {}).get("id"))
             for r, _ in rows}
    weighted = {r.get("proposal") is not None for r, _ in rows}
    k = sum(_failed(o, failure) for _, o in rows)
    n = len(rows)
    if weighted == {False}:
        return {"n": n, "failures": k, "rate": k / n, "interval": wilson(k, n),
                "weighted": False, "estimand": COND}
    if len(weighted) > 1:
        return {"n": n, "failures": k, "refused": "weighted and unweighted runs in one cell; "
                                                  "their rates are not blended"}
    if len(props) > 1:
        return {"n": n, "failures": k,
                "refused": "runs from more than one proposal or base: "
                           + ", ".join(sorted(f"{p}/{b}" for p, b in props))}
    hashes = {(r.get("proposal") or {}).get("sha256") for r, _ in rows}
    if len(hashes) > 1:
        return {"n": n, "failures": k,
                "refused": f"runs from more than one proposal: {next(iter(props))[0]} with "
                           f"{len(hashes)} hashes"}
    stages = {json.dumps(r.get("search"), sort_keys=True) for r, _ in rows}
    s0 = rows[0][0].get("search")
    if len(stages) == 1 and s0 and s0.get("stage") == "fresh":
        # a search's fresh stage (092 K11): exact weights (search.normaliser carries the
        # constraints' constants), so the plain estimator, as the search reports it; the
        # constants' own error is in the search's report, not here
        from .search import plain_estimate
        e = plain_estimate([float(r["log_weight"]) for r, _ in rows], s0["normaliser"],
                           [_failed(o, failure) for _, o in rows], 0.0)
        return {"n": n, "failures": k, "rate": e["p"],
                "interval": None if e["interval"] is None else tuple(e["interval"]),
                "interval_method": e["interval_method"], "weighted": True,
                "n_eff": e["n_eff"], "n_eff_share": e["n_eff"] / n,
                "heavy_weights": e["n_eff"] / n < HEAVY,
                "proposal": next(iter(props))[0], "approximate": True,
                # search.normaliser is against the full base: the joint (issue 311)
                "estimand": JOINT}
    lw = [float(r["log_weight"]) for r, _ in rows]
    top = max(lw)
    w = [math.exp(x - top) for x in lw]   # in log space: a small weight does not underflow
    f = [1.0 if _failed(o, failure) else 0.0 for _, o in rows]
    sw, sw2 = sum(w), sum(x * x for x in w)
    p = sum(wi * fi for wi, fi in zip(w, f)) / sw
    n_eff = sw * sw / sw2   # Kish: a diagnostic of the weights, not the interval's count
    if k == 0:
        # nothing seen: the delta variance is 0; Wilson on n_eff, conservative, as the bound
        interval, method = wilson(0.0, n_eff), "wilson-kish (no failures: an upper bound)"
    else:
        # the delta-method variance of the self-normalised estimate, sum w^2 (f-p)^2 / (sum w)^2:
        # the estimator's real spread (Kish's n_eff ignores that a rare-event proposal ties w to
        # f, and gave intervals ~8x too wide; 243). It can under-cover at small n: measured
        # 0.89-0.93 for 50-5000 draws on an N(0,1) tail from N(2,1) (sample-record.md, 8)
        se = math.sqrt(sum(wi * wi * (fi - p) ** 2 for wi, fi in zip(w, f))) / sw
        interval = (max(0.0, p - Z * se), min(1.0, p + Z * se))
        method = f"delta (normal; approximate, {DELTA_COVERAGE})"
    return {"n": n, "failures": k, "rate": p, "interval": interval, "interval_method": method,
            "weighted": True, "n_eff": n_eff, "n_eff_share": n_eff / n,
            "heavy_weights": n_eff / n < HEAVY,
            "proposal": next(iter(props))[0], "approximate": True, "estimand": COND}


def _plain_key(r):
    # one batch: one scenario's draws, so one category's, from one proposal and base
    return json.dumps([r.get("category"), r["proposal"], r.get("base")], sort_keys=True)


def _plain_batches(items):
    """{(category, proposal, base): (every draw, judged draws)} over the report's records drawn
    with normaliser 1, across every cell of the category: a cell's plain joint divides by these,
    never by the cell's own draws (issue 232: that estimates P(F, c) / q(c))."""
    out = {}
    for r, o in items:
        if r.get("proposal") is None or r.get("normaliser") != 1 or r.get("search") is not None:
            continue
        a, j = out.get(_plain_key(r), (0, 0))
        out[_plain_key(r)] = (a + 1, j + _judged(o))
    return out


def _plain_cell(rows):
    """The plain path's condition (sample-record.md section 5): every draw of the cell, errors
    too, from one proposal (one hash), with normaliser 1, not a search's."""
    return (bool(rows)
            and all(r.get("proposal") is not None and r.get("normaliser") == 1
                    and r.get("search") is None for r, _ in rows)
            and len({_plain_key(r) for r, _ in rows}) == 1)


def _plain_mean(w, f, n=None):
    """sum(w f) / n and its normal 95 % interval, p +- 1.96 s / sqrt(n), s the sample deviation
    of w f over the n draws (the batch's: those outside the cell count as 0; issue 232); (p,
    (low, high) or None, clipped ends)."""
    y = [wi * fi for wi, fi in zip(w, f)]
    n = len(y) if n is None else n
    y += [0.0] * (n - len(y))
    p = sum(y) / n
    if n < 2:
        return p, None, []
    s = math.sqrt(sum((v - p) ** 2 for v in y) / (n - 1))
    lo, hi = p - Z * s / math.sqrt(n), p + Z * s / math.sqrt(n)
    clipped = (["0"] if lo < 0 else []) + (["1"] if hi > 1 else [])
    return p, (max(0.0, lo), min(1.0, hi)), clipped


def _weight(r):
    lw = float(r["log_weight"])
    return math.exp(lw) if lw < 709 else math.inf


def _plain_rate(judged, rows, failure, batch):
    """The plain joint P(failure and cell) of a cell, over the batch's every draw from the
    proposal (every cell's; N): (sum over the cell's judged runs of w f + sum over its runs
    without an outcome, its errors and NPC-unbound runs, of w r) / N, r the cell's own failure share
    sum w f / sum w over its judged runs (an error's cell is known, so it is filled in from its
    own cell only; 139). With none of those it is sum w f / N; beside it, when the cell has some,
    the bracket over the same N: those as passes, then as failures, which p lies within
    (sample-record.md section 5; 092 K7; issue 232)."""
    n_all, n_judged = batch
    w = [_weight(r) for r, _ in judged]
    f = [1.0 if _failed(o, failure) else 0.0 for _, o in judged]
    n, k = len(judged), int(sum(f))
    judged_ids = {id(o) for _, o in judged}
    w_missing = [_weight(r) for r, o in rows if id(o) not in judged_ids]
    share = (sum(wi * fi for wi, fi in zip(w, f)) / sum(w)) if n and sum(w) > 0 else 0.0
    out = {"n": n, "draws": len(rows), "batch_draws": n_all, "batch_judged": n_judged,
           "failures": k, "weighted": True, "estimator": "plain",
           "estimand": JOINT, "proposal": rows[0][0]["proposal"]["id"], "approximate": True,
           "small_n": n < SMALL_N}
    if n:
        sw, sw2 = sum(w), sum(x * x for x in w)
        n_eff = sw * sw / sw2 if sw2 > 0 else 0.0
        p, iv, clipped = _plain_mean(w + w_missing, f + [share] * len(w_missing), n_all)
        if k == 0:
            # nothing seen: s is 0; Wilson on Kish's count of the judged weights, conservative
            iv, method = wilson(0.0, n_eff), ("wilson-kish (no failures: an upper bound; the "
                                              "plain estimate is 0)")
        elif iv is None:
            method = "plain: one judged run, no interval"
        else:
            method = ("plain (sum w f over the batch's n, normaliser 1"
                      + ("; the cell's runs without an outcome at its failure share"
                         if w_missing else "") + "; normal 95 %, approximate"
                      + "".join(f"; clipped at {c}" for c in clipped) + ")")
        out.update({"rate": p, "interval": iv, "interval_method": method, "n_eff": n_eff,
                    "n_eff_share": n_eff / n, "heavy_weights": n_eff / n < HEAVY})
    else:
        out.update({"rate": None, "interval": None,
                    "interval_method": "plain: no judged run in the cell; the bracket only",
                    "n_eff": 0.0,
                    "n_eff_share": None, "heavy_weights": False})
    if len(rows) > n:
        wa = [_weight(r) for r, _ in rows]
        lo_f = [(1.0 if _failed(o, failure) else 0.0) if id(o) in judged_ids else 0.0
                for _, o in rows]
        hi_f = [(1.0 if _failed(o, failure) else 0.0) if id(o) in judged_ids else 1.0
                for _, o in rows]
        plo, ivlo, _ = _plain_mean(wa, lo_f, n_all)
        phi, ivhi, _ = _plain_mean(wa, hi_f, n_all)
        out["bracket"] = {"low": plo, "high": phi,
                          "interval": None if ivlo is None else (ivlo[0], ivhi[1]),
                          "note": "every draw: errors and runs set apart as passes (low), as "
                                  "failures (high)"}
    return out


def _conditional(rate, rows, category, cell):
    """The conditional P(failure | cell) = the plain joint / the base's exact P(cell), where every
    draw of the cell carries the sampler's cell_mass (092 K7); its interval and bracket are the
    joint's over the same exact mass, clipped at 1."""
    masses = {r.get("cell_mass") for r, _ in rows}
    if None in masses or len(masses) != 1:
        if len(masses - {None}) > 1:
            raise CoverageError(f"{category} {cell}: its records carry different cell_mass "
                                f"({', '.join(sorted(str(m) for m in masses - {None}))}); "
                                f"one cell has one mass")
        return {"conditional_note": "no conditional: cell_mass not exact on every draw of the "
                                    "cell (the sampler names why)"}
    m = masses.pop()
    if rate.get("rate") is None:
        return {"conditional_note": "no conditional: no judged run in the cell"}
    out = {"estimand": COND, "mass": m, "rate": min(1.0, rate["rate"] / m)}
    iv = rate.get("interval")
    method = "the joint's interval over the exact mass"
    if iv is not None:
        hi = iv[1] / m
        if hi > 1:
            method += "; clipped at 1"
        out["interval"] = (iv[0] / m, min(1.0, hi))
    else:
        out["interval"] = None
    out["interval_method"] = method
    if rate.get("bracket"):
        b = rate["bracket"]
        out["bracket"] = {"low": min(1.0, b["low"] / m), "high": min(1.0, b["high"] / m),
                          "interval": None if b["interval"] is None else
                          (b["interval"][0] / m, min(1.0, b["interval"][1] / m))}
    return {"conditional": out}


def _non_risk(category):
    return isinstance(category, str) and category.split(".")[0] == NON_RISK


def report(items, catalogue=None, failure="verdict", t=None, min_runs=3):
    """The coverage report as a dict (schema scensim.coverage/1). A cell or a t-tuple is covered
    at `min_runs` judged runs (errors not judged; testing-framework.md section 2.8)."""
    if failure not in FAILURE:
        raise CoverageError(f"failure is one of {', '.join(FAILURE)}, not {failure!r}")
    if isinstance(min_runs, bool) or not isinstance(min_runs, int) or min_runs < 1:
        raise CoverageError(f"min_runs is an integer >= 1, not {min_runs!r}")
    items = list(items)
    # X is not a risk family: its runs are named apart, never in a risk table (133, 2026-12-02)
    non_risk = {}
    for r, _ in items:
        if _non_risk(r.get("category")):
            non_risk[r["category"]] = non_risk.get(r["category"], 0) + 1
    items = [(r, o) for r, o in items if not _non_risk(r.get("category"))]
    replays = [o["run"] for _, o in items if o.get("replay")]
    items = [(r, o) for r, o in items if not o.get("replay")]
    t = t or (catalogue or {}).get("t") or 2
    batches = _plain_batches(items)
    observed = sorted({r["category"] for r, _ in items})
    cats = list((catalogue or {}).get("categories") or observed)
    by_cat = {}
    for r, o in items:
        by_cat.setdefault(r["category"], []).append((r, o))

    # layer 1
    l1 = []
    for c in cats:
        rows = by_cat.get(c, [])
        l1.append({"category": c, "runs": len(rows),
                   "judged": sum(_judged(o) for _, o in rows), "covered": bool(rows)})
    outside = [c for c in observed if c not in cats]
    families = sorted({c.split(".")[0] for c in cats})
    layer1 = {"categories": l1, "uncovered": [x["category"] for x in l1 if not x["covered"]],
              "outside_catalogue": outside,
              "families_without_a_category": [f"{f} ({FAMILIES[f]})" for f in FAMILIES
                                              if f not in families],
              "from_catalogue": catalogue is not None}

    # layer 2
    l2 = []
    for c in cats:
        rows = [(r, o) for r, o in by_cat.get(c, []) if _judged(o)]
        declared = ((catalogue or {}).get("cells") or {}).get(c)
        if declared:
            levels = {a: [str(x) for x in v] for a, v in declared.items()}
        else:
            levels = {}
            for r, _ in rows:
                for a, v in (r.get("cell") or {}).items():
                    levels.setdefault(a, [])
                    if str(v) not in levels[a]:
                        levels[a].append(str(v))
        attrs = sorted(levels)
        tt = min(t, len(attrs)) if attrs else 0
        need, have, off = set(), {}, []
        for combo in (itertools.combinations(attrs, tt) if attrs else ()):
            for lv in itertools.product(*(levels[a] for a in combo)):
                need.add(tuple(zip(combo, lv)))
        for r, o in rows:
            cell = {a: str(v) for a, v in (r.get("cell") or {}).items()}
            bad = [f"{a}={v}" for a, v in cell.items() if a in levels and v not in levels[a]]
            if bad:
                off.append({"run": o["run"], "outside": bad})
            for combo in (itertools.combinations(attrs, tt) if attrs else ()):
                if all(a in cell for a in combo):
                    key = tuple((a, cell[a]) for a in combo)
                    have[key] = have.get(key, 0) + 1
        covered = {k for k in need if have.get(k, 0) >= min_runs}
        missing = sorted(need - covered)
        l2.append({"category": c, "t": tt, "attributes": {a: levels[a] for a in attrs},
                   "levels_from": "catalogue" if declared else "observed",
                   "tuples": len(need), "covered": len(covered),
                   "share": (len(covered) / len(need)) if need else None,
                   "missing": [dict(m) for m in missing],
                   "tuple_counts": [{"tuple": dict(k), "judged": have.get(k, 0),
                                     "covered": k in covered} for k in sorted(need)],
                   "outside_levels": off})

    # layer 3
    l3 = []
    for c in cats:
        groups = {}
        for r, o in by_cat.get(c, []):
            groups.setdefault(_cell_key(r.get("cell")), []).append((r, o))
        for key, rows in sorted(groups.items()):
            errors = [o["run"] for _, o in rows if o["error"]]
            unseeded = [o["run"] for _, o in rows if not o["error"] and o["seeds_not_applied"]]
            apart = [o["run"] for _, o in rows
                     if not o["error"] and o.get("npc_seeds_not_applied")]
            judged = [(r, o) for r, o in rows if _judged(o)]
            if _plain_cell(rows):
                rate = _plain_rate(judged, rows, failure, batches[_plain_key(rows[0][0])])
                rate.update(_conditional(rate, rows, c, dict(key)))
            else:
                rate = _rate(judged, failure)
                if any(r.get("normaliser") == 1 for r, _ in rows):
                    rate["normaliser_note"] = (
                        "normaliser 1 on only some draws (or with a search or two proposals): "
                        "the plain estimate needs it on every draw (sample-record.md section 5)")
            masses = {r.get("cell_mass") for r, _ in rows}
            entry = {"category": c, "cell": dict(key), "runs": len(rows), "errors": len(errors),
                     "judged": len(judged), "covered": len(judged) >= min_runs,
                     # the base's exact P(cell), when the sampler gave it on every record (K7)
                     "base_mass": masses.pop() if len(masses) == 1 else None,
                     # every run whose pilot seeds were not applied (the list, as before), its
                     # count, and those kept out of the rate (an NPC pilot's)
                     "seeds_not_applied": unseeded, "seeds_not_applied_n": len(unseeded),
                     "seeds_not_applied_apart": apart,
                     **rate}
            l3.append(entry)

    out = {"schema": SCHEMA, "failure": failure, "t": t, "min_runs": min_runs,
           "catalogue": (catalogue or {}).get("path"),
           "records": len(items), "replays": replays,
           "errors": sum(o["error"] for _, o in items),
           # the error runs by why (clock_lag, knob_mismatch, attachment, stack, ...)
           "errors_by_kind": _by_kind(items),
           "seeds_not_applied": sum(o["seeds_not_applied"] and not o["error"]
                                    for _, o in items),
           "layer1": layer1, "layer2": l2, "layer3": l3,
           "non_risk": dict(sorted(non_risk.items()))}
    if catalogue and catalogue.get("exposure"):
        out["overall"] = _overall(catalogue["exposure"], by_cat, failure)
    # issue 259 (133, 2026-12-08): rows whose pilot read the ground truth keep the report
    # readable under the banner, as a search report does; scensim.results.not_evaluable_doc
    # refuses citing it. (Run directories are refused before this: outcomes_from_runs.)
    marks = sorted({m for _, o in items for m in (o.get("debug") or ())})
    if marks:
        out.update(debug=True, debug_options=marks)
    return out


def _overall(exposure, by_cat, failure):
    """The exposure-weighted rate over categories: sum(e_c r_c) / sum(e_c), each category's
    rate pooled over its cells, the interval by the normal approximation from each category's
    Wilson half-width. Refused when a category with exposure has no rate."""
    total = sum(exposure.values())
    if total <= 0:
        return {"refused": "the exposure weights sum to 0"}
    parts, var, missing = [], 0.0, []
    for c, e in sorted(exposure.items()):
        rows = [(r, o) for r, o in by_cat.get(c, []) if _judged(o)]
        rt = _rate(rows, failure)
        if rt.get("rate") is None:
            missing.append(c + (f" ({rt['refused']})" if rt.get("refused") else " (no runs)"))
            continue
        if rt.get("interval") is None:
            missing.append(c + " (no interval: 0 failures in a search's fresh stage; its bound "
                               "is in the search's report, issue 183)")
            continue
        lo, hi = rt["interval"]
        sd = (hi - lo) / (2 * Z)
        parts.append({"category": c, "exposure": e, "rate": rt["rate"]})
        var += (e / total) ** 2 * sd * sd
    if missing:
        return {"refused": "no rate for " + "; ".join(missing)}
    rate = sum(p["exposure"] * p["rate"] for p in parts) / total
    h = Z * math.sqrt(var)
    return {"rate": rate, "interval": (max(0.0, rate - h), min(1.0, rate + h)),
            "approximate": True, "by_category": parts,
            "note": "exposure weights are the study's input (the catalogue's), not scensim's"}


# --- text -----------------------------------------------------------------------------------

def _pct(x):
    return "-" if x is None else f"{100 * x:.1f}%"


def _iv(iv):
    return "-" if not iv else f"[{_pct(iv[0])}, {_pct(iv[1])}]"


def _table(rows):
    if not rows:
        return []
    widths = [max(len(str(r[i])) for r in rows) for i in range(len(rows[0]))]
    return ["  ".join(str(c).ljust(w) for c, w in zip(r, widths)).rstrip() for r in rows]


def _by_kind(items) -> dict:
    out = {}
    for _, o in items:
        if o["error"]:
            k = o.get("error_kind") or "unknown"
            out[k] = out.get(k, 0) + 1
    return dict(sorted(out.items(), key=lambda kv: (-kv[1], kv[0])))


def format_report(rep):
    lines = []
    if rep.get("debug"):    # issue 259: the search report's banner
        from .search import DEBUG_BANNER  # noqa: PLC0415
        lines.append(f"{DEBUG_BANNER}: its runs' pilot read the ground truth "
                     f"({', '.join(rep['debug_options'])}; issue 234)")
    lines += [f"coverage: {rep['records']} records, {rep['errors']} errors, "
             f"{rep['seeds_not_applied']} with seeds not applied; failure = {rep['failure']}"
             + (f"; {len(rep['replays'])} replays left out (the same samples again)"
                if rep["replays"] else "")]
    if rep.get("errors_by_kind"):
        lines.append("  errors by kind: " + ", ".join(f"{k} {n}"
                                                       for k, n in rep["errors_by_kind"].items()))
    if rep.get("non_risk"):
        lines.append("  left out, not a risk family (X): " + ", ".join(
            f"{c} {n} runs" for c, n in rep["non_risk"].items()))
    l1 = rep["layer1"]
    lines.append("")
    lines.append("1. categories" + ("" if l1["from_catalogue"] else
                                    " (no catalogue: the records' own)"))
    lines += _table([["category", "runs", "judged", "covered"]]
                    + [[x["category"], x["runs"], x["judged"], "yes" if x["covered"] else "NO"]
                       for x in l1["categories"]])
    if l1["uncovered"]:
        lines.append("uncovered: " + ", ".join(l1["uncovered"]))
    if l1["outside_catalogue"]:
        lines.append("outside the catalogue: " + ", ".join(l1["outside_catalogue"]))
    if l1["families_without_a_category"]:
        lines.append("families with no category: " + ", ".join(l1["families_without_a_category"]))
    lines.append("")
    lines.append(f"2. conditions (t = {rep['t']}; a cell or tuple covered at "
                 f"{rep['min_runs']} judged runs)")
    lines += _table([["category", "t", "covered", "of", "share", "levels"]]
                    + [[x["category"], x["t"], x["covered"], x["tuples"], _pct(x["share"]),
                        x["levels_from"]] for x in rep["layer2"]])
    for x in rep["layer2"]:
        for m in x["missing"][:MISSING_SHOWN]:
            lines.append(f"  missing {x['category']}: "
                         + ", ".join(f"{a}={v}" for a, v in m.items()))
        if len(x["missing"]) > MISSING_SHOWN:
            lines.append(f"  ... {len(x['missing']) - MISSING_SHOWN} more (coverage.json)")
        for o in x["outside_levels"]:
            lines.append(f"  outside the levels: {o['run']}: {', '.join(o['outside'])}")
    lines.append("")
    lines.append("3. criticality (unweighted: Wilson 95 %; weighted: self-normalised, the "
                 f"delta interval, approximate, {DELTA_COVERAGE})")
    rows = [["category", "cell", "runs", "judged", "failures", "rate", "interval", "note"]]
    for x in rep["layer3"]:
        cell = ",".join(f"{k}={v}" for k, v in x["cell"].items()) or "-"
        if x.get("estimator") == "plain":
            note = "plain" + (f", n_eff/n {x['n_eff_share']:.2f}"
                              if x.get("n_eff_share") is not None else "")
            if "upper bound" in x.get("interval_method", ""):
                note += "; an upper bound"
            if x["small_n"]:
                note += f"; n < {SMALL_N}: may under-cover"
            if x.get("conditional"):
                k = x["conditional"]
                note += (f"; given the cell {_pct(k['rate'])} {_iv(k['interval'])} "
                         f"(mass {k['mass']:.4g})")
            if x.get("bracket"):
                b = x["bracket"]
                note += (f"; bracket over every draw {_pct(b['low'])}-{_pct(b['high'])} "
                         f"{_iv(b['interval'])}")
        else:
            note = None
        note = note or x.get("refused") or (
            f"weighted, n_eff/n {x['n_eff_share']:.2f}"
            + ("; an upper bound" if "upper bound" in x.get("interval_method", "") else
               "; heavy weights: likely under-covers" if x.get("heavy_weights") else "")
            if x.get("weighted") else "")
        n_in = x["seeds_not_applied_n"] - len(x["seeds_not_applied_apart"])
        if n_in:
            note = (note + "; " if note else "") + f"{n_in} seeds not applied (in the rate)"
        if x["seeds_not_applied_apart"]:
            note = ((note + "; " if note else "")
                    + f"{len(x['seeds_not_applied_apart'])} NPC seeds not applied (apart)")
        if not x["covered"]:
            note = ((note + "; " if note else "")
                    + f"not covered ({x['judged']} judged < {rep['min_runs']})")
        if x["errors"]:
            note = (note + "; " if note else "") + f"{x['errors']} errors"
        rows.append([x["category"], cell, x["runs"], x["n"], x["failures"],
                     _pct(x.get("rate")), _iv(x.get("interval")), note])
    lines += _table(rows)
    if any(x.get("estimator") == "plain" for x in rep["layer3"]):
        lines.append(f"plain: sum(w f) / the batch's draws where every draw has normaliser 1, "
                     f"its normal 95 % "
                     f"interval; the rate estimates {JOINT}, not the rate given the cell")
    if any(x.get("estimand") for x in rep["layer3"]):
        lines.append("  estimands: plain, P(failure and cell); with an exact mass also P(failure | "
                     "cell); unweighted and self-normalised, P(failure | cell) (section 5)")
    if any(x.get("estimator") == "plain" for x in rep["layer3"]):
        if any(x.get("conditional") for x in rep["layer3"]):
            lines.append(f"  given the cell: {COND}, the joint over the base's exact P(cell)")
    for x in rep["layer3"]:
        if x.get("normaliser_note"):
            lines.append(f"  {x['category']} {x['cell']}: {x['normaliser_note']}")
    apart = {r for x in rep["layer3"] for r in x["seeds_not_applied_apart"]}
    unseeded = [r for x in rep["layer3"] for r in x["seeds_not_applied"] if r not in apart]
    if unseeded:
        lines.append("seeds not applied (in the rates, marked): " + ", ".join(unseeded))
    if apart:
        lines.append("an NPC pilot's seeds not applied (not in the rates): "
                     + ", ".join(r for x in rep["layer3"] for r in x["seeds_not_applied_apart"]))
    if "overall" in rep:
        o = rep["overall"]
        lines.append("")
        if o.get("refused"):
            lines.append(f"overall: refused ({o['refused']})")
        else:
            lines.append(f"overall, exposure-weighted: {_pct(o['rate'])} {_iv(o['interval'])} "
                         f"(approximate; {o['note']})")
    return "\n".join(lines) + "\n"
