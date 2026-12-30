"""Confirm (testing framework step 8, task 5; docs/design/testing-framework.md section 2.6).

A search's flagged records (an archive's elites at a score at most 0, or a batch's failed
outcomes) and a sample of the records the batch passed rerun k = 3 times each on seats, by
replay::

    scensim confirm open <archive.json | outcomes.jsonl> --records R.jsonl [--outcomes O.jsonl] \\
        [--ranking explore-report.json --max-flagged N] \\
        --k 3 --pass-sample 20 --seed 0 [--id ID]     # confirms/<id>/plan.json and its sha256
    scensim confirm run <id> [--seat N]               # every slot (record, repeat) on seats
    scensim confirm until-fixed <id> <record>          # 8 passes in a row, or a failure (UC4)
    scensim confirm report <id> [--json]              # scensim.confirm/1

A record's result is x/k: x of its k slots failed. A mode is **reproduced** at x >= 1 and
**stable** at x = k. Toward x only a judged failure (`failed`) or an error of the pilot under
test (`pilot`) counts; an unattributed error does not reproduce a mode. A harness error is rerun
(`harness_retries`, 2), and a slot still harness after that is `void`, not judged. A mode is
**fixed** after 8 passes in a row ((2/3)^8 = 0.039 < 0.05 for a mode still failing a third of
the time); any outcome but `passed` breaks the run of passes. With explore's report
(`--ranking`), an archive's flagged records are its ranked elites at a score at most 0, by the
base's mass of their bin, largest first, and `--max-flagged N` keeps the first N; without one,
the archive's bins' order, and `--max-flagged` is refused (issue 263). **Agreement both ways**: the
flagged records that reproduce, and the sampled passed records that fail on seats, each a count
of how many, its share and its one-sided 95 % upper bound (Clopper-Pearson): none of 20 sampled
passes failing bounds the miss rate below 0.139.

The pass sample is drawn at `open`, from its declared size and seed, and frozen with the rest of
the plan (its sha256): a plan changed afterwards is refused. Every run line names its stream
(`confirm`), host and seat; confirm runs never enter a claim. Every run must be of one system
under test (claim.system_under_test); a run of another is refused, naming the part that differs.
"""
import argparse
import hashlib
import json
import math
import random
import re
import socket
import sys
from pathlib import Path

from scensim import claim as claimmod
from scensim import error_classes as ecmod
from scensim import results as resultsmod
from scensim_sampler import archive as archmod

SCHEMA = "scensim.confirm/1"
PLAN_SCHEMA = "scensim.confirm-plan/1"
ARCHIVE_SCHEMA = archmod.SCHEMA
RANKING_SCHEMA = "scensim.explore/1"
PLAN = "plan.json"
PLAN_SHA = "plan.sha256"
RUNS = "runs.jsonl"
SYSTEM = "system.json"
UNTIL_FIXED = "until_fixed"
RECORDS = "records"
STREAM = "confirm"
K = 3
HARNESS_RETRIES = 2
FIXED_AFTER = 8
UNTIL_FIXED_MAX = 40
COUNTS = ("failed", "pilot")          # toward x: a judged failure or the pilot under test's error
TABLE = Path(__file__).with_name("error_classes.yaml")
_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


class ConfirmRefused(Exception):
    pass


# --- the sources -------------------------------------------------------------------------------

def _jsonl(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _outcome_rows(path):
    """A batch's outcomes JSONL (K11's `{record, outcome: {score, error, ...}}`): (flagged,
    passed) record ids, in file order; an errored outcome is neither."""
    flagged, passed = [], []
    for row in _jsonl(path):
        rid = row["record"]["id"] if isinstance(row.get("record"), dict) else row.get("record")
        o = row.get("outcome") or {}
        if o.get("error") or o.get("score") is None:
            continue
        (flagged if float(o["score"]) <= 0 else passed).append(rid)
    return flagged, passed


def _strikes(path):
    """{record id: strike} over a batch's outcomes JSONL, for the outcomes that name one
    (scensim #411: which face of the ego a failure's boxes met through)."""
    out = {}
    for row in _jsonl(path):
        rid = row["record"]["id"] if isinstance(row.get("record"), dict) else row.get("record")
        s = (row.get("outcome") or {}).get("strike")
        if s is not None:
            out[rid] = s
    return out


UNLABELLED = "unlabelled"   # a flagged record whose batch outcome names no strike


DEBUG_SOURCE = {"why": "elites chosen by a truth-fed search (#225)"}


def _debug_rows(path):
    """Issue 234: whether any row of a batch's outcomes JSONL carries debug options."""
    return any((row.get("outcome") or {}).get("debug") for row in _jsonl(path))


def _failing(run):
    score = run.get("score")
    return score is not None and not run.get("error") and float(score) <= 0


def _archive_elites(arch):
    """An archive's (scensim_sampler.archive, its `bins`) elites at a score at most 0, in its
    bins' order: record ids."""
    return [e["elite"]["record_id"] for e in arch.elites() if _failing(e["elite"])]


def _ranked_elites(ranking, arch):
    """(record ids, {record id: mass}): explore's report's (scensim.explore/1) ranked elites at a
    score at most 0, by the base's mass of their bin, largest first, as `explore report` ranks
    them (Archive.ranked over bin_masses). Refused when the report is not this archive's: its
    system differs, or a ranked elite is not the archive's elite of its bin (issue 263)."""
    doc = json.loads(Path(ranking).read_text())
    if doc.get("schema") != RANKING_SCHEMA:
        raise ConfirmRefused(f"--ranking {ranking}: schema {doc.get('schema')!r}, not "
                             f"{RANKING_SCHEMA} (explore's report)")
    ra = doc.get("archive") or {}
    ranked = ra.get("ranked")
    if not ranked:
        raise ConfirmRefused(f"--ranking {ranking}: no ranked archive (none, or behaviour "
                             "descriptors only: not ranked by the base, section 2.5)")
    if ra.get("system") != arch.system:
        raise ConfirmRefused(f"--ranking {ranking}: its archive's system is not this archive's; "
                             "another archive's ranking")
    got = [tuple(e["bin"]) for e in ranked]
    if len(got) != len(set(got)) or set(got) != set(arch.bins):
        raise ConfirmRefused(f"--ranking {ranking}: its ranked bins ({len(got)}, "
                             f"{len(set(got))} distinct) are not the archive's {len(arch.bins)} "
                             "bins; another archive's ranking")
    ids, mass = [], {}
    # explore's order (Archive.ranked: -mass, then bin), not the file's
    for e in sorted(ranked, key=lambda e: (-e["mass"], tuple(e["bin"]))):
        b, rid = tuple(e["bin"]), e["elite"].get("record_id")
        cur = arch.bins.get(b)
        have = cur["elite"].get("record_id") if cur else None
        if have != rid:
            raise ConfirmRefused(f"--ranking {ranking}: its elite of bin {list(b)} is {rid}, the "
                                 f"archive's {have or 'none'}; another archive's ranking")
        if _failing(cur["elite"]):
            ids.append(rid)
            mass[rid] = e["mass"]
    return ids, mass


def _anchored(record, where: Path):
    """`record` with a relative scenario path that names a file beside its record file
    (`where`, explore's ``../../cells/<cell>.xosc``) made absolute, after its sha256 is checked
    (#174). The plan keeps a copy of the record elsewhere, so a path relative to where it was
    read is lost at replay. The id does not cover the path (scensim_sampler.record_id). A path
    not found there is kept: replay looks in the project and the cwd."""
    sc = record.get("scenario")
    if not isinstance(sc, dict) or not sc.get("path") or Path(sc["path"]).is_absolute():
        return record
    f = where / sc["path"]
    if not f.is_file():
        return record
    got = _sha(f)
    if got != sc.get("sha256"):
        raise ConfirmRefused(f"record {record.get('id')}: its scenario {f} has sha256 {got}, "
                             f"the record names {sc.get('sha256')}")
    return {**record, "scenario": {**sc, "path": str(f.resolve())}}


def _records(paths):
    """{id: record} over record files (.jsonl, or .json of one record), each relative scenario
    path anchored at its file (#174)."""
    out = {}
    for p in paths:
        p = Path(p)
        rows = _jsonl(p) if p.suffix == ".jsonl" else [json.loads(p.read_text())]
        for r in rows:
            out[r["id"]] = _anchored(r, p.parent)
    return out


def _canonical(doc) -> bytes:
    return (json.dumps(doc, indent=2, sort_keys=True) + "\n").encode()


def open_confirm(source, records, confirms_dir, k=K, pass_sample=20, seed=0, cid=None,
                 outcomes=None, max_flagged=None, ego="ego", ranking=None) -> Path:
    """`confirms_dir/<id>/` with the plan frozen in it: the flagged records, the pass sample
    drawn now from (seed, its size), k, the records themselves, and the plan's sha256."""
    source = Path(source)
    if k < 1:
        raise ConfirmRefused(f"--k {k}: at least 1")
    if pass_sample < 0:
        raise ConfirmRefused(f"--pass-sample {pass_sample}: not a size")
    text = source.read_text()
    doc = None
    if source.suffix == ".json":
        doc = json.loads(text)
    mass = None
    if max_flagged is not None and ranking is None:
        raise ConfirmRefused(f"--max-flagged {max_flagged}: at most N by bin mass needs explore's "
                             "ranking (--ranking <explore report>); none given (issue 263)")
    if doc is not None and doc.get("schema") == ARCHIVE_SCHEMA:
        try:
            kind, arch = "archive", archmod.load(source)
        except (archmod.ArchiveError, KeyError, TypeError) as e:
            raise ConfirmRefused(f"{source}: not a readable archive ({e})") from None
        system = arch.system
        if ranking is not None:
            flagged, mass = _ranked_elites(ranking, arch)
        else:
            flagged = _archive_elites(arch)
        passed = _outcome_rows(outcomes)[1] if outcomes else []
    else:
        if ranking is not None:
            raise ConfirmRefused(f"--ranking: ranks an archive's elites; {source} is not an "
                                 f"archive ({ARCHIVE_SCHEMA})")
        kind, system = "outcomes", None
        flagged, passed = _outcome_rows(source)
        if outcomes:
            passed = passed + [p for p in _outcome_rows(outcomes)[1] if p not in passed]
    # issue 234 (the user's ruling, 133's (b)): elites a truth-fed search chose may be replayed,
    # but they are a biased pick for the sensed pilot: the confirm is marked, never cited
    debug = ((ranking is not None and bool(json.loads(Path(ranking).read_text()).get("debug")))
             or (kind == "archive" and any(v["elite"].get("debug") for v in arch.bins.values()))
             or (kind == "outcomes" and _debug_rows(source))
             or (outcomes is not None and _debug_rows(outcomes)))
    if max_flagged is not None:
        if max_flagged < 1:
            raise ConfirmRefused(f"--max-flagged {max_flagged}: at least 1")
        flagged = flagged[:max_flagged]
    passed = [p for p in dict.fromkeys(passed) if p not in flagged]
    if pass_sample > len(passed):
        raise ConfirmRefused(f"a pass sample of {pass_sample}: only {len(passed)} passed "
                             f"records in {outcomes or source}")
    rng = random.Random(f"{seed}:pass_sample")
    sample = sorted(rng.sample(sorted(passed), pass_sample)) if pass_sample else []
    recs = _records(records)
    missing = [r for r in flagged + sample if r not in recs]
    if missing:
        raise ConfirmRefused(f"no record for {', '.join(missing[:5])}"
                             f"{' ...' if len(missing) > 5 else ''} in "
                             + ", ".join(str(p) for p in records))
    if not flagged and not sample:
        raise ConfirmRefused(f"{source}: nothing to confirm (no flagged record, no pass sample)")
    cid = cid or f"{source.stem}-{seed}"
    if not _ID.match(cid):
        raise ConfirmRefused(f"--id {cid!r}: letters, digits, '.', '_' and '-'")
    d = Path(confirms_dir) / cid
    if d.exists():
        raise ConfirmRefused(f"confirm {cid}: already opened ({d}); a new confirm takes a new id")
    plan = {"schema": PLAN_SCHEMA, "id": cid, "k": k, "seed": seed, "ego": ego,
            "harness_retries": HARNESS_RETRIES, "fixed_after": FIXED_AFTER,
            "source": {"path": str(source), "kind": kind, "sha256": _sha(source)},
            "outcomes": ({"path": str(outcomes), "sha256": _sha(outcomes)} if outcomes else None),
            "ranking": (None if ranking is None else
                        {"path": str(ranking), "sha256": _sha(ranking),
                         "mass": {r: mass[r] for r in flagged}}),
            "system": system, "flagged": flagged,
            "pass_sample": {"size": pass_sample, "seed": seed, "of": len(passed), "ids": sample},
            "records": {r: recs[r] for r in flagged + sample}}
    # each flagged record's strike, as its batch outcome names it (#411): the report reads
    # front and flank strikes apart; a label, no part of what is confirmed
    strikes = {**(_strikes(source) if kind == "outcomes" else {}),
               **(_strikes(outcomes) if outcomes else {})}
    labelled = {r: strikes[r] for r in flagged if r in strikes}
    if labelled:
        plan["strike"] = labelled
    if debug:
        plan["debug_source"] = dict(DEBUG_SOURCE)
    d.mkdir(parents=True)
    data = _canonical(plan)
    (d / PLAN).write_bytes(data)
    (d / PLAN_SHA).write_text(hashlib.sha256(data).hexdigest() + "\n")
    return d


def load_plan(confirm_dir) -> dict:
    """An opened confirm's plan, refused when plan.json no longer has the sha256 it was opened
    with (the pass sample and the flagged records are frozen at open)."""
    d = Path(confirm_dir)
    data = (d / PLAN).read_bytes()
    want = (d / PLAN_SHA).read_text().strip()
    got = hashlib.sha256(data).hexdigest()
    if got != want:
        raise ConfirmRefused(f"{d / PLAN}: its sha256 {got} is not the {want} it was opened "
                             "with; a plan is frozen at open (open a new confirm instead)")
    return json.loads(data)


# --- the runs ----------------------------------------------------------------------------------

def outcome_of(result: dict, table, ego: str):
    """(outcome, error class): passed, failed, or the error's class (pilot, harness,
    unattributed)."""
    v = result.get("verdict")
    if v in ("passed", "failed"):
        return v, None
    cls = ecmod.classify(result, table, ego)
    return cls, cls


def _system(d: Path, result, sample):
    """The run's system under test, refused when it is not the confirm's first run's."""
    sut = claimmod.system_under_test(result, sample)
    f = d / SYSTEM
    if not f.is_file():
        f.write_text(json.dumps(sut, indent=2, sort_keys=True) + "\n")
        return sut
    first = json.loads(f.read_text())
    diff = claimmod.same_system(first, sut)
    if diff:
        raise ConfirmRefused(f"{d.name}: the run's system under test is not the confirm's: "
                             + "; ".join(f"{k} {sut.get(k)!r}, the confirm's {first.get(k)!r}"
                                         for k in diff))
    return sut


def _line(rid, repeat, attempt, got, out, cls, final):
    return {"record": rid, "repeat": repeat, "attempt": attempt, "run_dir": got.get("run_dir"),
            "stream": STREAM, "host": got.get("host"), "seat": got.get("seat"),
            "outcome": out, "error_class": cls, "final": final}


def _append(path, line):
    with open(path, "a") as f:
        f.write(json.dumps(line, sort_keys=True) + "\n")


def run_confirm(confirm_dir, runner, table=None) -> list:
    """Every slot (record, repeat) not yet done, flagged records first, then the pass sample:
    `runner(record, repeat, attempt)` -> {run_dir, result, sample, host, seat} runs one replay
    on seats. A harness error is rerun up to harness_retries times; the slot is then void.
    Returns the lines written."""
    d = Path(confirm_dir)
    plan = load_plan(d)
    table = table or ecmod.load_table(TABLE)
    runs = d / RUNS
    lines = _jsonl(runs) if runs.is_file() else []
    done = {(x["record"], x["repeat"]) for x in lines if x["final"]}
    tried = {}
    for x in lines:
        if not x["final"]:
            tried[(x["record"], x["repeat"])] = tried.get((x["record"], x["repeat"]), 0) + 1
    new = []
    for rid in plan["flagged"] + plan["pass_sample"]["ids"]:
        for repeat in range(plan["k"]):
            if (rid, repeat) in done:
                continue
            for attempt in range(tried.get((rid, repeat), 0), plan["harness_retries"] + 1):
                got = runner(plan["records"][rid], repeat, attempt)
                result = got.get("result") or {}
                _system(d, result, got.get("sample") or {})
                out, cls = outcome_of(result, table, plan["ego"])
                final = out != "harness" or attempt == plan["harness_retries"]
                line = _line(rid, repeat, attempt, got, out, cls, final)
                _append(runs, line)
                new.append(line)
                if final:
                    break
    return new


def fixed_after(outcomes, need=FIXED_AFTER):
    """The index of the run that completes the first `need` passes in a row, else None; any
    outcome but `passed` breaks the run."""
    streak = 0
    for i, o in enumerate(outcomes):
        streak = streak + 1 if o == "passed" else 0
        if streak == need:
            return i
    return None


def until_fixed(confirm_dir, rid, runner, table=None, need=FIXED_AFTER,
                max_runs=UNTIL_FIXED_MAX) -> dict:
    """UC4: replay one record until `need` passes in a row (fixed) or a failure (a judged
    failure or the pilot's error: reproduced), at most `max_runs` runs (undecided)."""
    d = Path(confirm_dir)
    plan = load_plan(d)
    if rid not in plan["records"]:
        raise ConfirmRefused(f"confirm {plan['id']}: no record {rid} in its plan")
    table = table or ecmod.load_table(TABLE)
    out_dir = d / UNTIL_FIXED
    out_dir.mkdir(exist_ok=True)
    path = out_dir / f"{rid}.jsonl"
    seq = []
    for n in range(max_runs):
        got = runner(plan["records"][rid], n, 0)
        result = got.get("result") or {}
        _system(d, result, got.get("sample") or {})
        out, cls = outcome_of(result, table, plan["ego"])
        seq.append(out)
        _append(path, _line(rid, n, 0, got, out, cls, True))
        if out in COUNTS or fixed_after(seq, need) is not None:
            break
    fixed = fixed_after(seq, need) is not None
    return {"record": rid, "runs": len(seq), "outcomes": seq, "fixed": fixed,
            "reproduced": bool(seq) and seq[-1] in COUNTS, "undecided": not fixed and
            not (seq and seq[-1] in COUNTS), "stream": STREAM, "file": str(path)}


# --- the report --------------------------------------------------------------------------------

def _binom_cdf(k, n, p):
    """P(X <= k) for X ~ Binomial(n, p), the finite sum."""
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k + 1))


def _solve(f, target):
    """p in [0, 1] with f(p) = target for f decreasing in p, by bisection (to 1e-12)."""
    lo, hi = 0.0, 1.0
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        if f(mid) > target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


BOUND = "one-sided 95 % upper (clopper-pearson)"


def upper_bound(count, of, level=0.95):
    """Clopper-Pearson's exact one-sided upper bound for `count` of `of` at `level`: the p at
    which P(X <= count) = 1 - level (0 of 20 at 95 %: 1 - 0.05^(1/20) = 0.139, the plan's "miss
    rate below" bound); 1 when count == of, None for none. Computed from the binomial sum by
    bisection, stdlib only: scipy does not import on every host's user site (a numpy 2 in
    ~/.local breaks the system scipy; host 243, 2026-12-02), and scensim's tests run there.
    Checked against scipy.stats.beta.ppf(level, count + 1, of - count): equal within 4e-15 over
    of = 1 to 60, every count (2026-12-02)."""
    if not of:
        return None
    if count >= of:
        return 1.0
    return _solve(lambda p: _binom_cdf(count, of, p), 1 - level)


def _share(count, of):
    return {"count": count, "of": of, "share": (count / of) if of else None,
            "upper": upper_bound(count, of), "bound": BOUND}


def _per_record(plan, lines, rid):
    slots = []
    for repeat in range(plan["k"]):
        fin = [x for x in lines if x["record"] == rid and x["repeat"] == repeat and x["final"]]
        if not fin:
            slots.append(None)                      # not run yet
        else:
            o = fin[-1]["outcome"]
            slots.append("void" if o == "harness" else o)
    judged = [s for s in slots if s not in (None, "void")]
    x = sum(s in COUNTS for s in judged)
    return {"outcomes": slots, "x": x, "k": len(judged), "void": slots.count("void"),
            "pending": slots.count(None), "reproduced": x >= 1, "stable": x == plan["k"]}


def _by_strike(plan, flagged) -> dict:
    """{strike: {flagged, flagged_reproduce}}: the flagged records grouped by the strike their
    batch outcome named (plan["strike"]; none: UNLABELLED), and each group's share reproduced
    on seats, as the pooled share counts it."""
    labels = plan.get("strike") or {}
    groups = {}
    for rid, v in flagged.items():
        groups.setdefault(labels.get(rid, UNLABELLED), []).append(v)
    return {s: {"flagged": len(vs),
                "flagged_reproduce": _share(sum(v["reproduced"] for v in vs if v["k"]),
                                            sum(1 for v in vs if v["k"]))}
            for s, vs in sorted(groups.items())}


def report(confirm_dir) -> dict:
    d = Path(confirm_dir)
    lines = _jsonl(d / RUNS) if (d / RUNS).is_file() else []
    # issue 202: no run whose pilot drove on the car's true pose is confirmed or counted
    resultsmod.refuse_not_evaluable([x.get("run_dir") for x in lines], "confirm")
    plan = load_plan(d)
    flagged = {r: _per_record(plan, lines, r) for r in plan["flagged"]}
    sampled = {r: _per_record(plan, lines, r) for r in plan["pass_sample"]["ids"]}
    complete = [v for v in flagged.values() if not v["pending"]]
    x_counts = {str(x): sum(v["x"] == x for v in complete) for x in range(plan["k"] + 1)}
    f_judged = [v for v in flagged.values() if v["k"]]
    p_judged = [v for v in sampled.values() if v["k"]]
    system = json.loads((d / SYSTEM).read_text()) if (d / SYSTEM).is_file() else None
    return {
        "schema": SCHEMA, "id": plan["id"], "k": plan["k"], "seed": plan["seed"],
        "source": plan["source"], "stream": STREAM, "system": system,
        "flagged": {"records": flagged, "x_counts": x_counts,
                    "reproduced": sum(v["reproduced"] for v in flagged.values()),
                    "stable": sum(v["stable"] for v in flagged.values())},
        "pass_sample": {"size": plan["pass_sample"]["size"], "seed": plan["pass_sample"]["seed"],
                        "of": plan["pass_sample"]["of"], "records": sampled},
        "agreement": {
            "flagged_reproduce": _share(sum(v["reproduced"] for v in f_judged), len(f_judged)),
            "passed_fail_on_seats": _share(sum(v["x"] >= 1 for v in p_judged), len(p_judged))},
        # scensim #411: the flagged records by their batch strike, each group's reproductions
        "by_strike": _by_strike(plan, flagged),
        "slots": {"void": sum(v["void"] for v in (*flagged.values(), *sampled.values())),
                  "pending": sum(v["pending"] for v in (*flagged.values(), *sampled.values()))},
        **({"debug_source": plan["debug_source"]} if plan.get("debug_source") else {}),
    }


# --- seats -------------------------------------------------------------------------------------

class SeatsRunner:
    """One replay of a record on this project's live stack (scensim run --replay's path), no
    retry of its own: confirm decides what a harness error costs."""

    def __init__(self, confirm_dir, project=None, seat=None):
        from scensim import run as runmod
        self.runmod = runmod
        self.dir = Path(confirm_dir)
        self.ctx = runmod.context(project, seat)
        self.host = socket.gethostname()

    def __call__(self, record, repeat, attempt):
        rec_dir = self.dir / RECORDS
        rec_dir.mkdir(exist_ok=True)
        path = rec_dir / f"{record['id']}.json"
        path.write_text(json.dumps(record, indent=1, sort_keys=True) + "\n")
        spec = self.runmod.replay_specs(str(path), None, self.ctx.project)[0]
        res = self.runmod.run_spec(self.ctx, spec, attempt)
        run_dir = self.ctx.runs_root / res.run_id
        def read(name):
            p = run_dir / name
            return json.loads(p.read_text()) if p.is_file() else {}
        return {"run_dir": str(run_dir), "result": read("result.json"),
                "sample": read("sample.json"), "host": self.host,
                "seat": self.ctx.host.get("seat")}


# --- the command -------------------------------------------------------------------------------

def _dir(confirms, cid):
    d = Path(confirms) / cid
    if not (d / PLAN).is_file():
        raise ConfirmRefused(f"no confirm {cid} in {confirms}")
    return d


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="scensim confirm", description=__doc__.split("\n")[0])
    ap.add_argument("--confirms", default="confirms", help="the confirms directory (default "
                    "./confirms)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    o = sub.add_parser("open", help="freeze a plan: the flagged records, the pass sample, k")
    o.add_argument("source", help="an archive (scensim.archive/1) or a batch's outcomes JSONL")
    o.add_argument("--records", action="append", required=True,
                   help="the drawn records (JSONL), repeatable")
    o.add_argument("--outcomes", help="with an archive: the batch's outcomes, for the pass sample")
    o.add_argument("--k", type=int, default=K)
    o.add_argument("--pass-sample", type=int, default=20)
    o.add_argument("--seed", type=int, default=0)
    o.add_argument("--id")
    o.add_argument("--ranking", help="with an archive: explore's report (scensim.explore/1), "
                   "whose ranking by bin mass orders the flagged records")
    o.add_argument("--max-flagged", type=int,
                   help="at most N flagged records by bin mass; needs --ranking")
    o.add_argument("--ego", default="ego", help="the entity whose pilot is under test")
    r = sub.add_parser("run", help="run every slot left on seats")
    r.add_argument("id")
    r.add_argument("--seat")
    r.add_argument("--project")
    u = sub.add_parser("until-fixed", help="replay one record until 8 passes in a row or a failure")
    u.add_argument("id")
    u.add_argument("record")
    u.add_argument("--seat")
    u.add_argument("--project")
    u.add_argument("--max-runs", type=int, default=UNTIL_FIXED_MAX)
    p = sub.add_parser("report", help="x/k per record and the agreement both ways")
    p.add_argument("id")
    p.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "open":
            d = open_confirm(a.source, a.records, a.confirms, k=a.k, pass_sample=a.pass_sample,
                             seed=a.seed, cid=a.id, outcomes=a.outcomes,
                             max_flagged=a.max_flagged, ego=a.ego, ranking=a.ranking)
            plan = load_plan(d)
            print(f"{d}: {len(plan['flagged'])} flagged, a pass sample of "
                  f"{plan['pass_sample']['size']} (seed {plan['seed']}), k = {plan['k']}; "
                  f"sha256 {(d / PLAN_SHA).read_text().strip()}")
        elif a.cmd == "run":
            d = _dir(a.confirms, a.id)
            new = run_confirm(d, SeatsRunner(d, a.project, a.seat))
            print(f"{d}: {len(new)} runs")
        elif a.cmd == "until-fixed":
            d = _dir(a.confirms, a.id)
            got = until_fixed(d, a.record, SeatsRunner(d, a.project, a.seat),
                              max_runs=a.max_runs)
            word = ("fixed" if got["fixed"] else "reproduced" if got["reproduced"]
                    else "undecided")
            print(f"{a.record}: {word} after {got['runs']} runs ({got['file']})")
        else:
            rep = report(_dir(a.confirms, a.id))
            if a.json:
                print(json.dumps(rep, indent=1, sort_keys=True))
            else:
                fl, ag = rep["flagged"], rep["agreement"]
                if rep.get("debug_source"):     # issue 234
                    print(f"DEBUG source, not an evaluation: {rep['debug_source']['why']}")
                print(f"confirm {rep['id']}: k = {rep['k']}; flagged x/k "
                      f"{fl['x_counts']}, reproduced {fl['reproduced']}, stable {fl['stable']}")
                for name, s in ag.items():
                    ub = "" if s["upper"] is None else f", {s['bound']} {s['upper']:.3f}"
                    print(f"  {name}: {s['count']} of {s['of']}{ub}")
                for name, g in rep["by_strike"].items():   # #411: front and flank apart
                    s = g["flagged_reproduce"]
                    print(f"  flagged, {name} strike: {g['flagged']}, reproduced "
                          f"{s['count']} of {s['of']}")
                print(f"  slots void {rep['slots']['void']}, pending {rep['slots']['pending']}")
    except (ConfirmRefused, resultsmod.NotEvaluable) as e:
        sys.stderr.write(f"scensim confirm: refused: {e}\n")
        return 2
    return 0
