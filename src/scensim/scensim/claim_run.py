"""The claim stream (testing framework step 2, the stream part; docs/design/testing-framework.md
sections 2.3 and 2.4; plan task 8).

    scensim claim open <spec.yaml>        # freezes the spec under <project>/claims/<id>/
    scensim claim run <id> [--seat N]     # runs the stream until the claim's test ends

`run_claim` draws the claim's records from its scenario's distribution at the spec's run seed,
one at a time, and runs each through the suite runner with no retry. After every run it classes
the outcome and steps the claim's tests, writing one line of `claims/<id>/runs.jsonl` per draw:

    {index, record_id, run_dir, stream: "claim", host, seat, unbound, error_class,
     robustness, outcome, scalar, state, cells[, note][, refused]}

- **outcome** is what `scensim_sampler.claimtest.Test.step` takes: `passed`, `failed` (a
  claimed safety requirement's robustness <= 0), `pilot` or `unattributed` (error classes,
  `scensim.error_classes`), or null when the draw is not counted.
- **Not counted, and replaced by the next index:** a harness error (excluded under the claim's
  harness cap, which the report checks) and a run whose system under test is not the claim's
  (`refused`, naming what differs).
- **A lost draw** (no run directory, or no result.json in it) is an unattributed failure,
  counted: leaving it out would shrink n (review focus 2).
- A non-error run missing one of the claimed requirements' records cannot be judged and is
  unattributed (`note` names it).
- **scalar** is `scensim_sampler.gates.gate_scalar` over the claimed safety requirements, with
  the spec's `scales` (the catalogue's scale for a requirement the spec does not scale).
- **The family**: the headline and one test per critical cell, each at alpha / (m + 1). Every
  counted run steps the headline while it is open and each open cell test whose cell it is in.
  Once the headline has ended, only draws in a cell whose test is still open are run; the others
  are rejected (counted in `stream.json`). The claim holds when every test holds; it ends
  `refuted` when any test is refuted, else `not_shown` when any test ends without holding.
- The records are drawn once, deterministically from the run seed, as a pool of
  POOL_FACTOR x the largest test's runs; `stream.json` keeps the pool's size and the next
  index, so a stopped stream resumes where it stopped and a finished claim is not run again.
"""
import json
import socket
import sys
from dataclasses import fields
from pathlib import Path

from scensim import claim as claimmod
from scensim import error_classes
from scensim import results as resultsmod

STREAM = "claim"
RUNS = "runs.jsonl"
STATE = "stream.json"
SUITE = "suite"
POOL_FACTOR = 50
TERMINAL = ("holds", "not_shown", "refuted")


def _sampler_modules():
    from scensim_sampler import claimtest, gates   # noqa: PLC0415
    return claimtest, gates


def _table(spec):
    path = Path(error_classes.__file__).with_name("error_classes.yaml")
    table = error_classes.load_table(path)
    want = (spec.reason_table or {}).get("version")
    if table.version != want:
        raise claimmod.ClaimRefused(f"claim {spec.id}: reason table version {want}, but this "
                                    f"scensim classes with version {table.version}")
    return table


def _tests(spec):
    """{name: Test}: "headline" and each critical cell, at alpha / (m + 1)."""
    claimtest, _ = _sampler_modules()
    a = claimtest.family_alpha(spec.alpha, len(spec.critical_cells))
    budget = spec.budget if spec.test == "mixture" else None
    out = {"headline": claimtest.Test(spec.test, spec.p0, a, budget)}
    for c in spec.critical_cells:
        out[str(c.get("name"))] = claimtest.Test(spec.test, spec.p0, a, budget)
    return out


def _cells_of(spec, record):
    """The critical cells (names) the record's cell is in: every attribute a cell names but
    `name` matches the record's, as strings."""
    cell = record.get("cell") or {}
    out = []
    for c in spec.critical_cells:
        want = {k: v for k, v in c.items() if k != "name"}
        if want and all(str(cell.get(k)) == str(v) for k, v in want.items()):
            out.append(str(c.get("name")))
    return out


def _state(tests):
    states = {n: t.state for n, t in tests.items()}
    if any(s == "refuted" for s in states.values()):
        return "refuted"
    if any(s == "not_shown" for s in states.values()):
        return "not_shown"
    if all(s == "holds" for s in states.values()):
        return "holds"
    return "open"


def _step(tests, outcome, cells):
    if tests["headline"].state == "open":
        tests["headline"].step(outcome)
    for c in cells:
        if tests[c].state == "open":
            tests[c].step(outcome)


def _parsed(spec):
    """The claim's requirements parsed, as a suite's entries are (a name, a name with args or a
    formula): checked before the first run, as run.expand checks a suite's."""
    from scensim import requirements as reqmod   # noqa: PLC0415
    out = []
    for r in spec.requirements:
        try:
            out.append(reqmod.parse(r))
        except reqmod.RequirementError as e:
            raise claimmod.ClaimRefused(f"claim {spec.id}: requirement {r}: {e}") from None
    return out


def _names(spec):
    """The claimed requirements' names: what a run's result keys them by."""
    return [r.name for r in _parsed(spec)]


def _scales(spec):
    out = {}
    for r in _parsed(spec):
        # `scales` over the requirement's own (the catalogue's, or a formula's `scale`)
        out[r.name] = float((spec.scales or {}).get(r.name, r.scale))
    return out


def judge(spec, table, result, sample, scales):
    """One run's line fields: {error_class, robustness, outcome, scalar[, note][, refused]}.
    `result` None is a lost draw."""
    _, gates = _sampler_modules()
    out = {"error_class": None, "robustness": None, "outcome": None, "scalar": None}
    if result is None:
        out.update(error_class="unattributed", outcome="unattributed",
                   note="no run directory or no result.json: a lost draw, counted as a failure")
        return out
    cls = error_classes.classify(result, table, claimmod.EGO)
    if cls is not None:
        out["error_class"] = cls
        if cls != "harness":
            out["outcome"] = cls
        return out
    try:
        claimmod.check_system(spec, result, sample or {})
    except claimmod.ClaimRefused as e:
        out["refused"] = str(e)
        return out
    items = ((result.get("requirements") or {}).get("items")) or {}
    names = _names(spec)
    missing = [r for r in names if r not in items
               or not isinstance(items[r].get("robustness"), (int, float))]
    if missing:
        out.update(outcome="unattributed",
                   note=f"no robustness recorded for {', '.join(missing)}: not judged")
        return out
    safety = {r: float(items[r]["robustness"]) for r in names
              if items[r].get("kind", "safety") == "safety"}
    out["robustness"] = {r: float(items[r]["robustness"]) for r in names}
    if not safety:
        out.update(outcome="unattributed", note="no safety requirement among the claimed")
        return out
    out["outcome"] = "failed" if any(v <= 0 for v in safety.values()) else "passed"
    out["scalar"] = gates.gate_scalar(safety, {r: scales[r] for r in safety})
    return out


def _draw_default(ctx):
    from scensim import sampled   # noqa: PLC0415

    def draw(spec, n):
        root = Path(ctx.project)
        resolve = (lambda s: Path(s) if Path(s).is_absolute() else root / s)
        return sampled.draw({"distribution": spec.scenario, "n": n, "seed": spec.run_seed},
                            resolve, f"claim {spec.id}")
    return draw


def _run_spec(record, scenario, spec):
    from scensim import run as runmod   # noqa: PLC0415
    from scensim import sampled   # noqa: PLC0415
    scenario = Path(scenario)
    params = (sampled.parameters(record, scenario) if scenario.is_file()
              else dict(record.get("values") or {}))
    kw = {"scenario": scenario, "parameters": params, "sample": record}
    if "requirements" in {f.name for f in fields(runmod.RunSpec)}:   # testing framework task 2
        kw["requirements"] = list(spec.requirements)
    return runmod.RunSpec(**kw)


def _read(path, default):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def check_draw(run_dir, result):
    """Issue 202: a draw whose pilot drove on the car's true pose stops the claim (NotEvaluable);
    a lost draw (no run directory) is the claim's to count."""
    if run_dir is not None:
        why = resultsmod.not_evaluable(run_dir, result)
        if why:
            resultsmod.refuse_not_evaluable([run_dir], "claim")


def _lines(claim_dir):
    p = Path(claim_dir) / RUNS
    if not p.is_file():
        return []
    return [json.loads(x) for x in p.read_text().splitlines() if x.strip()]


def run_claim(claim_dir: Path, ctx, runner=None, draw=None, seat=None) -> str:
    """Runs the opened claim at `claim_dir` until its tests end; returns the terminal state.
    `runner` is `scensim.run.run_suite`'s signature (the default); `draw(spec, n)` gives
    `[(record, scenario path)]` (default: scensim.sampled.draw on the spec's scenario at its
    run seed); `seat` is recorded on every line."""
    claim_dir = Path(claim_dir)
    spec = claimmod.load_opened(claim_dir)
    table = _table(spec)
    scales = _scales(spec)
    if runner is None:
        from scensim import run as runmod   # noqa: PLC0415
        runner = runmod.run_suite
    draw = draw or _draw_default(ctx)
    out = getattr(ctx, "out", None) or sys.stdout

    tests = _tests(spec)
    done = _lines(claim_dir)
    for x in done:
        if x.get("outcome") is not None:
            _step(tests, x["outcome"], x.get("cells") or [])
    st = _read(claim_dir / STATE, {})
    target = max((t.n_needed or t.budget or 0) for t in tests.values())
    pool_n = st.get("pool") or POOL_FACTOR * max(target, 1)
    nxt = st.get("next_index", (done[-1]["index"] + 1) if done else 0)
    rejected = st.get("rejected", 0)
    state = _state(tests)
    if state != "open":
        return state

    pool = draw(spec, pool_n)
    suite_dir = claim_dir / SUITE
    with (claim_dir / RUNS).open("a") as f:
        while state == "open":
            if nxt >= len(pool):
                raise claimmod.ClaimRefused(
                    f"claim {spec.id}: the draw pool ({len(pool)} records) is used up before "
                    "its tests ended (a critical cell too rare to fill by rejection?)")
            record, scenario = pool[nxt]
            index = nxt
            nxt += 1
            cells = _cells_of(spec, record)
            if tests["headline"].state != "open" and not any(
                    tests[c].state == "open" for c in cells):
                rejected += 1
                (claim_dir / STATE).write_text(json.dumps(
                    {"pool": pool_n, "next_index": nxt, "rejected": rejected}) + "\n")
                continue
            sp = _run_spec(record, scenario, spec)
            link = suite_dir / sp.key
            if not (link.exists() and (link / "result.json").is_file()):
                # a run that ended before its line was written (the stream stopped between
                # them) is judged as it is, never run again: a second run is not a new draw
                runner(ctx, [sp], suite_dir=suite_dir, resume=False, retry={})
            run_dir = link.resolve() if link.exists() else None
            result = _read(run_dir / "result.json", None) if run_dir else None
            sample = _read(run_dir / "sample.json", {}) if run_dir else {}
            if result is None:
                run_dir = None
            check_draw(run_dir, result)
            j = judge(spec, table, result, sample, scales)
            if j["outcome"] is not None:
                _step(tests, j["outcome"], cells)
            state = _state(tests)
            prov = (result or {}).get("provenance") or {}
            line = {"index": index, "record_id": record.get("id"),
                    "run_dir": str(run_dir) if run_dir else None, "stream": STREAM,
                    "host": prov.get("host") or socket.gethostname(), "seat": seat,
                    "unbound": ((result or {}).get("sample") or {}).get("unbound") or [],
                    **j, "state": state, "cells": cells}
            f.write(json.dumps(line) + "\n")
            f.flush()
            (claim_dir / STATE).write_text(json.dumps(
                {"pool": pool_n, "next_index": nxt, "rejected": rejected}) + "\n")
            out.write(f"claim {spec.id}: draw {index} {j['outcome'] or 'not counted'}"
                      f"{' (' + j['error_class'] + ')' if j['error_class'] else ''}: {state}\n")
    return state


# --- the command ----------------------------------------------------------------------------

def claims_dir(project: Path) -> Path:
    """Where a project's claims are opened: <project>/claims/<id>/."""
    return Path(project) / "claims"


def main(argv=None, out=None) -> int:
    """``scensim claim open <spec.yaml>``, ``scensim claim run <id> [--seat N]`` and
    ``scensim claim report <id> [--json <file>]``."""
    import argparse   # noqa: PLC0415
    from scensim import config   # noqa: PLC0415
    from scensim import run as runmod   # noqa: PLC0415
    out = out or sys.stdout
    ap = argparse.ArgumentParser(prog="scensim claim",
                                 description="Open a claim and run its stream "
                                             "(docs/design/testing-framework.md).")
    ap.add_argument("--project", help="the project directory (default: found from the cwd)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    o = sub.add_parser("open", help="freeze a claim spec under <project>/claims/<id>/")
    o.add_argument("spec", help="the claim spec (YAML)")
    r = sub.add_parser("run", help="run an opened claim's stream until its tests end")
    r.add_argument("id", help="the claim's id")
    r.add_argument("--seat", help="the seat to run on (recorded on every line)")
    r.add_argument("--start-stack", action="store_true",
                   help="start the project's stack when none serves it (left up)")
    r.add_argument("--wait", type=float, default=0.0,
                   help="seconds to wait for the stack to be ready")
    p = sub.add_parser("report", help="the claim's verdict, counts, gates and system")
    p.add_argument("id", help="the claim's id")
    p.add_argument("--json", help="also write the report here (scensim.claim/1)")
    a = ap.parse_args(argv)
    try:
        project = config.find_project(a.project or None)
        if a.cmd == "open":
            d = claimmod.open_claim(claimmod.load_spec(a.spec), claims_dir(project))
            out.write(f"opened {d} (spec sha256 {(d / claimmod.SHA_FILE).read_text().strip()})\n")
            return 0
        d = claims_dir(project) / a.id
        if not (d / claimmod.SPEC_FILE).is_file():
            raise claimmod.ClaimRefused(f"claim {a.id}: not opened (no {d / claimmod.SPEC_FILE})")
        if a.cmd == "report":
            from scensim import claim_report   # noqa: PLC0415
            rep = claim_report.report(d)
            out.write(claim_report.format_report(rep))
            if a.json:
                Path(a.json).write_text(json.dumps(rep, indent=2, sort_keys=True) + "\n")
            return 0 if not claim_report.report_problems(rep) else 1
        ctx = runmod.context(project, seat=a.seat, wait=a.wait, start=a.start_stack, out=out)
        state = run_claim(d, ctx, seat=a.seat)
    except (claimmod.ClaimRefused, error_classes.TableError, config.ConfigError,
            runmod.Refused, runmod.NoStack, resultsmod.NotEvaluable) as e:
        sys.stderr.write(f"scensim claim: {e}\n")
        return 2
    except KeyboardInterrupt:
        sys.stderr.write("scensim claim: interrupted; `scensim claim run` resumes the stream\n")
        return 130
    out.write(f"claim {a.id}: {state}\n")
    return 0 if state == "holds" else 1
