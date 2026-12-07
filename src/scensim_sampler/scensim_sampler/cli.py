"""scensim-sample: draw sample records, check them, list the plug-ins.

    scensim-sample draw walker_dartout_dist.xosc -n 100 --seed 7 -o samples.jsonl
    scensim-sample draw walker_dartout.xosc --model models/walker_dartout.yaml -n 100 --seed 7
    scensim-sample draw walker_dartout_dist.xosc --proposal proposals/near_ttc_short.yaml ...
    scensim-sample check samples.jsonl --scenario walker_dartout.xosc
    scensim-sample plugins
    scensim-sample coverage runs/ --catalogue catalogue.yaml --json coverage.json
"""
import argparse
import json
import sys
from pathlib import Path

import yaml

from . import plugins
from .dist import SpecError
from .expr import ExprError
from .record import check, read
from .sampler import Sampler, SamplingError
from .xosc import Scenario


def _knob(text):
    name, sep, value = text.partition("=")
    if not sep or not name.isidentifier():
        raise argparse.ArgumentTypeError(f"a knob is name=value, not {text!r}")
    try:
        v = yaml.safe_load(value)
    except yaml.YAMLError:
        v = value
    return name, v


def _anchors(path):
    """The world's anchors from a YAML file: a testbench.yaml (its world.anchors) or the
    {name: {attribute: value}} mapping itself."""
    if path is None:
        return None
    d = yaml.safe_load(open(path)) or {}
    if isinstance(d, dict) and isinstance(d.get("world"), dict):
        d = d["world"].get("anchors") or {}
    if not isinstance(d, dict):
        raise SystemExit(f"{path}: anchors are {{name: {{attribute: value}}}}")
    return d


def draw(a):
    s = Sampler.from_file(a.file, model=a.model, proposal=a.proposal, knobs=dict(a.knob),
                          anchors=_anchors(a.anchors))
    batch = s.draw(n=a.n, seed=a.seed)
    out = sys.stdout if a.output == "-" else open(a.output, "w")
    try:
        if a.format == "yaml":
            yaml.safe_dump_all(batch.records, out, sort_keys=False)
        else:
            for r in batch.records:
                out.write(json.dumps(r) + "\n")
    finally:
        if out is not sys.stdout:
            out.close()
    summ = batch.summary()
    why = "".join(f"\n  {n} x {w}" for w, n in sorted(summ["rejected_why"].items(),
                                                     key=lambda x: -x[1]))
    nz = ("normaliser: 1 (the weights are exact: the plain estimate applies)"
          if summ["normaliser"] == 1 else f"normaliser: null ({summ['normaliser_why']})")
    print(f"scensim-sample: {summ['records']} records to {a.output}, {summ['rejected']} "
          f"draws rejected{why}\n  {nz}", file=sys.stderr)
    return 0


def check_cmd(a):
    scenario = Scenario(a.scenario) if a.scenario else None
    bad = 0
    total = 0
    for path in a.records:
        for i, r in enumerate(read(path)):
            total += 1
            for p in check(r, scenario=scenario, bound=a.bound):
                bad += 1
                print(f"{path}: record {i}: {p}")
    print(f"scensim-sample: {total} records, {bad} problems", file=sys.stderr)
    return 1 if bad else 0


def coverage_cmd(a):
    from . import coverage as cov  # noqa: PLC0415
    items = []
    runs = [p for p in a.inputs if not p.endswith(".jsonl")]
    for p in a.inputs:
        if p.endswith(".jsonl"):
            items += cov.outcomes_from_jsonl(p)
    if runs:
        items += cov.outcomes_from_runs(runs)
    if not items:
        raise cov.CoverageError("no sample records in " + " ".join(a.inputs))
    cat = cov.load_catalogue(a.catalogue) if a.catalogue else None
    rep = cov.report(items, cat, failure=a.failure, t=a.t, min_runs=a.min_runs)
    sys.stdout.write(cov.format_report(rep))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=2)
            f.write("\n")
        print(a.json)
    return 0


def compilable_cmd(a):
    """Exit 0 when every scenario compiles for a batch, 1 when one is refused."""
    from . import subset
    verdicts = [subset.check(f, ego=a.ego) for f in a.scenarios]
    for v in verdicts:
        print(f"{v.path}: {v.line()}")
        if a.all:
            for r in v.refusals[1:]:
                fix = f"; fix: {r['fix']}" if r["fix"] else ""
                print(f"  also refused: {r['construct']} at {r['at']} ({r['reason']}{fix})")
    if len(verdicts) > 1:
        s = subset.summary(verdicts)
        print(f"{s['compile']} of {s['scenarios']} compile ({s['compile_unconditionally']} "
              f"unconditionally, {s['conditional']} if the slot provides more), "
              f"{s['refused']} refused")
    if a.json:
        with open(a.json, "w") as f:
            json.dump({"format": "scensim.compilable/1", "ego": a.ego,
                       "scenarios": [v.to_dict() for v in verdicts],
                       "summary": subset.summary(verdicts)}, f, indent=2)
            f.write("\n")
    return 0 if all(v.compiles for v in verdicts) else 1


def search_cmd(a):
    from . import search as S
    if a.step == "init":
        st = S.init(a.spec, a.output)
        g = st["generations"][-1]
        print(f"search {st['id']}: g0 drawn, {a.output}/{g['records']} (the base's acceptance "
              f"{st['z_base']:.4g}); run them, then: search next {a.output} --outcomes <jsonl>")
        return 0
    if a.step == "next":
        if (a.outcomes is None) == (a.fallback is None):
            raise SystemExit("search next: give --outcomes, or --fallback mc N (issue 162), "
                             "not both")
        fb = None
        if a.fallback is not None:
            kind, n = a.fallback
            try:
                fb = (kind, int(n))
            except ValueError:
                raise SystemExit(f"--fallback {kind} {n}: N is a count of records")
        st = S.next_step(a.dir, a.outcomes, fallback=fb)
        g = st["generations"][-1]
        if st["phase"] == "fallback":
            print(f"search {st['id']}: the plain Monte Carlo fallback, {fb[1]} records from the "
                  f"base: {a.dir}/{g['records']}; run them, then: search next {a.dir} "
                  f"--outcomes <jsonl>")
        elif st["phase"] == "done":
            S.print_report(S.report(a.dir), sys.stdout)
        else:
            prev = st["generations"][-2]
            print(f"search {st['id']}: g{prev['generation']} level {prev['level']}, elite "
                  f"{prev['elite']}; drew {g['stage']} g{g['generation']}: "
                  f"{a.dir}/{g['records']}")
        return 0
    rep = S.report(a.dir)
    if a.json:
        Path(a.json).write_text(json.dumps(rep, indent=1, sort_keys=True) + "\n")
    S.print_report(rep, sys.stdout)
    return 0


def explore_cmd(a):
    from . import explore as X
    if a.step == "report":
        rep = X.report(a.dir, pooled=a.pooled, summed=a.summed, mass_draws=a.mass_draws)
        if a.json:
            Path(a.json).write_text(json.dumps(rep, indent=1, sort_keys=True) + "\n")
        if rep.get("debug"):     # issue 234
            from . import search as S
            print(f"{S.DEBUG_BANNER}: its runs' pilot read the ground truth "
                  f"({', '.join(rep['debug_options'])}; issue 234)")
        for c in rep["cells"]:
            cond = c["conditional"]
            print(f"{c['key']}: {c['steps']} steps" + ("" if cond is None else
                  f"; P(failure | cell) {cond['p']:.4g} {cond.get('interval')}")
                  + ("" if c["joint"] is None else f"; joint {c['joint']['p']:.4g}"))
        if "summed_joint" in rep:
            print(f"summed joint over the declared exposure: {rep['summed_joint']['p']:.4g}")
        return 0
    st = (X.init(a.spec, a.output) if a.step == "init" else X.next_step(a.dir, a.outcomes))
    out = a.output if a.step == "init" else a.dir
    if st["phase"] == "done":
        print(f"explore {st['id']}: done ({st['stop']}); explore report {out}")
    else:
        c = st["current"]
        print(f"explore {st['id']}: step {c['step']}, cell {c['cell']}: run {out}/{c['records']} "
              f"(the K11 directory {out}/{c['dir']}), then: explore next {out} --outcomes <jsonl>")
    return 0


def list_plugins(a):
    for name, target in sorted(plugins.known().items()):
        print(f"{plugins.PREFIX}{name}  {target}")
    return 0


def knob_check_cmd(a):
    """scensim #156: per search, its records that ran at another knob value than the spec's."""
    from . import knobcheck
    found = knobcheck.check(*a.dirs)
    if a.json:
        print(json.dumps(found, indent=1, sort_keys=True))
    else:
        for f in found:
            line = f"{f['status']:9} {f['dir']}: {f['disagree']} of {f['records']} records"
            if f["status"] == "disagree":
                line += f", knobs {f['knobs']}, ran at {f['ran_at']}"
            elif f["status"] == "unchecked":
                line += f": {f['why']}"
            print(line)
        bad = sum(f["disagree"] for f in found)
        print(f"{len(found)} searches, {bad} records ran at another knob value, "
              f"{sum(f['status'] == 'unchecked' for f in found)} unchecked")
    return 1 if any(f["status"] == "disagree" for f in found) else 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="scensim-sample", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("draw", help="draw sample records")
    d.add_argument("file", help="a ParameterValueDistribution .xosc, or a scenario with --model")
    d.add_argument("-n", type=int, help="samples (default: numberOfTestRuns; deterministic: "
                                        "every row)")
    d.add_argument("--seed", type=int, help="the run seed (default: randomSeed)")
    d.add_argument("--model", help="a model file, for a scenario without a distribution file")
    d.add_argument("--proposal", help="a proposal file: draw from it, weighted against its base")
    d.add_argument("--knob", type=_knob, action="append", default=[],
                   help="name=value: a world knob the constraints and the cell may read")
    d.add_argument("--anchors", help="a testbench.yaml (its world.anchors), or a YAML file of "
                   "{anchor: {attribute: value}}: the world's anchor attributes, read as "
                   "anchor.<name>.<attribute>")
    d.add_argument("-o", "--output", default="-", help="the records (default: stdout)")
    d.add_argument("--format", choices=("jsonl", "yaml"), default="jsonl")
    d.set_defaults(func=draw)
    c = sub.add_parser("check", help="check sample records")
    c.add_argument("records", nargs="+", help=".jsonl or YAML files")
    c.add_argument("--scenario", help="the scenario the records must match")
    c.add_argument("--bound", action="store_true", help="world and car are required")
    c.set_defaults(func=check_cmd)
    kc = sub.add_parser("knob-check", help="records that ran at another knob value than their "
                                           "search's (scensim #156); read only")
    kc.add_argument("dirs", nargs="+", help="directories holding searches or explores")
    kc.add_argument("--json", action="store_true", help="the findings as JSON")
    kc.set_defaults(func=knob_check_cmd)
    v = sub.add_parser("coverage", help="the coverage report: categories, conditions, rates")
    v.add_argument("inputs", nargs="+", help="run directories, directories of runs, or .jsonl "
                                             "files of {record, outcome}")
    v.add_argument("--catalogue", help="the categories, cell levels, t and exposure the study "
                                       "declares")
    v.add_argument("--failure", choices=("verdict", "contact", "either"), default="verdict",
                   help="what counts as a failure (default: the run's verdict)")
    v.add_argument("-t", type=int, help="t of the t-wise condition coverage (default: the "
                                        "catalogue's, else 2)")
    v.add_argument("--min-runs", type=int, default=3,
                   help="judged runs that cover a cell or a t-tuple (default 3)")
    v.add_argument("--json", help="also write the report here (scensim.coverage/1)")
    v.set_defaults(func=coverage_cmd)
    k = sub.add_parser("compilable", help="whether a scenario compiles for a batch executor, "
                                          "or the first construct that does not")
    k.add_argument("scenarios", nargs="+", help=".xosc, SSv2's YAML scenario format, or a "
                                                "distribution (read through to its scenario)")
    k.add_argument("--ego", choices=("policy", "seats"), default="policy",
                   help="policy (default): the ego is replaced by the batch's policy; seats: "
                        "an ego driven by an autopilot is refused")
    k.add_argument("--all", action="store_true", help="list every refusal, not only the first")
    k.add_argument("--json", help="also write the verdicts here (scensim.compilable/1)")
    k.set_defaults(func=compilable_cmd)
    s = sub.add_parser("search", help="the cross-entropy search over one cell (purpose B, "
                                      "roadmap 092 K11), stepped from outside")
    ss = s.add_subparsers(dest="step", required=True)
    si = ss.add_parser("init", help="start a search: g0 and its draws")
    si.add_argument("spec", help="the search's spec (search: 1)")
    si.add_argument("-o", "--output", required=True, help="a new directory for the search")
    sn = ss.add_parser("next", help="read a generation's outcomes; draw the next (or the "
                                    "fresh stage, or finish)")
    sn.add_argument("dir")
    sn.add_argument("--outcomes", help="a JSONL of {record, outcome: {score, error}}, every "
                                       "record of the stage")
    sn.add_argument("--fallback", nargs=2, metavar=("mc", "N"),
                    help="for a finished search that did not converge (issue 162): draw N "
                         "records from the base, whose plain Monte Carlo rate the report then "
                         "gives; run them and read them with --outcomes")
    sr = ss.add_parser("report", help="the estimate and the failures found")
    sr.add_argument("dir")
    sr.add_argument("--json", help="also write the report here (scensim.search/2)")
    s.set_defaults(func=search_cmd)
    x = sub.add_parser("explore", help="the bandit over cells, K11 within each, the failure "
                                       "archive (testing framework step 8), stepped from outside")
    xs = x.add_subparsers(dest="step", required=True)
    xi = xs.add_parser("init", help="start an explore: the first cell's draws")
    xi.add_argument("spec", help="the explore's spec (explore: 1)")
    xi.add_argument("-o", "--output", required=True, help="a new directory for the explore")
    xn = xs.add_parser("next", help="read a stage's outcomes; archive, bandit, the cell's search; "
                                    "the next draws")
    xn.add_argument("dir")
    xn.add_argument("--outcomes", required=True, help="a JSONL of {record, outcome: {score, "
                                                      "error, descriptors, system}}")
    xr = xs.add_parser("report", help="per cell, the archive ranked by the base, the bandit")
    xr.add_argument("dir")
    xr.add_argument("--json", help="also write the report here (scensim.explore/1)")
    xr.add_argument("--mass-draws", type=int, default=100_000,
                    help="draws from the base for the archive's bin masses (default 100000)")
    xr.add_argument("--pooled", action="store_true", help=argparse.SUPPRESS)
    xr.add_argument("--summed", action="store_true",
                    help="also the summed joint over the cells: refused unless every cell has a "
                         "joint (a fixed-value cell needs a declared exposure weight, issue 256)")
    x.set_defaults(func=explore_cmd)
    p = sub.add_parser("plugins", help="the sampler plug-ins found")
    p.set_defaults(func=list_plugins)
    a = ap.parse_args(argv)
    try:
        return a.func(a)
    except (SpecError, SamplingError, ExprError, plugins.PluginError, ValueError) as e:
        print(f"scensim-sample: {e}", file=sys.stderr)
        return 2
    except OSError as e:   # a file that is not there, or not readable
        print(f"scensim-sample: {e.filename or ''}: {e.strerror or e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
