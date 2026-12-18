"""A search's stage on seats (testing framework step 8, task 4;
docs/superpowers/plans/2026-12-02-testing-framework-step8.md): every record of the stage run by
scensim.run.run_suite on this host's stack, the only place Autoware runs, and the outcomes
written in the format `scensim-sample search next` (K11) and `explore next` read.

    scensim search run <dir> [--testbench T] [--seat N] [--requirement NAME ...]
                       [--descriptor KIND:SOURCE ...] [--map-dir DIR]

`<dir>` is a K11 search directory (scensim-sample search init), or a cell of an explore
(`<out>/cells/c<i>/`, as `scensim-sample explore next` names it), whose descriptors are then
the explore spec's, by its names. Its current stage is the last
generation's records file, `g<t>.jsonl` or `fresh.jsonl`; the runs are linked under
`<dir>/<stage>.runs/` by their keys (run_suite's suite directory, so a stage stopped half way
resumes and runs only what has no result), and the outcomes go to `<dir>/<stage>.out.jsonl`,
one line a record in the stage's order:

    {record, run_dir, stream: "search", host, seat,
     outcome: {score, error, error_class, verdict, descriptors, system[, why]}}

`outcome` is what K11's `read_outcomes` and explore read; the rest names where the run ran.

- **The score** is the gate scalar (scensim_sampler.gates) over the named safety
  requirements: each one's robustness from result.json's `requirements` block divided by its
  scale, clipped to GATE_CLIP, the minimum. `no_contact` alone at scale 1 is K11's closest gap.
  A quality requirement is refused by name: the score is safety's.
- **An errored run** has `score: null`, `error: true` and its class (scensim.error_classes:
  pilot, harness or unattributed). A run that finished but whose named requirement could not be
  evaluated is an error with `why` naming the requirement: a harness error when the truth
  is missing (the harness did not record what the score needs), unattributed for any other
  cause (a requirement needing a map it was not given), so a bug is seen, not absorbed under
  the harness cap.
- **Never retried**: run_suite gets `retry == {}`. A search's errored draw is an outcome of its
  generation, not a slot to fill again.
- **The system** is the claim's (`scensim.claim.system_under_test`), so an archive can refuse a
  run of another system by the part that differs.
- **Descriptors** (`{name, kind, source}`): a `parameter` is the record's value of `source`,
  else the model's derived value of that name (as the archive's `_value` takes it); a source
  neither holds is refused before any run;
  a `behaviour` is measured from the run's truth trace:
  - `brake_onset_delay`: s from the hazard's onset to the ego's braking. The onset is the
    earliest, over the entities other than the ego, of one at rest (at most 0.2 m/s) starting
    to move (a dart-out, a parked car pulling out) and of one moving starting to brake below
    -1 m/s^2 (R1's lead); the ego brakes at its first frame at or after the onset with a
    longitudinal acceleration below -1 m/s^2. Each change must hold 3 frames in a row, so a
    one-frame dip (a controller's wobble, a bump) is none. The entity is not checked to be in
    the ego's path (no map): the earliest event of any entity is the onset. An onset with no
    braking after it is `"never"`, a value of its own (issue 257: the archive's named extra bin,
    `extra: [never]`); no onset stays undefined;
  - `min_ttc`: the minimum over frames of the requirements' `ttc` quantity, uncapped. It
    needs `--map-dir` and is refused without it: ttc's shared-path test needs the map only
    when something closes ahead, so without one the value would be null exactly then;
  - `max_decel`: the largest deceleration (-ax, m/s^2) held 3 frames in a row (the largest
    over 3-frame windows of the window's least), 0 when the ego never slows.
  A value undefined (no onset, an errored run, no trace) or not finite is null, never an edge
  value: the archive puts it outside.
"""
import argparse
import json
import math
import os
import socket
import sys
from pathlib import Path

from scensim import claim as claimmod, error_classes as ecmod, requirements as reqmod
from scensim import results as resultsmod, truth as truthmod
from scensim_sampler.gates import gate_scalar

STREAM = "search"
EGO = "ego"
KINDS = ("parameter", "behaviour")
BEHAVIOURS = ("brake_onset_delay", "min_ttc", "max_decel")
AT_REST = 0.2            # m/s: an entity at most this fast is at rest (brake_onset_delay)
NEVER = "never"          # brake_onset_delay with an onset and no braking after it (issue 257)
BRAKING = -1.0           # m/s^2: an entity brakes below this longitudinal acceleration
BRAKE_FRAMES = 3         # ... held this many frames in a row (0.15 s at 20 Hz): not one dip
TRUTH_MISSING = "truth unreadable"   # run.requirements_block's words for a missing trace
TABLE = Path(ecmod.__file__).with_name("error_classes.yaml")


class SearchSeatsError(ValueError):
    pass


# --- what is asked ----------------------------------------------------------------------------

def check_scales(scales: dict) -> dict:
    """`{requirement: scale}`, every name a safety requirement with a positive scale."""
    if not scales:
        raise SearchSeatsError("the score needs at least one safety requirement")
    for name, scale in scales.items():
        try:
            req = reqmod.parse(name)
        except Exception as e:   # noqa: BLE001  (the catalogue's refusal, named)
            raise SearchSeatsError(f"requirement {name}: {e}") from None
        if req.kind != "safety":
            raise SearchSeatsError(f"requirement {name} is {req.kind}: the search's score is "
                                   f"over safety requirements only")
        if not (isinstance(scale, (int, float)) and not isinstance(scale, bool) and scale > 0):
            raise SearchSeatsError(f"requirement {name}: scale {scale!r} must be positive")
    return dict(scales)


def check_descriptors(descriptors) -> list:
    out = []
    for d in descriptors or []:
        name, kind, source = d.get("name"), d.get("kind"), d.get("source")
        if not name or not source:
            raise SearchSeatsError(f"descriptor {d!r}: needs a name and a source")
        if kind not in KINDS:
            raise SearchSeatsError(f"descriptor {name}: kind {kind!r}, not one of "
                                   f"{', '.join(KINDS)}")
        if kind == "behaviour" and source not in BEHAVIOURS:
            raise SearchSeatsError(f"descriptor {name}: no behaviour {source!r} (one of "
                                   f"{', '.join(BEHAVIOURS)})")
        out.append({"name": name, "kind": kind, "source": source})
    return out


def explore_spec_of(d):
    """The spec of the explore whose cell `d` is (task 3: `<out>/cells/c<i>/`, its state
    `<out>/explore.json` naming the spec), or None for a search of its own."""
    d = Path(d).resolve()
    state = d.parent.parent / "explore.json"
    if d.parent.name != "cells" or not state.is_file():
        return None
    import yaml
    spec = (state.parent / json.loads(state.read_text())["spec"]).resolve()
    return spec, yaml.safe_load(spec.read_text()) or {}


def descriptors_for(d, given) -> list:
    """The descriptors to write: an explore cell's are the explore spec's, by its names (any
    given as well is refused); a search of its own takes those given."""
    found = explore_spec_of(d)
    if found is None:
        return check_descriptors(given or [])
    spec, doc = found
    if given:
        raise SearchSeatsError(f"{d} is a cell of the explore {spec}; its descriptors are the "
                               f"explore's, so drop --descriptor")
    return check_descriptors([{k: x.get(k) for k in ("name", "kind", "source")}
                              for x in doc.get("descriptors") or []])


def _model(d):
    """The base model of the K11 search directory `d` (its state's spec), for derived values."""
    from scensim_sampler import cellmass, search as k11
    state = json.loads((Path(d) / "state.json").read_text())
    spec = k11.read_spec((Path(d) / state["spec"]).resolve())
    return cellmass.base_model(k11._sampler(spec))     # noqa: SLF001  (K11's own sampler)


def parameter_value(model, values, source):
    """A parameter descriptor's value, as the archive's _value takes it: the record's value,
    else the model's derived value of that name (None when it does not evaluate)."""
    v = (values or {}).get(source)
    if v is not None:
        return v
    if model is not None and source in (getattr(model, "derived", None) or {}):
        from scensim_sampler.cellmass import _derived
        try:
            return _derived(model, source, dict(values or {}))
        except (ValueError, ArithmeticError):
            return None
    return None


def _check_sources(d, records, descriptors, map_dir):
    """Refuse, before any run, a descriptor that would be null on every run: min_ttc without
    the map, and a parameter whose source is neither in a record's values nor one of the
    model's derived values. The model (None when no parameter needs it)."""
    for x in descriptors:
        if x["kind"] == "behaviour" and x["source"] == "min_ttc" and map_dir is None:
            raise SearchSeatsError(f"descriptor {x['name']}: min_ttc needs the map (--map-dir): "
                                   f"without it ttc is undefined whenever something closes "
                                   f"ahead")
    needed = [x for x in descriptors if x["kind"] == "parameter"
              and any(x["source"] not in (r.get("values") or {}) for r in records)]
    if not needed:
        return None
    try:
        model = _model(d)
    except Exception as e:   # noqa: BLE001  (the search's spec or model, named)
        raise SearchSeatsError(f"descriptor {needed[0]['name']}: {needed[0]['source']} is not "
                               f"in every record's values, and the search's model does not "
                               f"load to derive it: {e}") from None
    derived = getattr(model, "derived", None) or {}
    for x in needed:
        if x["source"] not in derived:
            raise SearchSeatsError(f"descriptor {x['name']}: {x['source']} is neither in every "
                                   f"record's values nor a derived value of the model")
    return model


def current_stage(d) -> tuple:
    """(stage name, its records) of a K11 search directory: the last generation's file."""
    d = Path(d)
    state_path = d / "state.json"
    if not state_path.is_file():
        raise SearchSeatsError(f"{d}: no state.json; not a search directory "
                               f"(scensim-sample search init)")
    state = json.loads(state_path.read_text())
    gens = state.get("generations") or []
    if not gens:
        raise SearchSeatsError(f"{state_path}: no generation drawn")
    name = gens[-1]["records"]
    records = [json.loads(x) for x in (d / name).read_text().splitlines() if x.strip()]
    return Path(name).stem, records


# --- one run's outcome ------------------------------------------------------------------------

def _finite(v):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) \
        else None


def descriptor_value(v):
    """A behaviour's value as a descriptor records it: a finite number, NEVER, or None."""
    return v if v == NEVER else _finite(v)


def score_of(result: dict, scales: dict) -> tuple:
    """(score, why): the gate scalar over `scales`' requirements, or (None, why) when one of
    them has no robustness in the result's block."""
    items = ((result.get("requirements") or {}).get("items")) or {}
    rho = {}
    for name in scales:
        it = items.get(name)
        if it is None:
            return None, f"requirement {name}: not in the run's requirements block"
        if "error" in it or "robustness" not in it:
            return None, f"requirement {name}: {it.get('error', 'no robustness')}"
        rho[name] = float(it["robustness"])
    return gate_scalar(rho, scales), None


def _entity_speed(f, prev, name):
    s = f.entities.get(name)
    if s is None:
        return None
    if s.velocity is not None:
        return math.hypot(s.velocity[0], s.velocity[1])
    if prev is None or name not in prev.entities or s.sim_pose is None:
        return None
    p = prev.entities[name].sim_pose
    dt = f.sim_time - prev.sim_time
    if p is None or dt <= 0:
        return None
    return math.hypot(s.sim_pose.x - p.x, s.sim_pose.y - p.y) / dt


def _ax_series(traces):
    """[(sim_time, ax)] of the ego, through the requirements' own `ax` quantity."""
    ax = reqmod.Predicate("ax", "<", 0.0)
    out = []
    for step in reqmod._steps(traces):     # noqa: SLF001  (one definition of ax)
        v = reqmod._value(ax, step, None)  # noqa: SLF001
        if v is not None:
            out.append((step[1].sim_time, v))
    return out


def _first_held(series, holds, k=None):
    """The time of the first entry starting a run of `k` (BRAKE_FRAMES) consecutive entries of
    `series` ([(sim_time, value)]) for which `holds(value)`, or None."""
    k = k or BRAKE_FRAMES
    run = 0
    for i, (_, v) in enumerate(series):
        run = run + 1 if holds(v) else 0
        if run == k:
            return series[i - k + 1][0]
    return None


def _onset(traces):
    """The sim_time of the hazard's onset, or None: the earliest, over the entities other than
    the ego, of an entity at rest (at most AT_REST in every earlier frame) moving faster than
    AT_REST for BRAKE_FRAMES frames, and of a moving entity (faster than AT_REST) braking below
    BRAKING for BRAKE_FRAMES frames. An entity moving at its first sample is never a rest
    start, even if it stops later and moves off (a car at a light): only its braking counts.
    Whether the entity is in the ego's path is not checked
    (no map): the earliest such event of any entity is the onset."""
    best = None
    for t in traces:
        egos = {h.name for h in t.headers if h.kind == "ego"}
        speeds, prev = {}, None
        for f in t.frames:
            for n in f.entities:
                if n not in egos:
                    v = _entity_speed(f, prev, n)
                    if v is not None:
                        speeds.setdefault(n, []).append((f.sim_time, v))
            prev = f
        for vs in speeds.values():
            moving = [i for i, (_, v) in enumerate(vs) if v > AT_REST]
            if moving and moving[0] > 0:     # at rest first: when it starts to move
                cand = _first_held(vs[moving[0]:], lambda v: v > AT_REST)
                if cand is not None and (best is None or cand < best):
                    best = cand
            acc = [(t1, (v1 - v0) / (t1 - t0)) for (t0, v0), (t1, v1) in zip(vs, vs[1:])
                   if t1 > t0 and v0 > AT_REST]
            cand = _first_held(acc, lambda a: a < BRAKING)
            if cand is not None and (best is None or cand < best):
                best = cand
    return best


def behaviour(traces, source, map_dir=None):
    """A behaviour descriptor's value on these traces, None when undefined."""
    if source == "max_decel":
        ax = [a for _, a in _ax_series(traces)]
        k = BRAKE_FRAMES
        if len(ax) < k:
            return None
        # held k frames: the largest over windows of the window's least deceleration
        return max(0.0, max(min(-a for a in ax[i:i + k]) for i in range(len(ax) - k + 1)))
    if source == "brake_onset_delay":
        t0 = _onset(traces)
        if t0 is None:
            return None
        t1 = _first_held([(t, a) for t, a in _ax_series(traces) if t >= t0 - 1e-9],
                         lambda a: a < BRAKING)
        return NEVER if t1 is None else t1 - t0
    if source == "min_ttc":
        ttc = reqmod.Predicate("ttc", ">", 0.0, {"cap_s": math.inf})
        lanelets = reqmod._lanelets(map_dir)   # noqa: SLF001
        vals = [reqmod._value(ttc, s, lanelets) for s in reqmod._steps(traces)]  # noqa: SLF001
        return min(vals) if vals else None
    raise SearchSeatsError(f"no behaviour {source!r}")


def descriptors_of(run_dir, sample, errored, descriptors, map_dir=None, model=None,
                   traces=None) -> dict:
    """The descriptors' values for one run; `traces`, when given, instead of the run's own
    (the batch's slot: its truth.jsonl, issue 254)."""
    out = {}
    for d in descriptors:
        if d["kind"] == "parameter":
            out[d["name"]] = _finite(parameter_value(model, sample.get("values"), d["source"]))
            continue
        if errored:
            out[d["name"]] = None
            continue
        if traces is None:
            try:
                traces = truthmod.load(run_dir)
            except Exception:   # noqa: BLE001  (no trace: undefined, not an error of the search)
                traces = []
        try:
            v = behaviour(traces, d["source"], map_dir)
            out[d["name"]] = descriptor_value(v)
        except reqmod.RequirementError:
            out[d["name"]] = None
    return out


def outcome_of(run_dir, scales, descriptors, table, map_dir=None, model=None) -> dict:
    run_dir = Path(run_dir)
    result = json.loads((run_dir / "result.json").read_text())
    if resultsmod.not_evaluable(run_dir, result):   # issue 202
        resultsmod.refuse_not_evaluable([run_dir], "search")
    sp = run_dir / "sample.json"
    sample = json.loads(sp.read_text()) if sp.is_file() else {}
    o = {"verdict": result.get("verdict")}
    if result.get("verdict") == ecmod.ERROR:
        o.update(score=None, error=True, error_class=ecmod.classify(result, table, EGO))
    else:
        score, why = score_of(result, scales)
        if why is None:
            o.update(score=score, error=False, error_class=None)
        else:   # a missing truth is the harness's; any other cause (a bug) is seen, not absorbed
            o.update(score=None, error=True, why=why,
                     error_class="harness" if TRUTH_MISSING in why else "unattributed")
    o["descriptors"] = descriptors_of(run_dir, sample, o["error"], descriptors, map_dir,
                                      model)
    o["system"] = claimmod.system_under_test(result, sample)
    return o


def outcomes_from_seats(run_dirs, requirements, descriptors, table=None, map_dir=None) -> list:
    """The outcome of each run directory, in order. `requirements`: {name: scale}."""
    scales = check_scales(requirements)
    descriptors = check_descriptors(descriptors)
    table = table or ecmod.load_table(TABLE)
    return [outcome_of(d, scales, descriptors, table, map_dir) for d in run_dirs]


# --- the stage --------------------------------------------------------------------------------

def specs_for_seats(names):
    """The default `specs_for`: each record's run, as `scensim run --replay` builds it, with
    the score's requirements as the suite's entries (so the run's block holds them)."""
    def make(records, project):
        from scensim import run as runmod, sampled as sampledmod
        specs = []
        for r in records:
            try:
                scenario = sampledmod.replay_scenario(r, Path(project))
            except sampledmod.SampleRefused as e:
                raise runmod.Refused(f"record {r.get('id')}: {e}") from None
            spec = runmod.sample_spec(r, scenario)
            spec.requirements = list(names)
            runmod.bind_anchors(spec, Path(project))
            runmod.check_commands(spec, Path(project))
            specs.append(spec)
        return specs
    return make


def _seat(ctx):
    s = (getattr(ctx, "stack", None) or {}).get("seat")
    return s.get("seat") if isinstance(s, dict) else s


def run_stage(d, ctx, requirements, descriptors, runner=None, specs_for=None, host=None,
              table=None, map_dir=None) -> Path:
    """Run the stage's records on `ctx`'s stack and write `<stage>.out.jsonl`; its path."""
    d = Path(d)
    scales = check_scales(requirements)
    descriptors = check_descriptors(descriptors)
    table = table or ecmod.load_table(TABLE)
    stage, records = current_stage(d)
    model = _check_sources(d, records, descriptors, map_dir)
    out = d / f"{stage}.out.jsonl"
    if out.exists():
        raise SearchSeatsError(f"{out}: the stage has its outcomes; step the search "
                               f"(scensim-sample search next {d} --outcomes {out})")
    if runner is None:
        from scensim.run import run_suite as runner
    specs = (specs_for or specs_for_seats(list(scales)))(records, ctx.project)
    suite_dir = d / f"{stage}.runs"
    runner(ctx, specs, suite_dir, True, {})
    run_dirs, missing = [], []
    for r, s in zip(records, specs):
        link = suite_dir / s.key
        if (link / "result.json").is_file():
            run_dirs.append(Path(os.path.realpath(link)))
        else:
            missing.append(r["id"])
    if missing:
        raise SearchSeatsError(f"{len(missing)} of {len(records)} records of {stage} have no "
                               f"run ({', '.join(missing[:5])}); run the stage again, it "
                               f"resumes")
    host = host or socket.gethostname()
    seat = _seat(ctx)
    lines = []
    for r, rd in zip(records, run_dirs):
        o = outcome_of(rd, scales, descriptors, table, map_dir, model)
        lines.append({"record": r["id"], "run_dir": str(rd), "stream": STREAM, "host": host,
                      "seat": seat, "outcome": o})
    tmp = out.with_name(out.name + ".tmp")
    tmp.write_text("".join(json.dumps(x, sort_keys=True) + "\n" for x in lines))
    os.replace(tmp, out)
    return out


# --- the command ------------------------------------------------------------------------------

def _descriptor(text):
    kind, sep, source = text.partition(":")
    if not sep:
        raise argparse.ArgumentTypeError(f"{text!r}: give KIND:SOURCE (parameter:ttc_entry)")
    return {"name": source, "kind": kind, "source": source}


# `search run`'s options for --on batch (scensim_batch.search_exec), refused on seats
BATCH_OPTIONS = ("world", "anchors", "steps", "step_time", "walker", "margin_k", "ttc_length",
                 "corridor", "truth", "walker_source", "pose_source", "aeb_predict", "record",
                 "out")


def main(argv=None, out=None) -> int:
    from scensim import run as runmod
    out = out or sys.stdout
    ap = argparse.ArgumentParser(prog="scensim search",
                                 description="Run a search's stage on this host's stack, or "
                                             "on the batch (--on batch).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run the current stage's records and write its outcomes")
    r.add_argument("dir", help="the search directory (scensim-sample search init)")
    r.add_argument("--testbench", help="the testbench to run on (its stack started when none "
                                       "serves it, and left up)")
    r.add_argument("--project", help="the project directory (without --testbench)")
    r.add_argument("--seat", help="the stack's seat (default: the host settings' seat:)")
    r.add_argument("--logs", help="the log root (default: the host settings' logs:)")
    r.add_argument("--requirement", action="append", metavar="NAME",
                   help="a safety requirement of the score, its catalogue scale (repeatable; "
                        "default no_contact: K11's closest gap)")
    r.add_argument("--descriptor", action="append", type=_descriptor, metavar="KIND:SOURCE",
                   help="parameter:<variable> or behaviour:<brake_onset_delay|min_ttc|"
                        "max_decel> (repeatable)")
    r.add_argument("--map-dir", help="a Lanelet2 map directory or export, for min_ttc")
    r.add_argument("--on", choices=("seats", "batch"), default="seats",
                   help="the executor: this host's stack (seats, the default) or the batch "
                        "(scensim_batch.search_exec, 092 K2.5)")
    b = r.add_argument_group("the batch's (--on batch)")
    b.add_argument("--world", help="the map export (.json)")
    b.add_argument("--anchors", help="the map's anchors.resolved.json (a car-follower's lane)")
    b.add_argument("--steps", type=int, help="each slot's cap (default 400)")
    b.add_argument("--step-time", type=float, help="s (default 0.05)")
    b.add_argument("--walker", help="the entity aeb_ttc brakes for (default walker)")
    b.add_argument("--margin-k", type=float,
                   help="092 K11e: score sloped on the waiting branch, k m per logit of the "
                        "walker's decision margin (default: the closest gap alone)")
    b.add_argument("--ttc-length", type=float,
                   help="092 K13 step v: each slot's minimum time to collision of the ego "
                        "behind --walker (ttc.jsonl), the cars' length in m")
    b.add_argument("--corridor", type=float,
                   help="092 K13 step v (with --ttc-length): a slot whose ego leaves --walker's "
                        "line by more than this many m is invalid, an error row, not judged")
    b.add_argument("--truth", action="store_true",
                   help="092 K11f: also export the batch's truth and stop unless its score "
                        "agrees with the batch's")
    b.add_argument("--walker-source", choices=("lidar", "truth_debug"),
                   help="issue 225: what aeb_ttc brakes on: the car's lidar (default) or "
                        "truth_debug (the walker's true box; purpose: debug only)")
    b.add_argument("--aeb-predict", choices=("crossing",),
                   help="scensim #354: aeb_ttc also counts an obstacle beside the corridor "
                        "moving into it in time (seats' aeb_ttc predict: crossing); default "
                        "off, the batch's law")
    b.add_argument("--pose-source", choices=("sensors", "truth_debug"),
                   help="issue 204: the ego's pose: its sensors (default) or truth_debug (the "
                        "true pose; purpose: debug only)")
    b.add_argument("--record", action="append", metavar="ID",
                   help="rerun this record of the search (repeatable; with --out)")
    b.add_argument("--out", help="where --record's rerun, or a records file's run, goes (a "
                                 "new directory); the batch also takes a records file in "
                                 "place of the search directory")
    try:
        args = ap.parse_args(argv)
    except SystemExit as e:
        return runmod.EXIT_OK if e.code == 0 else runmod.EXIT_REFUSED
    if args.on == "batch":
        from scensim_batch import search_exec
        return search_exec.main_stage(args, out)
    given = [f"--{k.replace('_', '-')}" for k in BATCH_OPTIONS if getattr(args, k) not in
             (None, False)]
    if given:
        sys.stderr.write(f"scensim search: refused: {given[0]} is the batch's: add --on batch\n")
        return runmod.EXIT_REFUSED
    ctx = None
    try:
        names = args.requirement or ["no_contact"]
        scales = check_scales({n: reqmod.parse(n).scale for n in names})
        descriptors = descriptors_for(args.dir, args.descriptor)
        project, start = args.project, False
        if args.testbench:
            found = runmod.open_testbench(args.testbench, args.logs)
            if found is None:
                raise runmod.Refused(f"{args.testbench}: not a testbench")
            project, start = str(found[1]), True
        stage, records = current_stage(args.dir)
        first_map = None
        if records:
            try:
                from scensim import sampled as sampledmod
                sc = sampledmod.replay_scenario(records[0], Path(project or "."))
                first_map = runmod.scenario_map(sc)
            except Exception:   # noqa: BLE001  (the specs refuse it below, by name)
                first_map = None
        ctx = runmod.context(project, args.seat, args.logs, start=start, out=out,
                             map_name=first_map)
        ctx.out = out
        path = run_stage(args.dir, ctx, scales, descriptors, map_dir=args.map_dir)
        out.write(f"outcomes {path}\n")
        return runmod.EXIT_OK
    except (SearchSeatsError, runmod.Refused, resultsmod.NotEvaluable) as e:
        sys.stderr.write(f"scensim search: refused: {e}\n")
        return runmod.EXIT_REFUSED
    except runmod.StackFailed as e:
        sys.stderr.write(f"scensim search: error: {e}\n")
        return runmod.EXIT_INFRA
    finally:
        runmod.release_turn(ctx)


if __name__ == "__main__":
    sys.exit(main())
