"""``scensim run <scenario|suite>``: runs and suites against the project's live stack.

docs/design/projects-and-pilots.md, "Runs" and "Suites". The stack is found through
``<logs>/<project>/seat-<n>-current/stack.json``; a run refuses (3) a stack that is missing,
not running, not ready, or whose fingerprint differs from the project's (naming what).

Each run on its scenario's map: when the stack's pilots are on another (or on none yet),
the runner asks the stack's keeper to move them (``switch-request.json``, answered in
stack.json; scensim.stack) and waits for the answer; a map that is not fetched, or not one of the
stack's, is refused. A run on the stack's map restarts nothing. A suite's runs are ordered by
map (the stack's current map first, then by first appearance; stable within a map), after
``--shard`` picks its share, so that shards agree across hosts.

Each run: ``runs/<id>/`` (``<project>/runs`` links to ``<logs>/<project>/runs``),
``resolved.yaml``; ``lifetime: run`` pilots started (a nested play_launch each, in its
domain) and every pilot's readiness waited for; the stack's log sizes noted; SSv2
(``scenario.launch.xml`` as a nested play_launch in the scenario domain, parameters as its
``override_parameters``); its end waited for (``timeout``); the slices cut, the timeline
built, ``result.json`` written, ``logging.keep`` applied, one line printed.

A suite file: ``scenarios`` (files, directories), ``parameters`` (a grid: every combination),
``cases`` (a list of parameter sets, each run as it is, times the grid), ``distribution``
(OpenSCENARIO ParameterValueDistribution files, handed to SSv2 as they are, one run each),
``repetitions``, ``seed`` (run 0 gets it, run k a seed derived from it: ``seed_scheme``,
``seedseq-v1`` by default or ``plus-k`` for seed + k, #48; ``--seeds A-B`` gives seeds A to B, one
run each), ``expect`` (scenario ->
verdict), ``retry`` (``{on: error, times: n}``), ``pilot_args`` (entity -> launch arguments
for its ``lifetime: run`` pilot), ``logging``. A suite's runs are linked from
``<logs>/<project>/suites/<suite>[_shard-i-of-n]/``, which gets ``summary.csv`` and a merged
``junit.xml``; ``--resume`` skips the runs linked there with a result.

``--start-stack``: when the project has no live stack, the runner starts one (play_launch of
``scensim_launch scensim.launch.xml`` for the project, on the first free seat, in its own session,
its console under ``<logs>/<project>/stack-launches/``), waits for it to be ready, and
leaves it up after the runs. ``--stop-stack``: the same, and the stack it started is stopped
after the runs (SIGINT to its process group, then SIGTERM, SIGKILL). A stack already up is
used and never stopped; one that differs from the project is refused, never replaced.

Exit codes: 0 every run as expected (passed, or the suite's ``expect``), 1 a scenario failed,
2 an infrastructure error, 3 refused, 4 a debug run (issue 195: a pilot's
``direct_localization``), whatever its verdict: never an evaluation.
"""
import argparse
import dataclasses
import fcntl
import itertools
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from scensim import budget as budgetmod, config, judges as judgesmod, project as projectmod, results
from scensim import record as recordmod, runs as runsmod, slices, stack as stackmod, timeline
from scensim import episodes as episodesmod, frames as framesmod, ssv2 as ssv2mod, tools as toolsmod
from scensim import cores as coresmod
from scensim import crashloop, launcher as launchermod, signals as signalsmod, world as worldmod
from scensim import attachments as attachmentsmod, knobs as knobsmod, sampled as sampledmod
from scensim import gnss_seed as gnssmod
from scensim import requirements as reqmod, truth as truthmod
from scensim import anchors as anchorsmod
from scensim import lockstep as lockstepmod
from scensim import pilot_maps as pilotmapsmod
from scensim import seed_scheme as seedschememod
from scensim_sampler.bindings import written
from scensim import stage as stagemod
from scensim import simulator as simmod, testbenches
from scensim.findings import ros_args

EXIT_OK, EXIT_FAILED, EXIT_INFRA, EXIT_REFUSED = 0, 1, 2, 3
EXIT_DEBUG = 4  # issue 195: a debug run, whatever its verdict; worst of all, so a suite says so
DEFAULT_TIMEOUT = 400          # scenario.launch.xml's global_timeout
END_MARGIN = 120               # past global_timeout before the runner stops SSv2 itself
READY_TIMEOUT = 600
SWITCH_TIMEOUT = 180           # the keeper stopping and starting the pilots (not their readiness)
JUNIT = Path("scenario_test_runner") / "result.junit.xml"
DEFAULT_LOGGING = {"capture": "standard", "keep": {"passed": "result", "failed": "full",
                                                   "error": "full"}}


class Refused(Exception):
    pass


class NoStack(Refused):
    """No live stack of the project (``--start-stack`` starts one)."""


class StackFailed(Exception):
    """A stack the runner started did not come up (an infrastructure error, exit 2)."""


# --- run specs ------------------------------------------------------------------------------

@dataclass
class RunSpec:
    scenario: Path
    parameters: dict = field(default_factory=dict)
    repetition: int = 0
    seed: int = None
    expect: str = None
    pilot_args: dict = field(default_factory=dict)
    logging: dict = field(default_factory=dict)
    distribution: bool = False
    timeout: float = None
    ssv2: dict = field(default_factory=dict)   # the suite's and its item's (scensim.ssv2)
    sample: dict = None      # its sample record, as drawn (scensim.sampled; roadmap 092 K3)
    replay_of: str = None    # a replay: the run it replays, or None for a record file
    # the parameters bound to the world's anchors (092 K9b): {parameter: {value, anchor,
    # source}}, set before SSv2 starts; None when the scenario binds none
    anchors: dict = None
    # `--replay --pre-roll` (092 E1b row 2): {"mode", "lanes"[, "info"]}, set by check_pre_roll
    pre_roll: dict = None
    # the suite's `requirements:` entries (testing framework T2): over the scenario's own
    # (its scensim.requirements property) by name; evaluated after the run
    requirements: list = field(default_factory=list)
    # how ``seed`` came from the suite's base seed (scensim.seed_scheme, #48); None for a run
    # with no seed or one whose seed is its own (a sample record's)
    seed_scheme: str = None
    seed_base: int = None

    def __post_init__(self):
        # its own parameters: binding the world's anchors writes into them, and the specs of
        # one combination (repetitions, --seeds) were handed one dict (issue 126)
        self.parameters = dict(self.parameters or {})

    @property
    def key(self) -> str:
        parts = [_token(self.scenario.stem)]
        if self.sample is not None:   # a record's values are many and long: its index names it
            idx = self.sample["sampler"]["index"]
            return f"{parts[0]}_s{idx}" + ("_replay" if self.replay_of is not None
                                           else f"_r{self.repetition}")
        parts += [f"{_token(k)}-{_token(v)}" for k, v in self.parameters.items()]
        return "_".join(parts) + f"_r{self.repetition}"


def _token(v) -> str:
    return re.sub(r"[^A-Za-z0-9_.+-]+", "-", str(v)).strip("-") or "x"


def is_suite(path: Path) -> bool:
    if path.suffix not in (".yaml", ".yml"):
        return False
    try:
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError):
        return False
    return isinstance(data, dict) and "OpenSCENARIO" not in data


def _resolve(item, project: Path, base: Path) -> Path:
    if str(item).startswith("pkg://"):   # another package's file (081; issue 054)
        try:
            return config.pkg_path(str(item))
        except config.ConfigError as e:
            raise Refused(str(e)) from None
    p = Path(str(item)).expanduser()
    if p.is_absolute():
        return p
    for root in (project, base):
        if (root / p).exists():
            return (root / p).resolve()
    return (project / p).resolve()


def _rel(project: Path, p: Path) -> str:
    try:
        return Path(p).resolve().relative_to(project.resolve()).as_posix()
    except ValueError:
        return str(p)


def grid(parameters: dict) -> list:
    """Every combination of a ``parameters:`` mapping, in its order; [{}] when empty."""
    if not parameters:
        return [{}]
    names = list(parameters)
    values = [v if isinstance(v, list) else [v] for v in parameters.values()]
    return [dict(zip(names, combo)) for combo in itertools.product(*values)]


def _expect_for(expect: dict, project: Path, scenario: Path):
    rel = _rel(project, scenario)
    for k, v in (expect or {}).items():
        k = str(k)
        if rel == k or rel.endswith("/" + k) or rel == f"scenarios/{k}":
            return v
    return None


def expand(target: Path, project: Path, repeat: int = None, params: dict = None,
           seed: int = None, seed_scheme: str = None) -> tuple:
    """``(specs, suite settings or None)`` for a scenario file or a suite file. ``seed``
    (``--seeds``) is the base seed, over a suite's own ``seed``; repetition k's seed is derived
    from it by ``seed_scheme`` (``--seeds``: plus-k), else the suite's ``seed_scheme``, else
    seedseq-v1 (#48). Each spec's anchor-bound parameters are set from the world's anchors
    (092 K9b)."""
    specs, suite = _expand(target, project, repeat, params, seed, seed_scheme)
    if suite is not None:
        check_suite_truth_debug(target, suite, project)
    for s in specs:
        bind_anchors(s, project)
        check_commands(s, project)
        check_pilot_map(s, project)
        warn_lane_positions(s, project)
        check_layouts(s, project)
    return specs, suite


def check_suite_truth_debug(target: Path, suite: dict, project: Path):
    """092 E1b row 2 (133, the user's no-truth rule): a suite is an evaluation, so a pilot
    whose aeb_ttc reads truth_debug is refused in it, by the testbench's config or by the
    suite's pilot_args; one run (a scenario, a replay) may use it, marked debug."""
    try:
        pilots = config.project_settings(project).get("pilots") or {}
    except config.ConfigError:
        return   # no testbench file (a bare scenario directory): no pilots to check
    over = suite.get("pilot_args") or {}
    for key, p in pilots.items():
        if not isinstance(p, dict):
            continue
        entity = p.get("entity") or key
        spec = dict(p, args={**(p.get("args") or {}), **(over.get(entity) or {})})
        if stackmod.aeb_truth_debug(spec, project):
            raise Refused(f"{Path(target).name}: pilots.{key} runs aeb_ttc truth_debug, a debug "
                          f"pilot (the walker's true box): a suite is an evaluation and refuses "
                          f"it; run its scenarios one at a time, marked debug, or use source: "
                          f"lidar")


def warn_lane_positions(spec, project: Path, out=None):
    """Issue 166: warn when a run's parameters put a LanePosition inside a reversed stretch of
    SSv2's spline (an entity placed there faces backward); a written-in one `scensim check`
    refuses."""
    path = Path(spec.scenario)
    name = scenario_map(path)
    md = Path(project) / "assets" / "maps" / name if name else None
    if path.suffix != ".xosc" or md is None or not md.is_dir() \
            or "LanePosition" not in path.read_text(errors="replace"):
        return
    from scensim import lane_positions as lanepos   # noqa: PLC0415
    from scensim_sampler.xosc import Scenario   # noqa: PLC0415
    try:
        values = {k: v for k, (_t, v) in Scenario(path).parameters.items()}
    except Exception:    # noqa: BLE001 - a scenario that does not parse is refused elsewhere
        return
    values.update(spec.parameters or {})
    try:
        msgs = lanepos.run_warnings(path, md, values)
    except lanepos.MapUnreadable as e:   # a warning's check never stops a run
        msgs = [str(e)]
    for msg in msgs:
        (out or sys.stderr).write(f"warning  {path.name}: {msg}\n")


def run_layouts(spec, project: Path) -> list:
    """The prop layouts a spec's knobs name (092 K9f-b; scensim.layouts.for_run)."""
    from scensim import layouts as layoutsmod   # noqa: PLC0415
    if Path(spec.scenario).suffix != ".xosc" or "scensim.knob." not in \
            Path(spec.scenario).read_text(errors="replace"):
        return []
    try:
        world = (config.project_settings(project).get("world") or {})
    except config.ConfigError:
        return []
    return layoutsmod.for_run(project, Path(spec.scenario), spec.parameters,
                              world.get("knobs") or {}, scenario_map(Path(spec.scenario)),
                              distribution=bool(spec.distribution))


def run_zones(spec, project: Path) -> list:
    """The zones a spec's knobs set (092 K9f-a; scensim.zones.for_run). ZoneError, by name, for
    what that refuses, and for zones whose read-back the gap trace would not hold."""
    from scensim import zones as zonesmod   # noqa: PLC0415
    if Path(spec.scenario).suffix != ".xosc" or "scensim.knob." not in \
            Path(spec.scenario).read_text(errors="replace"):
        return []
    try:
        settings = config.project_settings(project)
    except config.ConfigError:
        return []
    world = settings.get("world") or {}
    zs = zonesmod.for_run(project, Path(spec.scenario), spec.parameters,
                          world.get("knobs") or {}, scenario_map(Path(spec.scenario)),
                          simulator=settings.get("simulator"),
                          distribution=bool(spec.distribution), settings=settings)
    if zs and not (settings.get("logging") or {}).get("gap_trace", True):
        raise zonesmod.ZoneError(f"knob {zs[0]['knob']}: a zone's read-back is read from the gap "
                                 "trace, which logging.gap_trace: false turns off")
    return zs


def run_roads(spec, project: Path) -> list:
    """The road condition a spec's knobs set (scensim #53; scensim.roads.for_run): [] or one
    {knob, value, road}. RoadError, by name, for what that refuses. The simulator's own refusal
    (CARLA without physics: none) is the knob plan's."""
    from scensim import roads as roadsmod   # noqa: PLC0415
    if Path(spec.scenario).suffix != ".xosc" or "scensim.knob." not in \
            Path(spec.scenario).read_text(errors="replace"):
        return []
    try:
        settings = config.project_settings(project)
    except config.ConfigError:
        return []
    return roadsmod.for_run(Path(spec.scenario), spec.parameters,
                            (settings.get("world") or {}).get("knobs") or {})


def check_layouts(spec, project: Path, out=None):
    """Refuse, before any run, a spec whose knobs name a layout that cannot be added, or set
    zones that cannot be (092 K9f-a): the copy is written once, with both, as the run does.
    Then warn of a lane prop the run's layout places inside a reversed stretch of SSv2's spline
    (issue 174): outside the refusal, so a map that does not load is a warning, never a refusal."""
    from scensim import layouts as layoutsmod, zones as zonesmod   # noqa: PLC0415
    try:
        lays = run_layouts(spec, project)
        zs = run_zones(spec, project)
        rs = run_roads(spec, project)
        if lays or zs or rs:
            layoutsmod.inject(Path(spec.scenario), [p for x in lays for p in x["props"]],
                              zonesmod.properties(zs), rs)
    except (layoutsmod.LayoutError, zonesmod.ZoneError, ValueError) as e:
        raise Refused(f"{Path(spec.scenario).name}: {e}") from None
    warn_layout_stretches(spec, project, lays, out)


def warn_layout_stretches(spec, project: Path, lays: list, out=None):
    """Issue 174: a warning for each lane prop of the run's layouts inside a reversed stretch;
    a map that does not load is said, never a stopped run (as warn_lane_positions)."""
    name = scenario_map(Path(spec.scenario))
    md = Path(project) / "assets" / "maps" / name if name else None
    if md is None or not md.is_dir() or not any("lanelet" in p for x in lays for p in x["props"]):
        return
    from scensim import lane_positions as lanepos   # noqa: PLC0415
    try:
        msgs = [m for x in lays for m in lanepos.placed_problems(md, x["layout"], x["props"])]
    except lanepos.MapUnreadable as e:   # a warning's check never stops a run
        msgs = [str(e)]
    for msg in msgs:
        (out or sys.stderr).write(f"warning  {Path(spec.scenario).name}: {msg}\n")


def command_check(traces, claimers) -> tuple:
    """``(result.json's commands block, why the run is an error run or None)`` for a run whose
    attachments ``claimers`` command entities (092 K12, D7). The why is a ``results.Infra``:
    ``command_foreign`` when, under lockstep, a follower that does not own an entity commanded
    it or an entity changed owner (scensim #178: the run was not driven by its own attachments
    alone), else ``command_lag``. A truth with no frame is no lag: the scenario never ran (SSv2
    refused it, say), and the run's own error says so."""
    block = truthmod.commands(traces, lockstep=all(a.get("lockstep") for a in claimers))
    if block is None:
        if not any(t.frames for t in traces):
            return None, None
        return None, results.Infra("command_lag", "the truth file has no commanded entity's "
                                   "cmd_frame, so the commands' lag is unknown")
    if block["ok"]:
        return block, None
    if block["mode"] == "lockstep" and (block["foreign"] or block["owner_changes"]):
        return block, results.Infra(
            "command_foreign",
            f"lockstep: the tick gate refused {block['foreign']} foreign command(s) from a "
            f"follower that does not own its entity, and saw {block['owner_changes']} owner "
            "change(s): a process other than this run's attachments commanded its entities (a "
            "leftover attachment? the world server's log names each source; scensim #178)")
    bad = {n: e for n, e in block["entities"].items()
           if e.get("lost_frames") or e.get("unmatched_frames")
           or e.get("uncommanded_frames", 0) > 1
           or (e.get("lag_frames") or {}).get("max", 1) != 1
           or (e.get("lag_frames") or {}).get("p50", 1) != 1}
    n, e = next(iter(bad.items())) if bad else ("?", {})
    return block, results.Infra(
        "command_lag",
        f"lockstep: {n}'s commands were not the previous frame's at every frame (lag "
        f"{e.get('lag_frames')}, {e.get('lost_frames', 0)} lost, "
        f"{e.get('unmatched_frames', 0)} unmatched, "
        f"{e.get('uncommanded_frames', 0)} before its first; gate misses "
        f"{block['gate_misses']}, unknown entities {block['unknown_entity']})")


def check_pilot_map(spec, project: Path):
    """Refuse, before any run, a spec whose pilot map variant (FileHeader scensim.pilot_map,
    092 K9 CS3) the world does not declare for the scenario's map."""
    if spec.distribution or pilotmapsmod.BIND not in Path(spec.scenario).read_text(errors="replace"):
        return
    m = scenario_map(spec.scenario)
    if not m:
        return
    try:
        world = (config.project_settings(project).get("world") or {})
    except config.ConfigError:
        world = {}
    try:
        pilotmapsmod.resolve(world.get(pilotmapsmod.KEY), m, spec.scenario, spec.parameters)
    except pilotmapsmod.PilotMapError as e:
        raise Refused(str(e)) from None


def check_commands(spec, project: Path):
    """Refuse a spec whose commanded entities (controller ``model``) and the testbench's
    attachments' ``commands:`` claims do not match, or exceed the gate's bounds (092 K12, D1 and
    D4): before SSv2 starts, by name."""
    path = Path(spec.scenario)
    if path.suffix != ".xosc":
        return
    try:
        sc = projectmod.read_scenario(path)
    except (ValueError, OSError):
        return   # the run reports an unreadable scenario itself
    try:
        settings = config.project_settings(project)
    except config.ConfigError:
        settings = {}   # no project file: the run refuses that itself, later
    attached = settings.get("attachments") or []
    if not attachmentsmod.commanded(sc.entities) and not attachmentsmod.claims(attached):
        return
    probs = (attachmentsmod.initial_speed_problems(path, sc.entities, settings.get("simulator"))
             + attachmentsmod.command_problems(attached, sc.entities))
    if probs:
        raise Refused(f"{path}: " + "; ".join(probs))


def pilot_params(sc, parameters: dict) -> dict:
    """The values a run's pilots fill ``{param:<name>}`` from (#385): the scenario's declared
    defaults (its ParameterDeclarations), then the run's own (``--param``, a suite's
    ``parameters:`` or ``cases:``), which win."""
    return {**(getattr(sc, "parameters", None) or {}), **(parameters or {})}


def _anchor_scenario(spec):
    """The scensim_sampler Scenario a spec runs (a distribution: its ScenarioFile's), or None
    for a file the sampler does not read (an SSv2 YAML scenario)."""
    from scensim_sampler.dist import SpecError   # noqa: PLC0415
    from scensim_sampler.xosc import Scenario    # noqa: PLC0415
    path = Path(spec.scenario)
    if path.suffix != ".xosc":
        return None
    try:
        sc = projectmod.read_scenario(path)
        if sc.distribution_of is not None and "$(" not in sc.distribution_of:
            t = Path(sc.distribution_of)
            path = t if t.is_absolute() else path.parent / t
        # only a scenario that binds anchors is read by the sampler's parser, which refuses
        # what it does not model (a parameter type it does not cast); the rest run as before
        if "scensim.anchor." not in path.read_text(errors="replace"):
            return None
        return Scenario(path)
    except (ValueError, OSError):
        return None
    except SpecError as e:
        raise Refused(str(e)) from None


def bind_anchors(spec, project: Path):
    """Set a spec's anchor-bound parameters (FileHeader scensim.anchor.<parameter>, 092 K9b)
    from the world's anchors, before SSv2 starts. A sample record's values are checked against
    them, not replaced: a record drawn on other anchors, or edited, is refused. An s off its
    lane is refused. SSv2's own distribution cannot set them per run, so it is refused."""
    from scensim_sampler import anchors as A     # noqa: PLC0415
    from scensim_sampler.dist import SpecError   # noqa: PLC0415
    sc = _anchor_scenario(spec)
    if sc is None or not sc.anchor_bindings:
        return
    where = Path(spec.scenario).name
    if spec.distribution:
        raise Refused(f"{where}: its scenario binds parameters to the world's anchors "
                      f"(scensim.anchor.{next(iter(sc.anchor_bindings))}), which SSv2's own "
                      f"distribution cannot set per run: draw it with a suite's sample: instead")
    try:
        anchors = _anchors_for(project, spec.scenario) or {}
        if sc.occluders:      # the scenario's own (093 D2), as the sampler merges them
            anchors = A.merge(anchors, sc.occluders)
        numbers, functions = A.env(anchors)
    except A.AnchorError as e:
        raise Refused(f"{where}: {e}") from None
    vals = {k: v for k, (_t, v) in sc.parameters.items()}
    vals.update(spec.parameters)
    out = {}
    for param, text in sc.anchor_bindings.items():
        here = f"{where}: scensim.anchor.{param}"
        if spec.sample is None and param in spec.parameters:
            raise Refused(f"{here}: {param} is bound to the world's anchor {text}; it is not "
                          f"given (--param, a suite's parameters: or cases:)")
        try:
            v = A.bind(text, vals, numbers, functions, here)
            if isinstance(v, float) and v.is_integer() and sc.parameters[param][0] != "double":
                v = int(v)
            v = sc.cast(param, v)
        except (A.AnchorError, SpecError) as e:
            raise Refused(str(e)) from None
        if spec.sample is not None:
            got = spec.parameters.get(param)
            same = (abs(float(got) - v) <= 1e-9 if isinstance(v, float) and got is not None
                    else got == v)
            if not same:
                raise Refused(f"{here}: the record's {param} is {got!r}, the world's anchor "
                              f"gives {v!r}: the record was drawn on other anchors, or edited")
        spec.parameters[param] = vals[param] = v
        ref = A.parse_binding(text)[0]
        name = vals.get(ref[1:]) if ref.startswith("$") else ref
        out[param] = {"value": v, "anchor": written(text),   # as the scenario writes it (131)
                      "source": (anchors.get(name) or {}).get("source")}
    spec.anchors = out


def _expand(target: Path, project: Path, repeat: int = None, params: dict = None,
            seed: int = None, seed_scheme: str = None) -> tuple:
    target = Path(target)
    if not target.is_absolute():
        target = _resolve(target, project, Path.cwd())
    if not target.exists():
        raise Refused(f"{target}: no such file")
    if target.is_dir():
        files = projectmod._scenarios_in(target)
        if not files:
            raise Refused(f"{target}: no scenario in it")
        reps = repeat or 1
        scheme = _scheme(target, seed, seed_scheme)
        return [_seeded(RunSpec(f, combo, k), seed, scheme)
                for f in files for combo in grid(params) for k in range(reps)], None
    if not is_suite(target):
        # --param name=[a,b]: one more axis, as in a suite's grid
        scheme = _scheme(target, seed, seed_scheme)
        return [_seeded(RunSpec(target, combo, k), seed, scheme)
                for combo in grid(params) for k in range(repeat or 1)], None

    try:
        suite = config.read_yaml(target)
    except config.ConfigError as e:
        raise Refused(str(e)) from None
    bad = [k for k in suite if k not in projectmod.SUITE_KEYS]
    if bad:
        raise Refused(f"{target}: unknown key {bad[0]} (use only {', '.join(projectmod.SUITE_KEYS)})")
    base = target.parent
    items, bad = projectmod.suite_items(suite.get("scenarios") or [])
    if bad:
        raise Refused(f"{target}: {bad[0]}")
    probs = ssv2mod.problems(suite.get("ssv2"))
    if probs:
        raise Refused(f"{target}: {probs[0][0]}: {probs[0][1]}")
    listed = [path for path, _ in items]
    own_ssv2 = {}
    dists = suite.get("distribution") or []
    dists = [dists] if isinstance(dists, str) else list(dists)
    if not listed and not dists and not suite.get("sample"):
        raise Refused(f"{target}: no scenarios:, distribution: or sample:")
    files = []
    for item, own in items:
        p = _resolve(item, project, base)
        found = projectmod._scenarios_in(p) if p.is_dir() else [p] if p.is_file() else None
        if found is None:
            raise Refused(f"{target}: scenario {item}: no such file or directory")
        files += found
        for f in found:
            own_ssv2[str(f)] = ssv2mod.merge(suite.get("ssv2"), own)
    reps = repeat or suite.get("repetitions") or 1
    if not isinstance(reps, int) or reps < 1:
        raise Refused(f"{target}: repetitions must be a positive integer, not {reps!r}")
    own_seed = suite.get("seed")
    if own_seed is not None and (not isinstance(own_seed, int) or isinstance(own_seed, bool)):
        raise Refused(f"{target}: seed must be an integer, not {own_seed!r}")
    seed = own_seed if seed is None else seed
    scheme = _scheme(target, seed, seed_scheme or suite.get("seed_scheme"))
    parameters = suite.get("parameters") or {}
    if not isinstance(parameters, dict):
        raise Refused(f"{target}: parameters: a mapping name -> [values]")
    bad = projectmod.cases_problems(suite.get("cases"), parameters)
    if bad:
        raise Refused(f"{target}: {bad[0]}")
    # a case is one parameter set, run as it is; the grid (and --param) varies around it
    combos = [{**case, **g} for case in (suite.get("cases") or [{}])
              for g in grid({**parameters, **(params or {})})]
    expect = suite.get("expect") or {}
    for v in expect.values():
        if v not in results.VERDICTS:
            raise Refused(f"{target}: expect: {v!r} is not one of {', '.join(results.VERDICTS)}")
    pilot_args = suite.get("pilot_args") or {}
    logging = suite.get("logging") or {}
    reqs = suite.get("requirements") or []
    if not isinstance(reqs, list):
        raise Refused(f"{target}: requirements: a list of names or formulas")
    specs = []
    for f in files:
        for combo in combos:
            for k in range(reps):
                specs.append(_seeded(RunSpec(f, combo, k, None,
                                             _expect_for(expect, project, f), pilot_args,
                                             logging, ssv2=dict(own_ssv2.get(str(f), {}))),
                                     seed, scheme))
    for d in dists:
        p = _resolve(d, project, base)
        if not p.is_file():
            raise Refused(f"{target}: distribution {d}: no such file")
        for k in range(reps):
            specs.append(_seeded(RunSpec(p, {}, k, None, _expect_for(expect, project, p),
                                         pilot_args, logging, distribution=True,
                                         ssv2=ssv2mod.merge(suite.get("ssv2"))),
                                 seed, scheme))
    if suite.get("sample"):
        # roadmap 092 K3: one run per sample record, its values and seeds the record's
        try:
            drawn = sampledmod.draw(suite["sample"], lambda x: _resolve(x, project, base),
                                    str(target), anchors=lambda d: _anchors_for(project, d))
        except sampledmod.SampleRefused as e:
            raise Refused(str(e)) from None
        for record, scenario in drawn:
            specs.append(sample_spec(record, scenario, expect=_expect_for(expect, project,
                                                                         scenario),
                                     pilot_args=pilot_args, logging=logging,
                                     ssv2=ssv2mod.merge(suite.get("ssv2"))))
    checked = set()
    for s in specs:
        s.requirements = list(reqs)
        goal = reqmod.scenario_goal(s.scenario, s.parameters)   # the run's goal (#343)
        key = (s.scenario, None if goal is None else tuple(goal))
        if key in checked:
            continue
        checked.add(key)
        try:   # refused here, before any run: an entry that does not parse, a goal missing
            reqmod.resolve(reqmod.scenario_names(s.scenario), reqs, goal=goal)
        except reqmod.RequirementError as e:
            raise Refused(f"{target}: requirements ({s.scenario.name}): {e}") from None
    return specs, suite


def requirements_block(spec: RunSpec, run_dir: Path, map_dir=None):
    """result.json's `requirements` for a run (testing framework T2): the scenario's names with
    the suite's entries over them, evaluated on the run's truth trace; None when neither
    declares any. A requirement the trace cannot evaluate (no truth recorded) names why."""
    names = reqmod.scenario_names(spec.scenario)
    if not names and not spec.requirements:
        return None
    resolved = reqmod.resolve(names, spec.requirements,
                              goal=reqmod.scenario_goal(spec.scenario, spec.parameters))
    try:
        traces = truthmod.load(run_dir)
    except Exception as e:   # noqa: BLE001  (an unreadable trace is the block's to name)
        traces, why = [], f"truth unreadable: {e}"
    else:
        why = None
    block = reqmod.result_block(resolved, traces, map_dir=map_dir)
    if why:
        for it in block["items"].values():
            it.pop("robustness", None)
            it.pop("passed", None)
            it["error"] = why
    return block


def _world_anchors(project: Path):
    """The project's world anchors (testbench.yaml world.anchors; 093 gap 7), or None."""
    return anchorsmod.world_anchors(project)


def _anchors_for(project: Path, dist: Path):
    """A distribution's anchors (092 K9a): the project's `world.anchors` and its map's resolved
    file (`assets/maps/<map>/anchors.resolved.json`, refused when resolved on another map),
    merged by name; a resolved anchor's source names the lock's dataset and commit (K9d). A map
    that is not fetched is refused by name (issue 159): without it no resolved anchor exists,
    and a binding would fail on a missing function instead."""
    name = scenario_map(Path(dist))
    if name and not (Path(project) / "assets" / "maps" / name).is_dir():
        raise Refused(f"{Path(dist).name}: map {name} is not fetched (assets/maps/{name}), so "
                      f"the world's anchors are unknown: run `{projectmod.FETCH}` in the project")
    return anchorsmod.for_map(project, name)


def sample_spec(record, scenario: Path, replay_of=None, **kw) -> "RunSpec":
    """The run of one sample record: its values as SSv2's parameters, its seeds."""
    return RunSpec(scenario, sampledmod.parameters(record, scenario),
                   0, record["sampler"]["run_seed"],
                   sample=record, replay_of=replay_of, **kw)


def check_pre_roll_trace(settings: dict, mode: str):
    """``--pre-roll`` judges the replay by the ego's speed at the record's pose, from the run's
    gap trace: refused when the project turns the trace off."""
    if not (settings.get("logging") or {}).get("gap_trace", True):
        raise Refused(f"--pre-roll {mode} checks the ego's speed at the record's pose from the "
                      f"run's gap trace, which logging.gap_trace: false turns off")


def check_pre_roll(spec, project: Path, mode: str, lanes=None) -> dict:
    """``--replay --pre-roll``: check that scensim.preroll can write this replay's scenario
    (refused by name, before any stack starts) and keep the mode and the map's lanes on the
    spec for the run, which writes the copy into its run directory."""
    from scensim import preroll as prmod   # noqa: PLC0415
    import tempfile   # noqa: PLC0415
    path = Path(spec.scenario)
    if lanes is None:
        name = scenario_map(path)
        md = Path(project) / "assets" / "maps" / name if name else None
        if md is None or not md.is_dir():
            raise Refused(f"{path.name}: --pre-roll {mode}: its map {name or '(none)'} is not "
                          f"fetched, so its lanes are unknown")
        try:
            lanes = prmod.lanes_of_map(md)
        except Exception as e:   # noqa: BLE001 - the map's loader: refused, named
            raise Refused(f"{path.name}: --pre-roll {mode}: map {name} does not load: {e}") \
                from None
    with tempfile.TemporaryDirectory() as d:
        try:
            info = prmod.pre_roll(path, spec.parameters, lanes, Path(d) / "check.xosc",
                                  mode=mode)
        except prmod.PreRollRefused as e:
            raise Refused(f"{path.name}: --pre-roll {mode}: {e}") from None
    spec.pre_roll = {"mode": mode, "lanes": lanes}
    return info


def replay_specs(target: str, index, project: Path, pre_roll=None) -> list:
    """``--replay``: the one run of a record (a run directory's, or a record file's); with
    ``pre_roll`` (back or shift), its scenario checked for scensim.preroll."""
    try:
        record, of_run = sampledmod.load_record(target, index)
        if record.get("world") or record.get("car"):
            record = sampledmod.unbound(record)
        scenario = sampledmod.replay_scenario(record, project)
    except sampledmod.SampleRefused as e:
        raise Refused(str(e)) from None
    spec = sample_spec(record, scenario, replay_of=of_run or "")
    bind_anchors(spec, project)     # the record's bound values, checked against the world
    check_commands(spec, project)
    warn_lane_positions(spec, project)
    if pre_roll:
        check_pre_roll_trace(config.project_settings(project), pre_roll)
        check_pre_roll(spec, project, pre_roll)
    return [spec]


def _scheme(target, seed, scheme):
    """The seed scheme of a target's runs: the one given, else the default; refused when it is
    not one, or when seedseq-v1 is given a negative base seed (#48)."""
    if seed is None:
        return None
    scheme = scheme or seedschememod.DEFAULT
    if scheme not in seedschememod.SCHEMES:
        raise Refused(f"{target}: seed_scheme must be one of {', '.join(seedschememod.SCHEMES)}, "
                      f"not {scheme!r}")
    try:
        seedschememod.derive(seed, 1, scheme)
    except ValueError as e:
        raise Refused(f"{target}: {e}") from None
    return scheme


def _seeded(spec: "RunSpec", base, scheme) -> "RunSpec":
    """``spec`` with its repetition's seed from ``base`` under ``scheme`` (none without a base)."""
    spec.seed_base, spec.seed_scheme = base, (scheme if base is not None else None)
    spec.seed = seedschememod.derive(base, spec.repetition, scheme) if base is not None else None
    return spec


def reseed(specs, scheme: str) -> None:
    """Derive every derived seed among ``specs`` again under ``scheme`` (--resume, #48)."""
    for s in specs:
        if s.seed_base is not None:
            _seeded(s, s.seed_base, scheme)


def resume_scheme(suite_dir: Path):
    """The seed scheme the runs linked in ``suite_dir`` were seeded by: a result naming none is
    a plus-k run (before #48); None when no linked run has a seed. Refused when they mix."""
    found = set()
    for link in sorted(Path(suite_dir).iterdir()) if Path(suite_dir).is_dir() else []:
        if not link.is_symlink() or not (link / "result.json").is_file():
            continue
        r = runsmod.load(link) or {}
        sc = r.get("scenario") or {}
        if sc.get("seed") is None or r.get("sample"):   # a sample record's seed is its own
            continue
        found.add(sc.get("seed_scheme") or seedschememod.LEGACY)
    if len(found) > 1:
        raise Refused(f"{suite_dir} mixes seed schemes: {' and '.join(sorted(found))}; "
                      f"--resume would seed the rest by one of them: start a new suite "
                      f"directory, or move the runs of one scheme away")
    return found.pop() if found else None


def _resume_seeds(specs, suite_dir) -> None:
    """--resume: the runs still owed are seeded as the directory's were (#48)."""
    scheme = resume_scheme(suite_dir)
    if scheme is not None:
        reseed(specs, scheme)


def seeds(text: str) -> tuple:
    """``--seeds A-B`` (or one seed ``A``): ``(first seed, number of runs)``."""
    m = re.fullmatch(r"\s*(\d+)\s*(?:-\s*(\d+)\s*)?", text or "")
    if not m:
        raise Refused(f"--seeds {text!r}: give a range A-B (e.g. 100-149) or one seed")
    a = int(m.group(1))
    b = int(m.group(2)) if m.group(2) is not None else a
    if b < a:
        raise Refused(f"--seeds {text!r}: the range ends before it starts")
    return a, b - a + 1


def report_name(target: Path, suite, specs) -> str:
    """The name of the directory a run's report goes to under ``suites/``: a suite's stem;
    for a scenario or a directory run more than once (rollouts: --repeat, --seeds, --param
    lists), ``rollouts-<stem>``; None for one run."""
    if suite is not None:
        return _token(Path(target).stem)
    if len(specs) > 1:
        return "rollouts-" + _token(Path(target).stem)
    return None


def shard(specs: list, text: str) -> list:
    """``i/n`` (1-based): every n-th spec from the i-th."""
    m = re.fullmatch(r"\s*(\d+)\s*/\s*(\d+)\s*", text or "")
    if not m:
        raise Refused(f"--shard {text!r}: give i/n, e.g. 1/3")
    i, n = int(m.group(1)), int(m.group(2))
    if n < 1 or not 1 <= i <= n:
        raise Refused(f"--shard {text}: i must be 1-{n}")
    return specs[i - 1::n]


# --- the stack ------------------------------------------------------------------------------

def find_stack(project: Path, host: dict) -> dict:
    """This project's live, ready stack on this seat (its stack.json), or Refused naming why."""
    name = project.resolve().name
    root = stackmod.project_root(host["logs"], name)
    choice = host.get("seat")
    links = []
    if choice not in (None, "auto"):
        links = [stackmod.current_link(host["logs"], name, int(choice))]
    elif root.is_dir():
        links = sorted(root.glob("seat-*-current"))
    live, seen = [], []
    for link in links:
        f = link / stackmod.STACK_JSON
        if not f.is_file():
            continue
        try:
            rec = stackmod.read_json(f)
        except (OSError, ValueError):
            continue
        seen.append(rec)
        if stack_alive(rec):
            live.append(rec)
    if not live:
        where = f"seat {choice}" if choice not in (None, "auto") else "any seat"
        hint = ("start it: cd " + str(project) + " && play_launch launch scensim_launch scensim.launch.xml")
        hint += " (or give --start-stack)"
        if seen:
            r = seen[0]
            raise NoStack(f"the stack {r.get('stack_id')} on seat {r['seat']['seat']} is not "
                          f"running (state {r.get('state')}); {hint}")
        raise NoStack(f"no stack of project {name} on {where} ({root}); {hint}")
    if len(live) > 1:
        raise Refused("stacks of this project on seats "
                      + ", ".join(str(r["seat"]["seat"]) for r in live)
                      + ": give --seat <n> (or seat: in .scensim/local.yaml)")
    return live[0]


def stack_alive(rec: dict) -> bool:
    """The keeper that wrote ``rec`` still holds its seat."""
    from scensim import seat as seatmod
    if rec.get("state") == stackmod.STOPPED or not rec.get("pid"):
        return False
    h = seatmod.holder(rec["seat"]["seat"], rec.get("lock_dir"))
    return bool(h) and h.get("pid") == rec["pid"] and seatmod.pid_alive(rec["pid"])


def check_stack(rec: dict, project: Path, wait: float = 0.0, reread=None) -> dict:
    """Refused unless ``rec``'s fingerprint is the project's and it is (or within ``wait``
    seconds becomes) ready."""
    notes = []
    diff = stackmod.fingerprint_diff(rec.get("fingerprint") or {}, stackmod.fingerprint(project),
                                     notes)
    if diff:
        raise Refused(f"the stack {rec.get('stack_id')} was started from another project "
                      "state: " + "; ".join(diff) + " differ; restart the stack"
                      + "".join(f" ({n})" for n in notes))
    for n in notes:
        sys.stderr.write(f"warning  {n}\n")
    deadline = time.time() + wait
    while rec.get("state") != stackmod.READY:
        if rec.get("state") == stackmod.STOPPED and rec.get("error"):
            # the keeper gave up (issue 089: a pilot that ends before it is ready, every
            # time): said now, not at the deadline
            raise Refused(f"the stack {rec.get('stack_id')} stopped: {rec['error']}")
        if time.time() >= deadline:
            waiting = [p["entity"] for p in rec.get("pilots", [])
                       if p.get("lifetime", "stack") == "stack" and not p.get("ready_at")]
            raise Refused(f"the stack {rec.get('stack_id')} is not ready (state "
                          f"{rec.get('state')}" + (f"; waiting for {', '.join(waiting)}"
                                                   if waiting else "") + "); try --wait 600")
        time.sleep(1.0)
        rec = (reread or (lambda r: stackmod.read_json(
            Path(r["proc"]).parent / stackmod.STACK_JSON)))(rec)
    return rec


# --- a stack the runner starts (--start-stack, --stop-stack) --------------------------------

STACK_START_TIMEOUT = 1800.0   # a first Autoware start may build TensorRT engines for minutes
STACK_STOP_GRACE = 120.0       # SIGINT to the launch; the keeper stops pilots and CARLA first


@dataclass
class StartedStack:
    """A stack this runner started: its play_launch, in its own session."""
    proc: object
    argv: list
    log: Path
    seat: int
    record: dict = None   # its stack.json, once it is up

    def stop(self, grace=STACK_STOP_GRACE, out=None):
        """The keeper first (it stops the pilots and CARLA in order), then the launch's
        process group; a stop the keeper did not finish is said, and recorded as the stack's
        ``stack.stop_incomplete`` (roadmap 079, step 4)."""
        if self.record:
            stackmod.stop_keeper(self.record)
        stackmod.stop_processes([self.proc], grace)
        if self.record and self.record.get("proc"):
            stack_dir = Path(self.record["proc"]).parent
            if stackmod.stop_incomplete(stack_dir):
                stackmod.event(stack_dir, "stack.stop_incomplete")
                (out or sys.stderr).write(
                    f"warning: the stack {self.record.get('stack_id')} did not finish its "
                    f"stop (stack.stopping without stack.stop in {stack_dir}/events.jsonl): "
                    "its pilots and CARLA were ended by their backstops\n")


def stack_argv(project: Path, host: dict, seat: int, log_dir: Path, map_name=None) -> list:
    """The stack as the user starts it: play_launch of scensim.launch.xml for ``project``, on
    ``seat``, its web UI on the seat's port; its pilots on ``map_name`` when given."""
    from scensim import seat as seatmod
    s = seatmod.table(host, seatmod.seats_source(project))[seat]
    name = toolsmod.launcher(host.get("launcher"))[0]
    return launchermod.command(name, ["scensim_launch", "scensim.launch.xml"],
                               {"project": project, "seat": seat, "logs": host["logs"],
                                **({"map": map_name} if map_name else {})},
                               log_dir, web_port=s.web_port, diagnostics=True)


def stack_env(s, base=None, host=None) -> dict:
    """The stack's play_launch environment: this one, on the seat's scenario domain and the
    stack's DDS (roadmap 077, G28). Its nodes set the same, so play_launch's DDS check
    compares them with what they share rather than with the terminal's (often Autoware's
    profile, domain 0) and warns only where a node is meant to differ (the world server on
    the ego's domain)."""
    from scensim import seat as seatmod
    env = dict(os.environ if base is None else base)
    env.update(ROS_DOMAIN_ID=str(s.scenario_domain), RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
               CYCLONEDDS_URI=f"file://{seatmod.cyclone_profile(host)}")
    env.pop("ROS_LOCALHOST_ONLY", None)
    return env


def prepare_stack(project: Path, host: dict, plan=True):
    """``(seat, log_dir)`` for a stack of ``project`` about to start: a free seat whose ports
    are free, and a new ``<logs>/<project>/stack-launches/<time>/``; with ``plan``, the stack's
    own plan first, so a refusal is said plainly before anything starts (G68)."""
    from scensim import seat as seatmod
    try:
        s = seatmod.resolve(host, seatmod.seats_source(project),
                            usable=lambda x: not seatmod.busy_ports(x))
    except (config.ConfigError, seatmod.SeatTaken) as e:
        raise Refused(f"no seat for a stack: {e}") from None
    if seatmod.holder(s.index, s.lock_dir) is not None:
        raise Refused(f"seat {s.index} is taken: "
                      f"{seatmod.describe_holder(seatmod.holder(s.index, s.lock_dir))}")
    busy = seatmod.busy_ports(s)
    if busy:
        raise Refused(seatmod.describe_busy(s, busy))
    root = stackmod.project_root(host["logs"], project.resolve().name) / "stack-launches"
    log_dir, n = root / stackmod.now_id(), 1
    while True:
        try:
            log_dir.mkdir(parents=True)
            break
        except FileExistsError:
            n += 1
            log_dir = root / f"{stackmod.now_id()}-{n}"
    if plan:
        # The stack's own plan, here first (roadmap 077, G68): a refusal from inside the launch
        # reaches the terminal wrapped in play_launch's parser error (and a `--parser python`
        # hint); planned here, it is said plainly and the run exits 3 before anything starts.
        try:
            stackmod.plan(project_arg=str(project), seat_arg=str(s.index), logs=host["logs"])
        except stackmod.StackRefused as e:
            raise Refused(f"the stack is refused: {e}") from None
    return s, log_dir


def stack_name(project: Path) -> str:
    """The name a stack goes by in messages: its testbench's (a work directory's name is it)."""
    return Path(project).resolve().name


def stack_target(project: Path) -> str:
    """What ``scensim stack`` takes for ``project``: an installed testbench's name, else its
    directory."""
    return Path(project).name if testbenches.is_work_dir(project) else str(project)


def _simulator(project: Path):
    try:
        sim = config.project_settings(project).get("simulator")
    except config.ConfigError:
        return None
    return {"carla": "CARLA", "isaac": "Isaac Sim"}.get(sim, sim)


def start_stack(project: Path, host: dict, command=None, out=None, map_name=None) -> StartedStack:
    """Start the project's stack (``command(project, host, seat, log_dir) -> argv``, default
    ``stack_argv``, its pilots on ``map_name`` when given: the first run's map, which an Isaac
    world cannot change once loaded) in its own session, its console in
    ``<logs>/<project>/stack-launches/``."""
    s, log_dir = prepare_stack(project, host, plan=command is None)
    argv = (command(project, host, s.index, log_dir) if command is not None
            else stack_argv(project, host, s.index, log_dir, map_name=map_name))
    try:
        proc = stackmod.start_process(argv, stack_env(s, host=host), log_dir / "console.log",
                                      cwd=str(project))
    except OSError as e:
        raise StackFailed(f"the stack did not start ({argv[0]}): {e}") from None
    (out or sys.stdout).write(f"stack    {stack_name(project)} on seat {s.index}: starting "
                              f"(pid {proc.pid}, console {log_dir / 'console.log'})\n")
    try:
        sim = config.project_settings(project).get("simulator")
    except config.ConfigError:
        sim = None
    ws = stackmod.workspace_root()
    try:
        trt = toolsmod.tensorrt_note(project, config.project_settings(project), host)
        engines = toolsmod.engine_note(config.project_settings(project), host)
    except config.ConfigError:
        trt = engines = ""
    try:
        aw_notes = projectmod.autoware_side_notes(config.project_settings(project))
    except config.ConfigError:
        aw_notes = []
    for note in (toolsmod.gpu_note(s.gpu, sim, toolsmod.gpu_state(s.gpu)),
                 toolsmod.drift_note(toolsmod.submodule_drift(ws)) if ws else "", trt,
                 engines, *aw_notes):
        if note:
            (out or sys.stdout).write(f"warning  {note}\n")
    (out or sys.stdout).flush()
    return StartedStack(proc=proc, argv=argv, log=log_dir / "console.log", seat=s.index)


def _tail(path: Path, n=15) -> str:
    try:
        return "\n".join(Path(path).read_text(errors="replace").splitlines()[-n:])
    except OSError:
        return ""


def _left_not_ready(rec) -> str:
    """The first pilot the keeper has left not ready, with why; "" when none (#84). A pilot
    whose start did not load a composable is restarted LOAD_RESTARTS times; after the last,
    the keeper keeps it as it is and records what is missing, and no wait will change that."""
    for p in (rec or {}).get("pilots") or []:
        if p.get("missing") and int(p.get("load_restarts") or 0) >= stackmod.LOAD_RESTARTS:
            return (f"pilot {p['entity']} left not ready after {stackmod.LOAD_RESTARTS} "
                    f"restarts: its launch did not load {p['missing']}")
    return ""


def wait_started(started: StartedStack, project: Path, host: dict, timeout: float) -> dict:
    """The started stack's stack.json once it is ready; StackFailed (or Refused, when the
    launch refused the stack) when it ends first or ``timeout`` passes."""
    h = dict(host, seat=started.seat)
    deadline = time.time() + timeout
    next_loop = 0.0
    while True:
        code = started.proc.poll()
        if code is not None:
            tail = _tail(started.log)
            msg = (f"the stack ended ({code}) before it was ready; {started.log}:\n{tail}")
            raise (Refused if "is refused (3)" in tail else StackFailed)(msg)
        try:
            rec = find_stack(project, h)
        except NoStack:
            rec = None
        if rec is not None and rec.get("state") == stackmod.READY:
            return rec
        left = _left_not_ready(rec)
        if left:
            raise StackFailed(f"{left}; {started.log}")
        if time.time() >= next_loop:
            # a required node respawned without end is no slow start (077 G77): the stack's
            # own launch (its nested sides) and, once it has a record, each side's nodes
            proc = Path(rec["proc"]) if rec and rec.get("proc") else None
            # a node that ends at all before the stack is ready ends the start (issue 052),
            # and one that keeps asking to be restarted does too, at its LIMIT
            loop = crashloop.ended(proc, launch_dir=Path(started.log).parent) or \
                crashloop.looping(proc, launch_dir=Path(started.log).parent)
            if loop:
                raise StackFailed(f"the stack's start is ended: {loop}; {started.log}")
            next_loop = time.time() + 2.0
        if time.time() >= deadline:
            state = rec.get("state") if rec else "no stack.json yet"
            raise StackFailed(f"the stack was not ready within {timeout:.0f} s ({state}); "
                              f"{started.log}")
        time.sleep(0.2)


# --- one run --------------------------------------------------------------------------------

def runs_dir(project: Path, host: dict) -> Path:
    """``<logs>/<project>/runs``, with ``<project>/runs`` linked to it when it can be."""
    d = stackmod.project_root(host["logs"], project.resolve().name) / "runs"
    d.mkdir(parents=True, exist_ok=True)
    link = project / "runs"
    try:
        if not link.exists() and not link.is_symlink():
            os.symlink(d, link)
    except OSError:
        pass
    return d


def new_run_dir(root: Path, key: str) -> Path:
    base = f"{stackmod.now_id()}_{key}"
    d = root / base
    n = 1
    while True:
        try:
            d.mkdir(parents=True)
            return d
        except FileExistsError:
            n += 1
            d = root / f"{base}-{n}"


def scenario_argv(rec: dict, spec: RunSpec, run_dir: Path, scenario: Path) -> list:
    """SSv2 as a nested play_launch of scenario.launch.xml, for this run."""
    args = {"scenario": str(scenario), "port": str(rec["ports"]["ssv2"]),
            "output_directory": str(run_dir / "logs" / "ssv2")}
    # the run settings (scensim.ssv2: testbench.yaml's, the suite's, the item's, the call's)
    args.update(ssv2mod.launch_args(spec.ssv2 or {}))
    args["global_timeout"] = str(int(spec.timeout or DEFAULT_TIMEOUT))
    ego = next((p for p in rec.get("pilots", []) if p["entity"] == "ego"), None)
    # SSv2 reads <vehicle_model>_description's vehicle_info and simulator_model files (and
    # would launch Autoware with it, which it does not here): an own car without Autoware
    # packages (roadmap 077, G5) keeps SSv2's default; its body, catalog entry and physics
    # are the bridge's and the world server's
    if ego and ego.get("vehicle") and (ego["vehicle"] not in (rec.get("vehicles") or {})
                                       or projectmod._package_installed(
                                           f"{ego['vehicle']}_description")):
        args["vehicle_model"] = ego["vehicle"]
    if spec.parameters and not spec.distribution:
        args["override_parameters"] = json.dumps({k: str(v) for k, v in spec.parameters.items()})
    return launchermod.command(launchermod.of(rec), ["scensim_launch", "scenario.launch.xml"],
                               {k: str(v) for k, v in args.items()},
                               run_dir / "logs" / "scenario")


def pilot_argv(rec: dict, p: dict, entry: dict, log_dir: Path) -> list:
    """A ``lifetime: run`` pilot as a nested play_launch of its kind's launch (as the keeper
    starts a stack pilot: scensim.stack.pilot_argv)."""
    return stackmod.pilot_argv(rec, p, entry, log_dir)


def _start(argv, env, log: Path, cwd=None):
    return stackmod.start_process(argv, env, log, cwd=cwd)


def _stop(proc, grace=stackmod.STOP_GRACE):
    stackmod.stop_processes([proc], grace)


def host_sample() -> dict:
    out = {"t_wall": time.time()}
    try:
        out["load"] = list(os.getloadavg())
    except OSError:
        pass
    try:
        du = shutil.disk_usage("/")
        out["disk_free_gb"] = round(du.free / 1e9, 1)
    except OSError:
        pass
    return out


@dataclass
class Context:
    project: Path
    host: dict
    stack: dict
    runs_root: Path
    workspace: Path = None
    ready_timeout: float = READY_TIMEOUT
    scenario_command: object = None   # callable(rec, spec, run_dir, scenario) -> argv (tests)
    pilot_command: object = None      # callable(rec, pilot, entry, log_dir) -> argv (tests)
    out: object = None
    started: StartedStack = None      # the stack this runner started (--start-stack)
    turn: object = None               # the stack's run lock while this process runs (take_turn)
    lost_probe: object = None         # callable(rec, entities) -> {entity: why} (tests; G32)
    end_episodes: object = None       # callable(rec, entities, verdict, reason, run_id) (tests; G57)
    apply_knobs: object = None        # callable(rec, spec, psettings) -> (knobs, why) (tests; D7)
    weather_after_run: object = None  # callable(rec, knobs) -> (knobs, why) (tests; issue 161)
    pilots_broken: str = None         # the pilots did not come back after a crash (079 step 5)
    testbench: dict = None            # {name, workspace}: the testbench run (081 step 3)


def scenario_map(path: Path, sc=None):
    """The project map a scenario names (a distribution: its ScenarioFile's), or None."""
    try:
        sc = sc or projectmod.read_scenario(path)
        if sc.distribution_of is not None:
            if "$(" in sc.distribution_of:
                return None
            target = Path(sc.distribution_of)
            if not target.is_absolute():
                target = Path(path).parent / target
            sc = projectmod.read_scenario(target)
    except (ValueError, OSError):
        return None
    return stackmod.map_of(sc)


def order_by_map(specs: list, current=None) -> list:
    """The specs grouped by map: the stack's current map first, then the maps in order of
    first appearance; stable within a map (and specs with no map keep their group's place)."""
    cache, groups = {}, {}
    for s in specs:
        key = str(s.scenario)
        if key not in cache:
            cache[key] = scenario_map(s.scenario)
        groups.setdefault(cache[key], []).append(s)
    order = list(groups)
    if current is not None and current in groups:
        order.remove(current)
        order.insert(0, current)
    return [s for m in order for s in groups[m]]


def ensure_map(ctx: Context, name: str, timeout: float = SWITCH_TIMEOUT, restart=False,
               pilot_map: str = None):
    """The stack's pilots on map ``name`` (``pilot_map``: on that variant of it, roadmap 092 K9
    CS3): nothing when they are; else the keeper is asked to move them and the answer waited
    for. Refused when the stack cannot serve the map; an infrastructure message (str) when the
    switch failed; None when done. ``ctx.stack`` becomes the stack.json after the switch."""
    rec = ctx.stack
    pilot = pilot_map or name
    if rec.get("map") == name and stackmod.pilot_map_of(rec) == pilot and not restart:
        return None
    problem = (stackmod.switch_problem(rec, name, pilot) if pilot != name
               else stackmod.switch_problem(rec, name))
    if problem:
        raise Refused(problem)
    stack_dir = Path(rec["proc"]).parent
    out = ctx.out or sys.stdout
    t0 = time.time()
    rid = stackmod.request_switch(stack_dir, name, restart=restart, pilot_map=pilot)
    while True:
        try:
            cur = stackmod.read_json(stack_dir / stackmod.STACK_JSON)
        except (OSError, ValueError):
            cur = {}
        sw = cur.get("switch") or {}
        if sw.get("id") == rid and sw.get("state") in (stackmod.DONE, stackmod.FAILED):
            break
        if cur and not stack_alive(cur):
            return f"the stack {rec.get('stack_id')} stopped while switching to map {name}"
        if time.time() - t0 >= timeout:
            return (f"the stack {rec.get('stack_id')} did not move its pilots to map {name} "
                    f"within {timeout:.0f} s")
        time.sleep(0.1)
    if sw["state"] == stackmod.FAILED:
        return f"the stack could not switch to map {name}: {sw.get('error')}"
    ctx.stack = cur
    out.write(f"map      {name}" + (f", pilots on {pilot}" if pilot != name else "")
              + f"  (pilots restarted from {stackmod.pilot_map_of(rec) or 'none'} in "
              f"{time.time() - t0:.1f} s)\n")
    out.flush()
    return None


CRASH_LIMIT = 5   # a node's crashes, while its pilot is not ready, before the run gives up
_CRASH = re.compile(r"\[node:(\S+)\] Exited .*\(crash (\d+) since last healthy run\)")
# a pilot's launch that cannot start at all (either launcher): it ends at once and the keeper
# respawns it without end, so the run says so at the first one, not at the readiness timeout
_NO_PACKAGE = re.compile(r"[Pp]ackage '([^']+)' not found")
_LAUNCH_FAILED = re.compile(r"Caught exception in launch[^:]*:\s*(.*)")


def containers_provenance(pilots) -> dict:
    """{entity: {container_mode, play_launch_config}} of each pilot with containers, as
    stack.json records them (roadmap 096 B); carla_basic and a pre-096 record are left out."""
    return {p["entity"]: {"container_mode": p["container_mode"],
                          "play_launch_config": p.get("play_launch_config")}
            for p in pilots if p.get("container_mode")}


DESCRIBE_TIMEOUT = 30.0   # s: an outside part's describe: command (roadmap 096 C)


def external_provenance(pilots, timeout=DESCRIBE_TIMEOUT) -> dict:
    """``{entity: {parts, described, describe | why}}`` for each pilot with ``external:`` parts
    (roadmap 096 C): its ``describe:`` command's JSON, run now; without one, or when it fails or
    prints no JSON object, ``described: false`` and why (a claim refuses such a run)."""
    out = {}
    for p in pilots:
        spec = p.get("spec") or {}
        parts = spec.get("external")
        if not parts:
            continue
        e = {"parts": list(parts)}
        cmd = spec.get("describe")
        if not cmd:
            out[p["entity"]] = dict(e, described=False, why="no describe: command")
            continue
        try:
            r = subprocess.run([str(x) for x in cmd], capture_output=True, text=True,
                               timeout=timeout)
        except (OSError, subprocess.SubprocessError) as err:
            out[p["entity"]] = dict(e, described=False, why=f"describe: did not run: {err}")
            continue
        if r.returncode != 0:
            tail = (r.stderr or r.stdout).strip().splitlines()[-1:] or [""]
            out[p["entity"]] = dict(e, described=False,
                                    why=f"describe: exited {r.returncode} {tail[0]}".strip())
            continue
        try:
            got = json.loads(r.stdout)
        except ValueError:
            got = None
        if not isinstance(got, dict):
            out[p["entity"]] = dict(e, described=False,
                                    why="describe: printed no JSON object")
            continue
        out[p["entity"]] = dict(e, described=True, describe=got)
    return out


def autoware_overlays(rec: dict, pilots, logs: Path) -> dict:
    """``{entity: {state, detail}}``: which Autoware each autoware pilot ran, the fix overlay
    or stock packages (issue 236), from its console; pilots whose console has no such line
    are left out."""
    from scensim import autoware as awmod   # noqa: PLC0415
    out = {}
    for p in pilots:
        if p.get("kind") != "autoware":
            continue
        got = awmod.overlay_state(pilot_console(rec, p, logs))
        if got is not None:
            out[p["entity"]] = got
    return out


def pilot_console(rec: dict, p: dict, logs: Path) -> Path:
    """Where a pilot's launch writes its screen: the run's logs for a per-run pilot, else the
    stack's proc/."""
    if p.get("lifetime") == "run":
        return logs / f"pilot-{p['entity']}" / "console.log"
    return Path(rec["proc"]) / f"pilot-{p['entity']}" / "console.log"


class CrashWatch:
    """Counts the crashes a pilot's console notes after the watch starts (crashes before
    this run do not count), from either launcher (roadmap 079: a verdict must not differ by
    launcher): play_launch's "crash N since last healthy run" lines, and ros2 launch's
    "process has died" lines, counted per process (a respawned one keeps its ``<name>-<n>``)
    and named without the ``-<n>``. Deaths after ros2 launch's own shutdown began do not
    count: Humble's rviz2 and Autoware's containers die of the stop's SIGINT."""

    def __init__(self, path: Path, limit=CRASH_LIMIT):
        self.path, self.limit = Path(path), limit
        try:
            self.offset = self.path.stat().st_size
        except OSError:
            self.offset = 0

    def crashing(self):
        """``(node, crashes)`` once a node reached the limit, else None."""
        try:
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                text = f.read().decode("utf-8", "replace")
        except OSError:
            return None
        worst = None
        for m in _CRASH.finditer(text):
            n = int(m.group(2))
            if n >= self.limit and (worst is None or n > worst[1]):
                worst = (m.group(1), n)
        died, stopping = {}, False
        for line in text.splitlines():
            if timeline.LAUNCH_START.match(line):
                # the launch again (a pilot respawned within the run, appending to the
                # same console): its own instance, counted afresh
                died, stopping = {}, False
                continue
            if timeline.SHUTDOWN.match(line):
                stopping = True  # the stop's deaths, not crashes (timeline.SHUTDOWN says why)
                continue
            m = None if stopping else timeline.DIED.match(line)
            if m:
                died[m.group(1)] = n = died.get(m.group(1), 0) + 1
                if n >= self.limit and (worst is None or n > worst[1]):
                    worst = (timeline.process_name(m.group(1)), n)
        return worst

    def launch_failed(self):
        """Why the pilot's launch itself failed (a package not found, an exception in the
        launch description) after the watch started, with the fix; else None."""
        try:
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                text = timeline._ANSI.sub("", f.read().decode("utf-8", "replace"))
        except OSError:
            return None
        m = _NO_PACKAGE.search(text)
        if m:
            return (f"its launch fails at once: package {m.group(1)} not found (fix: source "
                    f"the install that provides {m.group(1)} -- for an Autoware pilot, "
                    "scensim's vehicle side for your Autoware -- in the terminal that starts "
                    "the stack, then start the stack again)")
        m = _LAUNCH_FAILED.search(text)
        if m:
            return f"its launch fails at once: {m.group(1).strip()}"
        return None


# A pilot's process crashing while the scenario runs (roadmap 079, step 5): the run did not
# test the autopilot as configured, so it ends `error`, naming the crash, under either
# launcher. play_launch restarts an isolated component (or a respawning node) and the
# stack is healthy for the next run; under ros2 launch a component's crash ends its
# container, and the keeper's respawn brings the pilot back for the next run. In passing
# runs no pilot process dies before shutdown (nine pilot consoles, both launchers, 2026-11-16).
_PL_COMPONENT = re.compile(r"Composable node '(?:composable:)?/?([^']+)' crashed: (.+?)\s*$")
_PL_NODE = re.compile(r"\[node:/?([^\]]+)\] (Exited with code -?\d+|Exited without code)")
_ROS2_NODE_NAME = re.compile(r"__node:=(\S+?)['\s]")


# Processes that only display (RViz and the marker publishers it shows): their crash says
# nothing about the autopilot under test, and rviz2 is the stack's most crash-prone process
# (no DISPLAY, a GPU reset). Their death during a run is a warning in the run's output and
# its timeline, never `error` (079 step 5).
DISPLAY_ONLY = ("rviz2", "goal_pose_visualizer", "traffic_light_map_visualizer_node")


def _display_only(name: str) -> bool:
    base = timeline.process_name(name.rstrip("/").rsplit("/", 1)[-1])
    return base in DISPLAY_ONLY


class RunCrashWatch:
    """The first crash of a pilot's process its console notes after the watch starts (the
    run's start), before a shutdown of its launch; None while there is none. A display-only
    process's crash is not one: it goes to ``warnings``."""

    def __init__(self, path: Path):
        self.path = Path(path)
        try:
            self.offset = self.path.stat().st_size
        except OSError:
            self.offset = 0

    def _scan(self):
        """``(crashes, display-only crashes)``, each a list of reasons, in order."""
        try:
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                text = f.read().decode("utf-8", "replace")
        except OSError:
            return [], []
        crashes, display = [], []
        for line in timeline._ANSI.sub("", text).splitlines():
            if timeline.SHUTDOWN.match(line) or "Shutting down gracefully" in line:
                break  # the stack's stop, not a crash
            m = _PL_COMPONENT.search(line)
            if m:
                name, why = m.group(1), f"component {m.group(1)} crashed ({m.group(2)})"
            else:
                m = _PL_NODE.search(line)
                if m:
                    name, why = m.group(1), f"node {m.group(1)}: {m.group(2).lower()}"
                else:
                    m = timeline.DIED.match(line)
                    if not m:
                        continue
                    name = timeline.process_name(m.group(1))
                    node = _ROS2_NODE_NAME.search(line)
                    what = f"{name} ({node.group(1)})" if node else name
                    why = f"{what} died (exit code {m.group(2)})"
            (display if _display_only(name) else crashes).append(f"{why} during the run")
        return crashes, display

    def crashed(self):
        crashes, _ = self._scan()
        return crashes[0] if crashes else None

    def warnings(self):
        """The display-only processes' crashes, once each."""
        return list(dict.fromkeys(self._scan()[1]))


def crash_probe(watches, base):
    """``base``'s lost goals, and each pilot whose process crashed (``watches``: entity ->
    RunCrashWatch): the probe wait_ssv2 polls, so a crash ends SSv2 rather than letting the
    run go on without part of its autopilot."""
    def probe(rec, entities, since):
        lost = dict(base(rec, entities, since) or {})
        for entity, w in watches.items():
            why = w.crashed()
            if why and entity not in lost:
                lost[entity] = why
        return lost
    return probe


def logging_for(*layers) -> dict:
    """The defaults, then each layer (the project's, the suite's or the call's); a layer's
    ``keep`` replaces the one before it whole (``keep: {}`` keeps everything)."""
    lg = config.merge(DEFAULT_LOGGING, {})
    for layer in layers:
        if not layer:
            continue
        lg = config.merge(lg, {k: v for k, v in layer.items() if k != "keep"})
        if "keep" in layer:
            lg["keep"] = dict(layer["keep"] or {})
    return lg


RUN_LOCK = "run.lock"


def take_turn(ctx: Context):
    """One runner at a time on a stack: two SSv2s in one ROS domain drive each other's nodes
    (their names are the same), so a second run is refused, naming the one running. Held
    from a command's first run until the command ends (a suite keeps its turn)."""
    if getattr(ctx, "turn", None) is not None:
        return
    stack_dir = Path(ctx.stack["proc"]).parent
    path = stack_dir / RUN_LOCK
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        try:
            holder = json.loads(os.pread(fd, 4096, 0).decode() or "{}")
        except (OSError, ValueError):
            holder = {}
        os.close(fd)
        raise Refused(f"another run is going on stack {ctx.stack.get('stack_id')} (pid "
                      f"{holder.get('pid', '?')}, {holder.get('target', '?')}, since "
                      f"{holder.get('since', '?')}); one run at a time per stack: wait for it,"
                      " or start a stack of your own on another seat") from None
    info = {"pid": os.getpid(), "target": " ".join(sys.argv[1:])[:200],
            "since": time.strftime("%Y-%m-%dT%H:%M:%S")}
    os.ftruncate(fd, 0)
    os.pwrite(fd, json.dumps(info).encode(), 0)
    os.set_inheritable(fd, False)
    ctx.turn = fd


def release_turn(ctx: Context):
    """Give the stack's run lock back (the command or run_one ends)."""
    fd = getattr(ctx, "turn", None) if ctx is not None else None
    if fd is not None:
        ctx.turn = None
        try:
            os.close(fd)
        except OSError:
            pass


LOST_POLL = 2.0   # s between the runner's questions to the relay while SSv2 runs (G32)


def lost_goals(rec: dict, entities, since: float = 0.0) -> dict:
    """``{entity: why}`` for the entities whose goal the relay says went for good at or after
    ``since`` (wall time; their agent registered again and could not be handed it back;
    roadmap 077, G32). An earlier loss is another run's: a pilot the stack restarted between
    runs (a map switch) registers again before this run's episode begins.

    Also a reset of this run that failed (issue 197): the relay may have answered the
    concealer OK ("in progress") before the agent's reset failed, and SSv2 then waits out its
    scenario's limit with an ego that was never placed. The relay's reset record says so; a
    record without its time (an older relay) is not read."""
    if not entities:
        return {}
    try:
        from scensim_agent.commander import Commander, CommanderError
    except ImportError:
        return {}
    out = {}
    try:
        with Commander(f"tcp://localhost:{rec['ports']['relay']}", "scensim-run", timeout=3.0) as c:
            for e in entities:
                reply = c.query(e)
                if not isinstance(reply, dict):
                    continue
                reset = reply.get("reset") or {}
                if reply.get("lost") and float(reply.get("lost_at") or 0.0) >= since:
                    out[e] = reply["lost"]
                elif reset.get("status") == "FAILED" and reset.get("at") is not None and \
                        float(reset["at"]) >= since:
                    out[e] = f"its reset failed: {reset.get('message') or 'no message'}"
    except (CommanderError, OSError):
        return {}
    return out


def end_episodes(rec: dict, entities, verdict: str, reason: str = "", episode: str = ""):
    """Tell the relay each pilot's episode ended, with the run's verdict, as run_suite did:
    an agent still up hears it, and the relay drops the entity's standing goal and speed
    limit either way, so the next run's agent is not handed this run's goal (roadmap 077,
    G57; a `lifetime: run` pilot is stopped before this, and nothing else told the relay)."""
    if not entities:
        return
    try:
        from scensim_agent.commander import Commander, CommanderError
    except ImportError:
        return
    try:
        with Commander(f"tcp://localhost:{rec['ports']['relay']}", "scensim-run", timeout=3.0) as c:
            for e in entities:
                try:
                    c.episode_end(e, passed=verdict == results.PASSED,
                                  failures=[reason] if reason else [], episode=episode)
                except CommanderError:
                    pass
    except (CommanderError, OSError, KeyError):
        return


def wait_ssv2(proc, limit: float, rec: dict, entities, probe=lost_goals) -> tuple:
    """``(exit code or None, lost)``: SSv2 waited for up to ``limit`` s, the relay asked every
    LOST_POLL s whether a pilot's goal is gone; SSv2 is stopped at the limit or when one is,
    rather than left to wait for its own timeout."""
    start = time.time()
    end = start + limit
    while True:
        try:
            return proc.wait(timeout=max(0.0, min(LOST_POLL, end - time.time()))), {}
        except subprocess.TimeoutExpired:
            pass
        lost = probe(rec, entities, start)
        if lost or time.time() >= end:
            _stop(proc)
            return None, lost


# scensim #392: every bridge service call that failed or timed out, with what the CLI printed;
# the run flow turns them into `ros_call.failed` timeline events (ros_call_events)
ros_call_failures = []
ROS_CALL_KEEP = 4000   # characters of each stream kept, the tail


def _text(b):
    if b is None:
        return ""
    return b.decode("utf-8", "replace") if isinstance(b, bytes) else b


def _stage(stdout):
    """How far `ros2 service call` got, from what it printed."""
    if "requester: making request" in stdout:
        return "the request was sent and not answered"
    if "waiting for service to become available" in stdout:
        return "the service never became available"
    return "the CLI printed nothing (its start-up or discovery)"


def _ros_call(rec, argv, timeout=20.0):
    """``(stdout, "")``, or ``(stdout, why)`` when the call failed: its exit, or a timeout with
    how far it got. A failure is also kept, with both streams, in ``ros_call_failures``."""
    domain = rec["domains"]["scenario"]
    t0 = time.monotonic()
    try:
        # unbuffered: the CLI prints its progress without a flush, which a timeout would lose
        p = subprocess.run(argv, env={**stackmod.ros_env(rec, domain), "PYTHONUNBUFFERED": "1"},
                           capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired as e:
        out, errs = _text(e.stdout), _text(e.stderr)
        stage = _stage(out)
        _keep_failure(argv, domain, timeout, t0, True, None, out, errs, stage)
        return "", f"timed out after {timeout:g} s: {stage}"
    except OSError as e:
        _keep_failure(argv, domain, timeout, t0, False, None, "", str(e), "did not start")
        return "", str(e) or "no answer"
    if p.returncode != 0:
        tail = (p.stderr or "").strip().splitlines()[-3:]
        _keep_failure(argv, domain, timeout, t0, False, p.returncode, p.stdout, p.stderr,
                      _stage(p.stdout))
        return p.stdout, f"exit {p.returncode}" + (f": {' / '.join(tail)}" if tail else "")
    return p.stdout, ""


def _keep_failure(argv, domain, timeout, t0, timed_out, code, out, errs, stage):
    ros_call_failures.append({
        "argv": list(argv), "domain": domain, "timeout_s": timeout,
        "elapsed_s": round(time.monotonic() - t0, 3), "timed_out": timed_out, "exit": code,
        "stdout": (out or "")[-ROS_CALL_KEEP:], "stderr": (errs or "")[-ROS_CALL_KEEP:],
        "stage": stage, "t_wall": time.time()})


def ros_call_events(failures, t_wall=None):
    """The run's timeline events for its failed bridge service calls (scensim #392)."""
    return [{**f, "t_wall": t_wall if t_wall is not None else f.get("t_wall", time.time()),
             "event": "ros_call.failed",
             "service": f["argv"][3] if len(f["argv"]) > 3 else ""} for f in failures]


def _profiles_argv(profiles: list) -> list:
    return ["ros2", "service", "call", knobsmod.SET_KNOB_PROFILES,
            "scensim_interfaces/srv/SetKnobProfiles",
            yaml.safe_dump({"profiles": json.dumps({"profiles": profiles})},
                           default_flow_style=True, width=10 ** 9).strip()]


SET_RUN_SEED = "/scenario_world_bridge/set_run_seed"
# how the run flow reaches the bridge's run-seed services (tests swap in a fake bridge)
_seed_call = _ros_call
GET_RUN_SEED = "/scenario_world_bridge/get_run_seed"
# how the run flow reaches a stack pilot's acb_bridge for its GNSS seed (scensim #148; tests
# swap in a fake)
_gnss_call = gnssmod._ros_call


def send_run_seed(rec, spec, call=_ros_call):
    """`(the seed sent or None, why the run cannot go on or "")` (scensim #29): every run sends
    the bridge its sample record's world seed before SSv2 starts, or none for a run without a
    record, so no run inherits another's. The bridge puts it in the run's LoadWorld, where it
    wins over the world server's own config."""
    seed = ((getattr(spec, "sample", None) or {}).get("seeds") or {}).get("world")
    seed = None if seed is None else int(seed)
    req = f"{{has_seed: {'true' if seed is not None else 'false'}, seed: {seed or 0}}}"
    out, err = call(rec, ["ros2", "service", "call", SET_RUN_SEED,
                          "scensim_interfaces/srv/SetRunSeed", req])
    if "success=True" not in out:
        m = re.search(r"message='([^']*)'", out)
        return seed, ("run seed: the bridge's set_run_seed refused or did not answer: "
                      f"{(m.group(1) if m else '') or err or 'no answer'}")
    return seed, ""


def read_run_seed(rec, call=_ros_call) -> dict:
    """result.json's `world_seed` (scensim #29): what the run's Initialize sent and its world
    applied, {sent, applied, source}, read from the bridge's get_run_seed, which changes
    nothing; source "unknown: ..." when it did not answer."""
    out, err = call(rec, ["ros2", "service", "call", GET_RUN_SEED,
                          "scensim_interfaces/srv/GetRunSeed"])
    f = dict(re.findall(r"(has_sent|sent_seed|applied_seed|applied_source)=('[^']*'|\w+)", out))
    if "applied_source" not in f:
        return {"sent": None, "applied": None, "source": f"unknown: {err or 'no answer'}"}
    return {"sent": int(f["sent_seed"]) if f.get("has_sent") == "True" else None,
            "applied": int(f["applied_seed"]), "source": f["applied_source"].strip("'")}


def apply_profiles(rec, spec, psettings, project=None, call=_ros_call):
    """`(plan, why the run cannot go on or "")` for a run's knob profiles (092 K9): every run of
    a testbench that declares a profile knob sends its profiles to the bridge, an empty list
    when it binds none, so no run inherits another's; nothing for a testbench without any."""
    world = psettings.get("world") or {}
    wknobs = world.get("knobs") or {}
    declared = [k for k, d in wknobs.items() if knobsmod.is_profile_knob(d)
                or any(isinstance(m, dict) and m.get("environment")
                       for m in ((d or {}).get("values") or {}).values())]
    try:
        bound = knobsmod.bound_profiles(spec.scenario, spec.parameters)
        # 092 K9e: a static value's environment: goes as a profile held constant
        fixed = {k: v for k, v in knobsmod.bound(spec.scenario, spec.parameters).items()
                 if not knobsmod.is_profile_knob(wknobs.get(k) or {})}
        env = (knobsmod.plan(wknobs, fixed, rec.get("simulator") or "")["environment"]
               if fixed else {})
    except (knobsmod.KnobError, ValueError) as e:
        return None, f"knobs: {e}"
    if not declared and not bound and not env:
        return None, ""
    if bound and getattr(spec, "distribution", False):
        return None, ("knobs: the scenario binds a knob profile, which SSv2's own distribution "
                      "cannot set per run: draw it with a suite's sample: instead")
    if bound and not (psettings.get("logging") or {}).get("gap_trace", True):
        return None, ("knobs: a knob profile's applied values are read from the gap trace, "
                      "which logging.gap_trace: false turns off")
    if env and not (psettings.get("logging") or {}).get("gap_trace", True):
        return None, ("knobs: a knob's environment: values are read back from the gap trace, "
                      "which logging.gap_trace: false turns off")
    try:
        anchors = (anchorsmod.for_map(project, scenario_map(Path(spec.scenario)))
                   if project is not None and any(c != "time" for c, _l, _p in bound.values())
                   else {})
        elements = knobsmod.environment_weather(spec.scenario)
        plan = knobsmod.profile_plan(world.get("knobs"), bound, rec.get("simulator") or "",
                                     anchors, elements)
        plan += knobsmod.static_profiles(env, elements, plan)
    except (knobsmod.KnobError, ValueError) as e:
        return None, f"knobs: {e}"
    out, err = call(rec, _profiles_argv(plan))
    ok = "success=True" in out
    if not ok:
        m = re.search(r"message='([^']*)'", out)
        return None, ("knobs: the bridge's set_knob_profiles refused or did not answer: "
                      f"{(m.group(1) if m else '') or err or 'no answer'}")
    return plan, ""


def judge_zones(zone_runs, run_dir, knob_block, run_events) -> str:
    """Each zone the run's knobs set (092 K9f-a), judged from the truth's first road_condition
    record read back after a step, into result.json's `knobs.<knob>.zones`; the knob, and the
    block, not ok when a zone is off or unread. Returns why the run is a knob_mismatch, or ""."""
    from scensim import zones as zonesmod   # noqa: PLC0415
    try:
        rcs = [r for t in truthmod.load(run_dir) for r in t.road_conditions]
    except Exception as e:  # noqa: BLE001 -- an unreadable trace: no record, said
        rcs = []
        run_events.append({"t_wall": time.time(), "event": "knobs.zones_unread", "why": str(e)})
    zblocks, why = zonesmod.judge(zone_runs, rcs)
    for knob, zb in zblocks.items():
        entry = knob_block.setdefault("knobs", {}).setdefault(knob, {})
        entry["zones"] = zb
        if any(not z["ok"] for z in zb.values()):
            entry["ok"] = False
    run_events.append({"t_wall": time.time(), "event": "knobs.zones", "ok": not why})
    if why:
        knob_block["ok"] = False
    return why


def judge_surface_maps(run_dir, knob_block, run_events) -> str:
    """Each knob whose surface map is `unverified` (sent before frame 0, with no read of it then),
    judged from the world's read-back (scensim #30): the first road_condition record read back
    after a step whose `applied` names a surface map, which a world with SURFACE_MAP_APPLIED
    writes. Another map than the one sent: the knob, and the block, not ok. A trace that names
    no map (CARLA, a world from before) leaves the knob unverified. Returns the mismatch, or ""."""
    pending = {k: e for k, e in (knob_block.get("knobs") or {}).items()
               if (e.get("surface_map") or {}).get("read") == "unverified"}
    if not pending:
        return ""
    try:
        rcs = [r for t in truthmod.load(run_dir) for r in t.road_conditions]
    except Exception as e:  # noqa: BLE001 -- an unreadable trace: unverified, said
        run_events.append({"t_wall": time.time(), "event": "knobs.surface_map_unread",
                           "why": str(e)})
        return ""
    rc = next((r for r in rcs if r.after_step and "surface_map" in (r.applied or {})), None)
    if rc is None:
        return ""
    read, why = rc.applied["surface_map"], ""
    for knob, entry in pending.items():
        sent = entry["surface_map"]["sent"]
        entry["surface_map"] = {"sent": sent, "read": read, "frame": rc.frame}
        if read != sent:
            entry["ok"] = False
            knob_block["ok"] = False
            why = why or (f"knobs: knob {knob} sent surface map {sent!r}, the world read back "
                          f"{read!r}")
    run_events.append({"t_wall": time.time(), "event": "knobs.surface_map", "ok": not why})
    return why


AFTER_RUN = "after the run"
AFTER_RUN_LABEL = ("read with get_weather after the run ended, the stack still up (issue 161): "
                   "not the weather applied before frame 0")


def weather_after_run(rec, block, call=_ros_call):
    """`(block, why)`: a `weather:` knob whose read-back right after the send was recorded, not
    judged (CARLA: `knobs.WEATHER_UNVERIFIED`, issue 171), judged from a `get_weather` at the
    run's end, while the world server is still up, hundreds of ticks after the send (issue 161;
    the world server keeps the weather, and a scenario EnvironmentAction that sets weather
    beside a weather knob is refused). The read is labelled as taken after the run. One that
    fails leaves the knob unverified, never an error. `why` is the mismatch, or ""."""
    if not block or block.get("weather_read") != knobsmod.WEATHER_UNVERIFIED:
        return block, ""
    sent = block.get("sent") or {}
    try:
        out, err = call(rec, knobsmod.get_weather_argv())
    except Exception as e:  # noqa: BLE001 -- the stack gone: unverified, said
        out, err = "", str(e)
    read = knobsmod.weather_read(out)
    if read is None:
        block["weather_after_run"] = {"read": "unverified",
                                      "why": err or "get_weather did not answer"}
        return block, ""

    def off_of(params):
        return sorted(p for p in params if read.get(p) is None
                      or abs(float(read[p]) - float(sent[p])) > knobsmod.TOLERANCE)

    off = off_of(sent)
    block["weather_after_run"] = {"read": {p: read.get(p) for p in sent}, "off": off,
                                  "label": AFTER_RUN_LABEL}
    block["weather_read"] = AFTER_RUN
    for entry in (block.get("knobs") or {}).values():
        if entry.get("weather_read") != "unverified":
            continue
        params = [p for p in entry.get("applied") or {} if p in sent]
        entry["applied_after_run"] = {p: read.get(p) for p in params}
        entry["weather_read"] = AFTER_RUN
        if off_of(params):
            entry["ok"] = False
    if not off:
        return block, ""
    block["ok"] = False
    block["weather_off_after_run"] = off
    return block, (f"knobs: the weather read after the run differs from what was sent: "
                   f"{', '.join(f'{p} {read.get(p)} (sent {sent[p]})' for p in off)}")


def apply_knobs(rec, spec, psettings, call=_ros_call, project=None):
    """`(result.json knobs or None, why the run cannot go on or "")` for a run's bound knobs:
    the testbench's weather baseline merged with the knobs' parameters, sent absolutely through
    the bridge's set_weather, then read back with get_weather and compared."""
    try:
        bound = knobsmod.bound(spec.scenario, spec.parameters)
    except ValueError as e:
        return None, f"knobs: {e}"
    world = (psettings.get("world") or {})
    # with knobs declared, every run sends the baseline, bound knobs or not: the world server
    # keeps its weather across runs and world loads, so a run without knobs would otherwise run
    # in the last knobbed run's (243)
    if not bound and not world.get("knobs"):
        return None, ""
    # 092 K9: the run's knob profiles first, so a refusal stops it before any weather is sent
    plan_p, why = apply_profiles(rec, spec, psettings, project, call)
    if why:
        return {"ok": False, "knobs": {}, "refused": why[len("knobs: "):]}, why
    baseline = ((rec.get("weather") or {}).get("parameters")
                or (world.get("weather") or {}).get("parameters") or {})
    try:
        plan = knobsmod.plan(world.get("knobs"), bound, rec.get("simulator") or "", baseline)
        # a weather knob and an EnvironmentAction that sets weather in the same scenario: the
        # action would override the knob during the run, after its read-back (243)
        env = knobsmod.environment_weather(spec.scenario) if plan["weather"] and bound else []
        knobbed = [k for k in bound if ((world.get("knobs") or {}).get(k) or {}).get(
            "values", {}).get(bound[k], {}) and (world["knobs"][k]["values"][bound[k]] or {}).get(
            "weather")]
        if bound and knobsmod.has_road_condition(spec.scenario):
            for k, v in bound.items():
                vals = ((world.get("knobs") or {}).get(k) or {}).get("values") or {}
                why = knobsmod.wet_look_problem(k, {v: {str(a): b for a, b in vals.items()}.get(v)})
                if why:
                    raise knobsmod.KnobError(why)
        if env and knobbed:
            raise knobsmod.KnobError(
                f"knob {', '.join(knobbed)} sets weather, and the scenario's EnvironmentAction "
                f"sets {', '.join(env)} during the run, which would override it after its "
                "read-back: drop one of the two")
    except knobsmod.KnobError as e:
        return {"ok": False, "knobs": {k: {"value": v, "ok": False} for k, v in bound.items()},
                "refused": str(e)}, f"knobs: {e}"
    read = {}
    if plan["weather"]:
        out, err = call(rec, worldmod.weather_argv(plan["weather"]))
        ok, msg = worldmod.weather_answer(out)
        if not ok:
            why = msg or err or "no answer"
            return ({"ok": False, "knobs": {k: {"value": v, "ok": False} for k, v in bound.items()},
                     "sent": plan["weather"], "error": why},
                    f"knobs: the bridge's set_weather refused or did not answer: {why}")
        out, err = call(rec, knobsmod.get_weather_argv())
        read = knobsmod.weather_read(out)
        if read is None:
            return ({"ok": False, "knobs": {k: {"value": v, "ok": False} for k, v in bound.items()},
                     "sent": plan["weather"], "error": err or "get_weather did not answer"},
                    "knobs: the world's weather could not be read back (get_weather)")
    # issue 171: on CARLA the read-back may predate the world's next tick, so it is recorded and
    # not judged (knobs.WEATHER_UNVERIFIED); a refusal or no answer above still ends the run
    judge = rec.get("simulator") != "carla"
    block = knobsmod.compare(bound, world.get("knobs"), plan["weather"], read,
                             judge_weather=judge)
    block["sent"] = plan["weather"]
    # the baseline too: a run with no bound knob still runs in the weather it sent
    off = sorted(p for p, v in plan["weather"].items()
                 if read.get(p) is None or abs(float(read[p]) - float(v)) > knobsmod.TOLERANCE)
    if plan["weather"] and not judge:
        block["weather_read"] = knobsmod.WEATHER_UNVERIFIED
        if off:
            block["weather_read_off"] = off     # recorded: possibly the weather before the send
    elif off:
        block["ok"] = False
        block["baseline_not_applied"] = off
    if plan["notes"]:
        block["notes"] = plan["notes"]
    if plan_p:
        block["_profile_plan"] = plan_p     # summarised from the gap trace after the run
    if not block["ok"]:
        bad = [k for k, e in block["knobs"].items() if not e["ok"]] + off
        return block, (f"knobs: the world did not apply {', '.join(bad)} as the run asked "
                       f"(sent {plan['weather']}, read back {read})")
    return block, ""


def run_spec(ctx: Context, spec: RunSpec, attempt: int = 0) -> results.RunResult:
    """One run, end to end, into its own run directory."""
    take_turn(ctx)
    rec, project = ctx.stack, ctx.project
    psettings = config.project_settings(project)
    lg = logging_for(psettings.get("logging"), spec.logging)
    # SSv2's run settings: testbench.yaml's ssv2:, then the spec's (suite, item, call), then
    # --timeout / overrides["timeout"]
    settings = ssv2mod.merge(psettings.get("ssv2"), spec.ssv2)
    called = spec.timeout   # the call's --timeout: the last word, never raised
    if spec.timeout:
        settings["global_timeout"] = spec.timeout
    sc_rel = _rel(project, spec.scenario)
    infra, events, run_events = [], [], []
    ros_call_failures.clear()   # scensim #392: this run's failed bridge calls only
    run_begin = time.time()   # a core written from here on is the run's (scensim.cores)
    clock_cfg = truthmod.settings(psettings, settings)
    if clock_cfg["mode"] == "paced" and clock_cfg["rtf"] != 1.0:
        # a suite, item or call that sets another factor under a paced clock: testbench check
        # sees only the testbench's, so the run is refused here, before anything starts
        infra.append(results.Infra(
            "scenario", f"the clock is paced, which holds simulated time to wall time, but this "
            f"run's ssv2.global_real_time_factor is {settings['global_real_time_factor']} "
            f"(from its suite, item or call): it must be 1"))

    # the scenario's entities against the stack's pilots (refused before any run directory)
    try:
        sc = projectmod.read_scenario(spec.scenario)
    except (ValueError, OSError) as e:
        sc = None
        infra.append(results.Infra("scenario", f"the scenario cannot be read: {e}"))
    variants = sc.variants if sc is not None else 1
    # G53: a scenario that ends itself later than the timeout SSv2 would get gets its own
    # limit plus a margin (haruna_down: 600 s against the default 400 s)
    raised = None
    need = ssv2mod.timeout_for_limit(sc.time_limit if sc is not None else None, settings)
    have = settings.get("global_timeout") or DEFAULT_TIMEOUT
    if need and not called and need > have:
        raised = {"scenario_limit_s": sc.time_limit, "configured_s": have, "given_s": need}
        settings["global_timeout"] = need
    spec = dataclasses.replace(spec, ssv2=settings,
                               timeout=settings.get("global_timeout") or spec.timeout)
    managed = ssv2mod.managed(settings)
    pilots = []
    if sc is not None and sc.distribution_of is None:
        by_entity = {p["entity"]: p for p in rec.get("pilots", [])}
        for ent in sc.entities:
            if not ent.external or (ent.ego and not managed):
                continue   # managed_ego: false: SSv2 hands its ego to no pilot
            p = by_entity.get(ent.name)
            if p is None:
                raise Refused(f"entity {ent.name} of {sc_rel} has no pilot in the stack "
                              f"{rec.get('stack_id')} (its pilots: {', '.join(by_entity) or 'none'})")
            pilots.append(p)
    else:
        pilots = list(rec.get("pilots", []))
        if not managed:
            pilots = [p for p in pilots if p["entity"] != "ego"]

    # the stack's pilots on the scenario's map (a switch when they are on another), or on the
    # variant of it the scenario binds (092 K9 CS3: scensim.pilot_map)
    m = scenario_map(spec.scenario, sc) if sc is not None else None
    maps_block = None
    if m and sc is not None and sc.distribution_of is None:
        try:
            maps_block = pilotmapsmod.resolve(
                (psettings.get("world") or {}).get(pilotmapsmod.KEY), m, spec.scenario,
                spec.parameters)
        except pilotmapsmod.PilotMapError as e:
            raise Refused(str(e)) from None
        if maps_block:   # issue 129: the provenance says which files the maps were
            maps_block["lanelet2_sha256"] = {
                k: pilotmapsmod.lanelet2_digest(project, maps_block[k]) for k in ("world", "pilot")}
    if m:
        msg = ensure_map(ctx, m, pilot_map=(maps_block or {}).get("pilot"))
        if msg:
            infra.append(msg)
        rec = ctx.stack
        by_entity = {p["entity"]: p for p in rec.get("pilots", [])}
        pilots = [by_entity.get(p["entity"], p) for p in pilots]
    elif sc is not None and not rec.get("map") and pilots:
        raise Refused(f"{sc_rel} names no project map ($(env SCENSIM_MAPS)/<map>) and the stack's "
                      "pilots are on none yet: start the stack with map:=")

    run_dir = new_run_dir(ctx.runs_root, spec.key)
    run_id = run_dir.name
    logs = run_dir / "logs"
    logs.mkdir()
    t0 = time.time()
    external = external_provenance(pilots)   # roadmap 096 C: before the run, what ran outside
    run_events.append({"t_wall": t0, "event": "run.start", "run_id": run_id})
    if raised:   # recorded, not printed: a suite's output stays one line per run
        run_events.append({"t_wall": t0, "event": "ssv2.timeout_raised", **raised})
    sub = {"run_dir": str(run_dir), "seed": spec.seed if spec.seed is not None else 0,
           "run_id": run_id, "params": pilot_params(sc, spec.parameters), "map_path": rec.get("map_path") or "",
           "workspaces": rec.get("workspaces") or {},
           "scenario_domain": (rec.get("domains") or {}).get("scenario"),
           "tick_gate": rec.get("tick_gate")}   # a pilot in lockstep follows it (#201)
    run_pilots = []
    for p in pilots:
        if p.get("lifetime") != "run":
            continue
        # a sample record's pilot seed for this entity (roadmap 092 K3), else the run's
        p_sub = dict(sub, seed=sampledmod.pilot_seed(spec.sample, p["entity"], sub["seed"]))
        b = stackmod.Bound(p["entity"], p.get("key") or p["entity"], dict(p.get("spec") or {}),
                           p["domain"])
        extra = (spec.pilot_args or {}).get(p["entity"]) or {}
        if extra:
            b.spec["args"] = {**(b.spec.get("args") or {}), **extra}
        try:
            entry = stackmod.pilot_entry(b, project, p_sub)
        except stackmod.StackRefused as e:
            shutil.rmtree(run_dir, ignore_errors=True)
            raise Refused(str(e)) from None
        # scensim #148: its GNSS receiver's seed, the pilot's (acb's default is a fresh one)
        gnss_arg = gnssmod.launch_args(rec, b, p_sub["seed"])
        if gnss_arg:
            entry.setdefault("args", {}).update(gnss_arg)
        run_pilots.append((p, entry))

    scenario_file = spec.scenario
    # 092 K9f-b: a knob naming a prop layout runs the run's own copy, saved beside the record;
    # K9f-a: so does one setting zones, in the same copy
    lays = run_layouts(spec, project)
    try:
        zone_runs = run_zones(spec, project)
        road_runs = run_roads(spec, project)   # scensim #53: a road knob's Init RoadCondition
    except ValueError as e:   # zones.ZoneError, roads.RoadError; expand refused it already
        shutil.rmtree(run_dir, ignore_errors=True)
        raise Refused(f"{Path(spec.scenario).name}: {e}") from None
    from scensim import layouts as layoutsmod   # noqa: PLC0415
    if spec.pre_roll and (lays or zone_runs or road_runs):
        shutil.rmtree(run_dir, ignore_errors=True)
        raise Refused(f"{Path(spec.scenario).name}: --pre-roll with a prop layout, zones or a "
                      f"road knob is not supported: both write the run's copy")
    if spec.pre_roll:
        # 092 E1b row 2: the replay's scenario with the ego's start (back) or the scene (shift)
        # moved for the pre-roll, its SimulationTimes shifted; the record is unchanged
        from scensim import preroll as prmod   # noqa: PLC0415
        out_copy = Path(run_dir) / layoutsmod.COPY
        try:
            spec.pre_roll["info"] = prmod.pre_roll(Path(spec.scenario), spec.parameters,
                                                   spec.pre_roll["lanes"], out_copy,
                                                   mode=spec.pre_roll["mode"])
        except prmod.PreRollRefused as e:
            shutil.rmtree(run_dir, ignore_errors=True)
            raise Refused(f"{Path(spec.scenario).name}: --pre-roll: {e}") from None
        copy = {"path": str(out_copy), "sha256": results.file_sha256(out_copy), "layouts": [],
                "pre_roll": spec.pre_roll["info"]}
        scenario_file = out_copy
    elif lays or zone_runs or road_runs:
        copy = layoutsmod.write_copy(Path(spec.scenario), lays, run_dir, zone_runs, road_runs)
        scenario_file = Path(copy["path"])
    else:
        # issue 189: every run keeps its scenario beside contacts/, for the contact judge and
        # whoever judges the run again; SSv2 still runs the source (its relative paths)
        copy = layoutsmod.keep_source(Path(spec.scenario), run_dir)
    # 092 K8 gap 3: an optional entity absent in this run (scensim.present): its Init Privates
    # dropped from the run's copy, which SSv2 then runs
    from scensim import present as presentmod   # noqa: PLC0415
    try:
        copy, scenario_file = presentmod.for_run(copy, spec.parameters, scenario_file)
    except presentmod.PresentError as e:
        shutil.rmtree(run_dir, ignore_errors=True)
        raise Refused(f"{Path(spec.scenario).name}: {e}") from None
    ssv2_argv = (ctx.scenario_command or scenario_argv)(rec, spec, run_dir, scenario_file)
    resolved = {
        "run_id": run_id,
        "attempt": attempt,
        "project": str(project),
        "scenario": {"file": sc_rel, "path": str(spec.scenario),
                     "sha256": results.file_sha256(spec.scenario),
                     "parameters": spec.parameters, "repetition": spec.repetition,
                     "seed": spec.seed, "distribution": spec.distribution,
                     "expect": spec.expect,
                     **({"sample": spec.sample["id"]} if spec.sample else {}),
                     **({"replay_of": spec.replay_of} if spec.replay_of is not None else {}),
                     **({"copy": copy} if copy else {})},
        "stack": {k: rec.get(k) for k in ("stack_id", "simulator", "map", "seat", "domains",
                                           "ports", "fingerprint", "gnss_yaw_source")},
        "pilots": {p["entity"]: {"kind": p["kind"], "lifetime": p.get("lifetime", "stack"),
                                 **stackmod.pilot_middleware(p)} for p in pilots},
        "run_pilots": {p["entity"]: e for p, e in run_pilots},
        "logging": lg,
        "ssv2": {"argv": ssv2_argv, "variants": variants, "settings": settings,
                 "timeout_s": (spec.timeout or DEFAULT_TIMEOUT) * variants + END_MARGIN,
                 **({"timeout_raised": raised} if raised else {})},
        "env": {**(rec.get("env") or {}), "ROS_DOMAIN_ID": str(rec["domains"]["scenario"])},
    }
    (run_dir / "resolved.yaml").write_text(yaml.safe_dump(resolved, sort_keys=False))

    capture = lg.get("capture") or "standard"
    if capture in ("full", "debug"):
        samples = [host_sample()]

    knob_block = None
    world_seed_block, seed_sent = None, False   # scensim #29
    gnss_sent, gnss_since, gnss_block = {}, None, None   # scensim #148
    procs, recorders = [], []
    attached = []   # the run's attachments (scensim.attachments)
    # an earlier run's attachments still alive on this seat (#177), killed before this run
    # starts anything; [] when the seat is clean, None off a seat (not checked)
    ledger, leftovers = None, None
    seat_no = (rec.get("seat") or {}).get("seat") if isinstance(rec.get("seat"), dict) else None
    if seat_no is not None:
        ledger = attachmentsmod.ledger_path(
            rec.get("lock_dir") or config.host_settings()["seat_locks"], seat_no)
        leftovers = attachmentsmod.reap(ledger)
        for x in leftovers:
            run_events.append({"event": "attachment.leftover_killed", **x})
            (ctx.out or sys.stdout).write(
                f"warning  killed a leftover attachment {x['attachment']} (pgid {x['pgid']}, "
                f"SIG{x['signal']}) of {x['run_dir']}\n")
    run_procs = {}   # entity -> its launch process, for a run's own pilots
    ssv2 = None
    crashed = []   # pilots whose process crashed during the run
    load_start = load_end = None
    try:
        for p, entry in (run_pilots if not infra else []):
            log_dir = logs / f"pilot-{p['entity']}"
            argv = (ctx.pilot_command or pilot_argv)(rec, p, entry, log_dir)
            if argv:
                procs.append(_start(argv, stackmod.ros_env(rec, p["domain"], p),
                                    log_dir / "console.log", cwd=str(project)))
                run_procs[p["entity"]] = procs[-1]
                run_events.append({"t_wall": time.time(), "event": "pilot.start",
                                   "entity": p["entity"]})
        # every pilot ready (none waited for when the stack already failed the run); a pilot
        # whose node keeps crashing fails the run now, not at the readiness timeout
        deadline = time.time() + ctx.ready_timeout
        if ctx.pilots_broken and not infra:
            infra.append(ctx.pilots_broken)  # said once by restart_pilots; no second wait
        waiting = list(pilots) if not infra else []
        watches = {p["entity"]: CrashWatch(pilot_console(rec, p, logs)) for p in waiting}
        why = {p["entity"]: [] for p in waiting}
        started = {e["entity"]: e["t_wall"] for e in run_events if e["event"] == "pilot.start"}
        loading = {}    # entity: what its launch still has to load (issue 065)
        while waiting:
            for p in list(waiting):
                # a composable that did not load is not ready, whatever its topics say
                # (issue 064), and it will not load by waiting
                missing = timeline.missing_composables(watches[p["entity"]].path)
                if missing:
                    waiting.remove(p)
                    infra.append(f"pilot {p['entity']} is not ready: its launch did not load "
                                 f"{missing} (see {watches[p['entity']].path})")
                    continue
                # a load that will never be answered (issue 088): launch_ros waits for it for
                # ever; nothing restarts a run's pilot, so the run fails now, naming the container
                # (a stack's pilot is the keeper's: it restarts it)
                stalled = (timeline.stalled_loads(watches[p["entity"]].path,
                                                  since=started.get(p["entity"]))
                           if p.get("lifetime") == "run" and p["entity"] in started else "")
                if stalled:
                    waiting.remove(p)
                    infra.append(f"pilot {p['entity']} is not coming up: its launch is stuck loading "
                                 f"composables into {stalled} (see {watches[p['entity']].path})")
                    continue
                # its launch has exited (issue 089: acb_bridge's required exit on a CARLA
                # version mismatch ended the launch, and the run waited out the ready timeout)
                code = run_procs[p["entity"]].poll() if p["entity"] in run_procs else None
                if code is not None:
                    waiting.remove(p)
                    infra.append(f"pilot {p['entity']} is not coming up: "
                                 f"{stackmod.exited_why(watches[p['entity']].path, code)}")
                    continue
                # still constructing a composable (a TensorRT build): not ready, whatever its
                # topics say, or the run is judged against a half-loaded Autoware (issue 065)
                pending = timeline.composables_pending(
                    watches[p["entity"]].path, launch=p.get("kind") in timeline.LAUNCH_KINDS)
                if pending:
                    loading[p["entity"]] = pending
                    continue
                loading.pop(p["entity"], None)
                if stackmod.check_ready(p.get("ready"), stackmod.ros_env(rec, p["domain"], p),
                                        why=why[p["entity"]]):
                    waiting.remove(p)
                    run_events.append({"t_wall": time.time(), "event": "pilot.ready",
                                       "entity": p["entity"]})
                    continue
                failed = watches[p["entity"]].launch_failed()
                if failed:
                    waiting.remove(p)
                    infra.append(f"pilot {p['entity']} is not coming up: {failed} (see "
                                 f"{watches[p['entity']].path})")
                    continue
                crashing = watches[p["entity"]].crashing()
                if crashing:
                    node, n = crashing
                    waiting.remove(p)
                    infra.append(f"pilot {p['entity']} is not coming up: its node {node} crashed"
                                 f" {n} times (see {watches[p['entity']].path.parent})")
            if waiting and time.time() >= deadline:
                for p in waiting:
                    last = why[p["entity"]]
                    if p["entity"] in loading:
                        infra.append(f"pilot {p['entity']} is not ready: its launch is still "
                                     f"loading composables ({ctx.ready_timeout:.0f} s): "
                                     f"{loading[p['entity']]} (see {watches[p['entity']].path})")
                        continue
                    infra.append(f"pilot {p['entity']} never became ready "
                                 f"({ctx.ready_timeout:.0f} s)"
                                 + (f": {last[0]}" if last else ""))
                break
            if waiting:
                time.sleep(2.0)

        proc_dir = Path(rec["proc"])
        mark0 = slices.LogMark.take(proc_dir)
        episodes = episodesmod.Mark.take(rec.get("episodes") or {})
        t_start = time.time()
        load_start = results.host_load()   # issue 046: every run records its host's load
        # the scenario's bound knobs, applied to the world before it starts and read back
        # (093 D7 gap 1): a knob the world cannot honour, or a read-back that differs from
        # the run's value, makes it an error run
        if not infra and sc is not None:
            knob_block, why_not = ((ctx.apply_knobs or apply_knobs)(rec, spec, psettings)
                                   if ctx.apply_knobs else
                                   apply_knobs(rec, spec, psettings, project=project))
            for lay in lays if knob_block is not None else []:   # 092 K9f-b
                entry = (knob_block.get("knobs") or {}).get(lay["knob"])
                if entry is not None:
                    entry["layout"] = {"name": lay["layout"], "file_sha256": lay["sha256"],
                                       "props": lay["props"]}
            if knob_block is not None:
                run_events.append({"t_wall": time.time(), "event": "knobs.applied",
                                   "ok": knob_block["ok"]})
            if why_not:
                kind = ("knob_refused" if knob_block is None or knob_block.get("refused")
                        or knob_block.get("error") else "knob_mismatch")
                infra.append(results.Infra(kind, why_not))
        # the run's world seed (scensim #29): every run's, none for a run without a record, so
        # none is inherited; the bridge sends it in the run's LoadWorld
        if not infra and sc is not None:
            sent, why_seed = send_run_seed(rec, spec, call=_seed_call)
            seed_sent = not why_seed
            run_events.append({"t_wall": time.time(), "event": "run_seed.sent", "seed": sent,
                               "ok": seed_sent})
            if why_seed:
                infra.append(results.Infra("stack", why_seed))
        # scensim #148: each CARLA stack pilot's GNSS seed for this run, on its acb_bridge,
        # or the Isaac ego's, on the world server's ego node, before the ego spawns; the
        # receiver's own log says which it took (read back below)
        if not infra and sc is not None:
            gnss_since = time.time()
            stack_seeds = gnssmod.wanted(rec, spec, pilots)
            if stack_seeds:
                gnss_sent, why_gnss = gnssmod.send(rec, stack_seeds, pilots, call=_gnss_call)
                run_events.append({"t_wall": time.time(), "event": "gnss_seed.sent",
                                   "seeds": gnss_sent, "ok": not why_gnss})
                if why_gnss:
                    infra.append(results.Infra("stack", why_gnss))
                    gnss_sent = {}
        if not infra:
            wants = judgesmod.needed(config.project_settings(project).get("judges"))
            # issue 326: an unmanaged ego's stack pilot is none of the run's, but its vehicle
            # side may publish the car's sensors: recorded as any pilot's
            egos = {e.name for e in sc.entities if e.ego} if sc is not None else {"ego"}
            recorded = pilots if managed else [
                *(p for p in rec.get("pilots", []) if p["entity"] in egos), *pilots]
            for name, domain, rargv in recordmod.plan(run_dir, capture, recorded,
                                                      rec["domains"]["scenario"],
                                                      lg.get("topics"),
                                                      context="context" in wants):
                try:
                    recorders.append(_start(rargv, stackmod.ros_env(rec, domain),
                                            logs / "record" / f"{name}.log", cwd=str(run_dir)))
                    run_events.append({"t_wall": time.time(), "event": "record.start",
                                       "name": name, "domain": domain})
                except OSError as e:
                    run_events.append({"t_wall": time.time(), "event": "record.error",
                                       "name": name, "message": str(e)})
            env = stackmod.ros_env(rec, rec["domains"]["scenario"])
            # the run's attachments (roadmap 092 K4): before SSv2, so they see its first frame
            for a in (config.project_settings(project).get("attachments") or []):
                r = attachmentsmod.start(
                    a, attachmentsmod.env_for(
                        a, env, run_dir, spec.seed,
                        attachmentsmod.roles(sc.entities if sc is not None else [], pilots),
                        rec.get("tick_gate"), scenario=scenario_file,
                        parameters=spec.parameters, sample=spec.sample,
                        map_dir=(stackmod.map_dir(project, rec["map"]) if rec.get("map")
                                 else None)),
                    run_dir, project, ledger=ledger)
                attached.append(r)
                run_events.append({"t_wall": time.time(), "event": "attachment.start",
                                   "name": r.name, **({"error": r.error} if r.error else {})})
            # from before SSv2 starts: a crash as the scenario begins is the run's too
            crashes = {p["entity"]: RunCrashWatch(pilot_console(rec, p, logs)) for p in pilots}
            try:
                # scensim.fault, which a CustomCommandAction runs, reaches the relay (#198)
                from scensim import fault as faultmod   # noqa: PLC0415
                fparams = faultmod.run_parameters(spec.scenario, spec.parameters,
                                                 distribution=bool(spec.distribution))
                ssv2 = _start(ssv2_argv, {**env, **faultmod.ssv2_env(rec, run_id, run_dir,
                                                                     params=fparams)},
                              logs / "scenario" / "console.log", cwd=str(project))
            except OSError as e:
                ssv2 = None
                infra.append(results.Infra("ssv2", f"SSv2 did not start: {e}"))
            if ssv2 is not None:
                # SSv2's global_timeout is per variant; a distribution runs them all in one go
                limit = (spec.timeout or DEFAULT_TIMEOUT) * variants + END_MARGIN
                code, lost = wait_ssv2(ssv2, limit, rec, [p["entity"] for p in pilots],
                                       crash_probe(crashes, ctx.lost_probe or lost_goals))
                if not lost:  # a crash in SSv2's last poll interval
                    lost = {e: w.crashed() for e, w in crashes.items() if w.crashed()}
                crashed = [e for e, w in crashes.items() if w.crashed()]
                for e, w in crashes.items():
                    for why in w.warnings():
                        (ctx.out or sys.stdout).write(f"warning  pilot {e}: {why} (display "
                                                      "only; the run stands)\n")
                        run_events.append({"t_wall": time.time(), "event": "pilot.warning",
                                           "entity": e, "message": why})
                if lost:
                    infra += [f"pilot {e}: {why}" for e, why in lost.items()]
                elif code is None:
                    infra.append(results.Infra("ssv2", f"SSv2 did not end within {limit:.0f} s; "
                                               "stopped"))
                run_events.append({"t_wall": time.time(), "event": "ssv2.exit", "code": code})
        t_end = time.time()
        load_end = results.host_load()
        mark1 = slices.LogMark.take(proc_dir)
    finally:
        # SSv2 first: interrupted, it would go on talking to the stack's bridge and join the
        # next run's scenario as a second client. Then the recorders, on SIGINT, so each bag
        # is closed before its topics go away
        if ssv2 is not None and ssv2.poll() is None:
            _stop(ssv2)
        # the attachments after SSv2 (they read the stream to its end), before the recorders
        for r in attached:
            attachmentsmod.stop(r, ledger=ledger)
            run_events.append({"t_wall": time.time(), "event": "attachment.stop",
                               "name": r.name, "exit": r.code, "ended_early": r.early})
        stackmod.stop_processes(recorders)
        for proc in procs:
            _stop(proc)

    if capture != "result":
        slices.cut(mark0, mark1, logs)
    # the bridge's gap traces and contact reports of this run, into its directory
    if ssv2 is not None:
        for kind, moved in episodesmod.collect(episodes, run_dir).items():
            run_events.append({"t_wall": time.time(), "event": f"{kind}.collected",
                               "files": [m.name for m in moved]})
    frame_metrics = framesmod.from_marks(mark0, mark1)
    # issue 381: the cores of processes that crashed during the run, and their ROS logs, capped
    found_cores = coresmod.collect(run_dir, run_begin, time.time(),
                                   settings=config.host_settings(project))
    if found_cores:
        run_events.append({"t_wall": time.time(), "event": "cores.collected",
                           "kept": [c["kept"] for c in found_cores if c.get("kept")],
                           "skipped": [c["source"] for c in found_cores if "kept" not in c]})
    junit_src = logs / "ssv2" / JUNIT
    junit = run_dir / "junit.xml"
    if junit_src.is_file():
        shutil.copyfile(junit_src, junit)
    # a required attachment that failed makes the run an error run (rates leave it out)
    for r in attached:
        why = r.failed() if r.a.get("required") else ""
        if why:
            infra.append(results.Infra("attachment", f"attachment {r.name} (required) {why}"))
    # the run's clock, from the truth file's wall stamps: recorded in either mode; a paced run
    # behind wall time by more than its budget is an error run (time-and-ticking.md)
    cs = truthmod.settings(psettings, settings)   # the run's own real-time factor
    clock_block = None
    if ssv2 is not None:
        try:
            clock_block = truthmod.clock(truthmod.load(run_dir), cs["mode"], cs["max_lag_s"],
                                         cs["rtf"])
        except Exception as e:  # noqa: BLE001 -- an unreadable trace is the judges' to report
            run_events.append({"t_wall": time.time(), "event": "clock.unread", "why": str(e)})
        if cs["mode"] == "paced" and clock_block is None:
            infra.append(results.Infra("clock_lag", "the paced clock found no wall stamps in "
                                       "the truth file, so its lag is unknown"))
        elif clock_block is not None and not clock_block["ok"]:
            lag = clock_block["lag_s"]["max"]
            infra.append(results.Infra(
                "clock_lag", f"the paced clock fell {lag * 1000:.0f} ms behind wall time, beyond "
                f"its {cs['max_lag_s'] * 1000:.0f} ms budget ({clock_block['frames_over']} of "
                f"{clock_block['frames']} frames over)"))
    # 092 K12: the commanded entities' lag (lockstep: 1 at every frame, else an error run) and
    # what the world server could not apply, from the truth file
    commands_block = None
    claimers = [a for a in (psettings.get("attachments") or []) if a.get("commands")]
    if ssv2 is not None and claimers:
        try:
            commands_block, why = command_check(truthmod.load(run_dir), claimers)
        except Exception as e:  # noqa: BLE001 -- an unreadable trace is the judges' to report
            run_events.append({"t_wall": time.time(), "event": "commands.unread", "why": str(e)})
            why = None
        if why:
            infra.append(why)
    # scensim #198: the scenario's sensor faults, as scensim.fault tried them and the relay
    # kept them; one refused, or lost on the way, makes it an error run
    from scensim import fault as faultmod   # noqa: PLC0415
    tried = faultmod.attempts(run_dir)
    faults_block, why = faultmod.check(
        tried, faultmod.ledger(rec, faultmod.ledger_entities(tried), run_id) if tried else [])
    if why:
        infra.append(why)
    # scensim #387: the scenario's door commands, as scensim.door tried them; one not applied
    # makes it an error run
    from scensim import door as doormod   # noqa: PLC0415
    doors_block, why = doormod.check(doormod.attempts(run_dir))
    if why:
        infra.append(why)
    # scensim #201: a pilot in lockstep, its frames read from acb's and its own logs; a miss is
    # a pilot_lag error run
    lockstep_blocks = {}
    for p, _entry in run_pilots:
        if (p.get("spec") or {}).get("lockstep") is True:
            block = lockstepmod.summary(run_dir, p["entity"])
            lockstep_blocks[p["entity"]] = block
            lag = lockstepmod.lag_message(p["entity"], block, initialized=ssv2 is not None)
            if lag:
                infra.append(results.Infra("pilot_lag", lag))
    # scensim #29: what the run's Initialize sent and its world applied; a run that ended before
    # SSv2 initialized leaves its seed pending, so it is cleared for the next run
    if seed_sent:
        if ssv2 is not None:
            world_seed_block = read_run_seed(rec, call=_seed_call)
        else:
            send_run_seed(rec, None, call=_seed_call)
    # scensim #148: the seed each receiver logged at its spawn, the stack's pilots' and the
    # run's own; a run that never initialized spawned no ego, so it has none to check
    if ssv2 is not None and gnss_since is not None:
        sent = dict(gnss_sent)
        got = {e: gnssmod.applied(rec, e, gnss_since) for e in gnss_sent}
        for p, entry in run_pilots:
            seed = (entry.get("args") or {}).get(gnssmod.PARAM)
            if seed is not None:
                sent[p["entity"]] = seed
                got[p["entity"]] = gnssmod.applied(rec, p["entity"], gnss_since, root=logs)
        if sent:
            gnss_block, why_gnss = gnssmod.block(sent, got, simulator=rec.get("simulator"))
            if why_gnss:
                infra.append(results.Infra("stack", why_gnss))
    # 092 K9: each knob profile's commanded and read-back values, from the gap trace's knob
    # lines; one the world did not follow within its tolerance makes it an error run
    profile_plan = (knob_block or {}).pop("_profile_plan", None)
    if profile_plan:
        try:
            lines = [k for t in truthmod.load(run_dir) for k in t.knobs]
        except Exception as e:  # noqa: BLE001 -- an unreadable trace: the profiles unverified
            lines = []
            run_events.append({"t_wall": time.time(), "event": "knobs.unread", "why": str(e)})
        summary = knobsmod.profile_summary((psettings.get("world") or {}).get("knobs"),
                                           profile_plan, lines)
        knob_block["profiles"] = summary
        knobsmod.merge_static(knob_block, summary)   # 092 K9e: environment: per field
        bad = [k for k, e in summary.items() if not e["ok"]]
        if bad and ssv2 is not None:
            knob_block["ok"] = False
            e = summary[bad[0]]
            why = ("no knob line in the gap trace" if not e["frames"] else
                   e["why"] if e.get("why") else
                   f"{e['unread']} send(s) not read back" if e["unread"] else
                   f"its read-back off by {e['max_deviation']:.4g}, beyond {e['tolerance']:.4g} "
                   f"(frames {', '.join(map(str, e['off_frames'][:5]))})")
            infra.append(results.Infra("knob_profile", f"knob profile {bad[0]}: {why}"))
    # 092 K9f-a: each zone a knob set, from the truth's first road_condition record read back
    # after a step; a mismatch, or no such record, makes it an error run
    if zone_runs and ssv2 is not None and knob_block is not None:
        why = judge_zones(zone_runs, run_dir, knob_block, run_events)
        if why:
            infra.append(results.Infra("knob_mismatch", why))
    # scensim #30: a knob's surface map, from the first road_condition record read back after a
    # step that names one (SURFACE_MAP_APPLIED); another map makes it an error run
    if ssv2 is not None and knob_block is not None:
        why = judge_surface_maps(run_dir, knob_block, run_events)
        if why:
            infra.append(results.Infra("knob_mismatch", why))
    # issue 161: a weather: knob CARLA's immediate read-back could not judge, from a read now,
    # after the run, the stack still up
    if ssv2 is not None and knob_block is not None:
        knob_block, why = (ctx.weather_after_run or weather_after_run)(rec, knob_block)
        if knob_block.get("weather_after_run"):
            run_events.append({"t_wall": time.time(), "event": "knobs.weather_after_run",
                               "ok": not why})
        if why:
            infra.append(results.Infra("knob_mismatch", why))
    # issue 189: the contact judge before the verdict, so an undeclared contact fails the run
    # (as run_suite's --physical-verdict did, roadmap 021); the other judges come after it
    judge_list = config.project_settings(project).get("judges")
    contact = None
    if ssv2 is not None:
        reporting = (rec.get("episodes") or {}).get(episodesmod.CONTACTS) is not None
        contact = judgesmod.run_contact(judge_list, run_dir, project, reporting)
        if contact is not None:
            run_events.append({"t_wall": time.time(), "event": "contact.judged",
                               "verdict": contact["verdict"]})
            if contact["verdict"] == results.ERROR and contact.get("exit_code") not in (0, 1):
                infra.append(results.Infra(
                    "contact_judge", f"{judgesmod.CONTACT} did not judge the run: "
                    f"{contact.get('message') or 'no message'}"))
    verdict, reason = results.verdict_from(
        junit if junit.is_file() else None, infra,
        hint="" if junit.is_file() else results.ssv2_hint(logs / "scenario"))
    box = None
    attachments = config.project_settings(project).get("attachments")
    unseen = judgesmod.not_observed(run_dir) if junit.is_file() else []
    if junit.is_file() and judgesmod.box_gap_wanted(attachments, unseen):
        # issue 206: a commanded entity reports no contact impulse; the boxes judge it. Issue
        # 345: so does any entity physical_verdict names not observed (a pedestrian posed with
        # physics off); in a run that commands nothing, those alone
        box = judgesmod.box_gap(
            run_dir, None if judgesmod.box_gap_wanted(attachments) else unseen)
        run_events.append({"t_wall": time.time(), "event": "box_gap.judged",
                           "verdict": box["verdict"]})
        if box["verdict"] == results.FAILED and verdict == results.PASSED:
            verdict, reason = results.FAILED, box["message"]
        if box["verdict"] == results.FAILED:
            events.append({"t_sim": (box.get("closest") or {}).get("sim_time"),
                           "t_wall": time.time(), "type": box["event"],
                           "message": box["message"]})
        elif box["verdict"] == results.ERROR and verdict != results.ERROR:
            verdict, reason = results.ERROR, box["message"]
    if spec.pre_roll and spec.pre_roll.get("info") and verdict != results.ERROR:
        # 092 E1b row 2 (133): a replay whose ego was not at the record's speed at the record's
        # pose is not the record's; an error, named, whatever SSv2 said
        from scensim import preroll as prmod   # noqa: PLC0415
        frames = []
        for f in sorted((run_dir / "gap_trace").glob("*.jsonl")):
            with open(f) as fh:
                frames += [json.loads(line) for line in fh if line.strip()]
        c = prmod.check(spec.pre_roll["info"], frames)
        if not c["ok"]:
            verdict, reason = results.ERROR, f"--pre-roll: {c['why']}"
    for msg in infra:
        events.append({"t_sim": None, "t_wall": time.time(), "type": results.STACK_ERROR,
                       "message": str(msg)})
    (ctx.end_episodes or end_episodes)(rec, [p["entity"] for p in pilots], verdict, reason,
                                       run_id)
    run_events.extend(ros_call_events(ros_call_failures))
    run_events.append({"t_wall": time.time(), "event": "run.end", "verdict": verdict})
    tl = timeline.build(run_events + [dict(e, event=e["type"]) for e in events],
                        slices_dir=logs, default_t=t0)
    timeline.write(tl, run_dir / "timeline.jsonl")
    if capture in ("full", "debug"):
        samples.append(host_sample())
        (run_dir / "host.json").write_text(json.dumps(samples, indent=2) + "\n")

    prov = results.provenance(ctx.workspace or stackmod.workspace_root() or project, project,
                              build=results.installed_build())
    prov.update(simulator=rec.get("simulator"), stack_id=rec.get("stack_id"),
                launcher=launchermod.of(rec),  # 079: which launcher ran the stack
                spec_hash=rec.get("spec_hash") or {})
    carla_launch = simmod.launch_provenance(rec)
    if carla_launch:
        prov["carla"] = carla_launch   # the CARLA and its command line (077 item 54)
    if load_start is not None:
        prov["load"] = {"start": load_start, "end": load_end or results.host_load()}
    if external:
        prov["external"] = external   # the parts the stack did not start, and their describe
    aw = autoware_overlays(rec, pilots, logs)
    if aw:
        prov["autoware_overlay"] = aw   # the fix overlay or stock Autoware, per pilot (issue 236)
    overlays = {p["entity"]: p["overlays"] for p in pilots if p.get("overlays")}
    if overlays:
        prov["overlays"] = overlays   # each pilot's own workspaces, path and commit (G60)
    containers = containers_provenance(pilots)
    if containers:
        prov["containers"] = containers   # each pilot's container mode and config (096 B)
    components = {p["entity"]: p["component"] for p in pilots if p.get("component")}
    if components:
        # each pilot's control component: entry point, params, truth settings, and the package found
        # (dist, version, module file and sha256) -- the twin release's component (roadmap 091 W3, J2)
        prov["components"] = components
    interfaces = {p["entity"]: p["vehicle_interface"] for p in pilots
                  if p.get("vehicle_interface") not in (None, "autoware")}
    if interfaces:
        prov["vehicle_interfaces"] = interfaces   # the profile each ego's stack drove (roadmap 091 W18)
    if rec.get("not_applied"):
        # what each car's spec says that the simulator did not apply (roadmap 091 W24)
        prov["not_applied"] = rec["not_applied"]
    stage = stagemod.provenance(project, rec)
    if stage is not None:
        prov["stage"] = stage   # the authored map's stage, as the world server loaded it (091 W15)
    world_server = worldmod.carla_world_settings(rec)
    if world_server:
        prov["world_server"] = world_server
    if rec.get("simulator") == "isaac":
        # the lidar's lag its physics rate implies, lived with (issue 196)
        prov["isaac"] = worldmod.isaac_lidar_lag(rec, settings.get("frame_rate", ssv2mod.DEFAULTS["frame_rate"]))
        # its version: a claim's system under test names it (testing framework step 2)
        from scensim import isaac as isaacmod   # noqa: PLC0415
        prov["isaac"]["version"] = isaacmod.version(isaacmod.root(ctx.host))
    if ctx.testbench:
        prov["testbench"] = dict(ctx.testbench)   # its name and workspace (081 step 3)
    sample_block = replay_block = None
    if spec.sample is not None:
        # the record bound to what ran it: world and car, a new id (roadmap 092 K3)
        bound, notes = sampledmod.bind(spec.sample, rec, prov, pilots)
        (run_dir / sampledmod.RECORD_FILE).write_text(json.dumps(bound, indent=2) + "\n")
        sample_block = sampledmod.summary(spec.sample, bound)
        applied, seed_notes = sampledmod.applied_seeds(
            spec.sample, pilots, gnss={e: v["applied"] for e, v in (gnss_block or {}).items()})
        sample_block["pilot_seeds"] = applied   # what each pilot ran with
        notes += seed_notes
        if notes:
            sample_block["unbound"] = notes
        if spec.replay_of is not None:
            replay_block = {"of": spec.sample["id"], "of_run": spec.replay_of or None,
                            "target": {"simulator": rec.get("simulator"),
                                       "version": (prov.get("carla") or {}).get("version"),
                                       "stack_id": rec.get("stack_id"), "seat": rec.get("seat"),
                                       "world": bound["world"]}}
            if spec.pre_roll:
                replay_block["pre_roll"] = spec.pre_roll.get("info")
    result = results.RunResult(
        run_id=run_id, verdict=verdict, reason=reason,
        scenario={"file": sc_rel, "sha256": resolved["scenario"]["sha256"],
                  "parameters": {k: v for k, v in spec.parameters.items()},
                  "repetition": spec.repetition, "seed": spec.seed,
                  **({"seed_scheme": spec.seed_scheme} if spec.seed_scheme else {})},
        ssv2=results.ssv2_block(junit if junit.is_file() else None),
        events=events,
        metrics={"duration_s": round(t_end - t_start, 3), **frame_metrics},
        pilots={p["entity"]: {"kind": p["kind"], "vehicle": p.get("vehicle"),
                              "inputs": p.get("inputs") or [],
                              "lifetime": p.get("lifetime", "stack"),
                              # its RMW, domain and router (roadmap 096 A)
                              **stackmod.pilot_middleware(p),
                              # how far its launch had loaded at the run's end (issue 065), so an
                              # audit needs no stack logs; None for a pilot with no console
                              "composables": timeline.composables_state(
                                  pilot_console(rec, p, logs)),
                              **({"lockstep": lockstep_blocks[p["entity"]]}
                                 if lockstep_blocks.get(p["entity"]) is not None else {})}
                for p in pilots},
        provenance=prov, sample=sample_block, replay=replay_block,
        attachments={r.name: r.record() for r in attached} or None, knobs=knob_block,
        anchors=spec.anchors, maps=maps_block,
        error=results.error_block(verdict, infra, reason), clock=clock_block,
        commands=commands_block, faults=faults_block, doors=doors_block, debug=debug_options(pilots, project) or None,
        world_seed=world_seed_block, leftovers=leftovers, gnss_seeds=gnss_block,
        pose_source=pose_sources(pilots, project) or None,
        requirements=requirements_block(
            spec, run_dir, map_dir=stackmod.map_dir(project, rec["map"]) if rec.get("map")
            else None) if junit.is_file() else None)
    result.write(run_dir / "result.json")
    judged = ([contact] if contact else []) + ([box] if box else []) + judgesmod.run_all(
        judgesmod.after_verdict(judge_list), run_dir, project, verdict)
    if capture == "result":
        runsmod.downgrade(run_dir, "result")
    runsmod.apply_keep(run_dir, verdict, lg.get("keep") or {},
                       judged=[(r or {}).get("verdict") for r in judged],
                       reads=judgesmod.read_files(judge_list))
    if crashed and rec.get("map"):
        restart_pilots(ctx, crashed)
    return result


def restart_pilots(ctx: Context, crashed):
    """After a pilot's process crashed during a run: the stack's pilots afresh, before any
    other run (this command's or the next one's) finds them broken. Under ros2 launch a
    component's crash took its whole container, and the pilot's launch runs on without it;
    play_launch restarted the component alone, and the restart costs only time (079 step 5)."""
    out = ctx.out or sys.stdout
    out.write(f"pilots   restarting after the crash of {', '.join(sorted(crashed))}\n")
    out.flush()
    msg = ensure_map(ctx, ctx.stack.get("map"), restart=True)
    if not msg:
        msg = wait_pilots_ready(ctx)
    if msg:
        # said once; this command's later runs end `error` at once with it, rather than
        # each waiting out the readiness timeout
        ctx.pilots_broken = f"the pilots did not come back after the crash: {msg}"
        out.write(f"warning  {ctx.pilots_broken}\n")
    else:
        out.write("pilots   ready again\n")
    out.flush()


def wait_pilots_ready(ctx: Context):
    """None once every stack pilot of ``ctx.stack`` is ready, else why not (within
    ``ctx.ready_timeout``)."""
    rec = ctx.stack
    waiting = [p for p in rec.get("pilots", []) if p.get("lifetime", "stack") != "run"]
    why = {p["entity"]: [] for p in waiting}
    watches = {p["entity"]: CrashWatch(pilot_console(rec, p, None)) for p in waiting
               if rec.get("proc")}
    deadline = time.time() + ctx.ready_timeout
    loading = {}    # entity: what its launch still has to load (issue 065)
    while waiting:
        for p in list(waiting):
            # a composable that did not load is not ready, whatever its topics say (issue 064)
            missing = (timeline.missing_composables(watches[p["entity"]].path)
                       if p["entity"] in watches else "")
            if missing:
                return (f"pilot {p['entity']} is not ready: its launch did not load {missing} "
                        f"(see {watches[p['entity']].path})")
            # nor is one still constructing a composable (a TensorRT build), whatever its topics
            # say: a run would be judged against an Autoware with, say, no lidar detection (065)
            pending = (timeline.composables_pending(
                watches[p["entity"]].path, launch=p.get("kind") in timeline.LAUNCH_KINDS)
                       if p["entity"] in watches else "")
            if pending:
                loading[p["entity"]] = pending
                continue
            loading.pop(p["entity"], None)
            if stackmod.check_ready(p.get("ready"), stackmod.ros_env(rec, p["domain"], p),
                                    why=why[p["entity"]]):
                waiting.remove(p)
                continue
            failed = watches[p["entity"]].launch_failed() if p["entity"] in watches else None
            if failed:
                return (f"pilot {p['entity']} is not coming up: {failed} (see "
                        f"{watches[p['entity']].path})")
        if waiting and time.time() >= deadline:
            return "; ".join(
                (f"pilot {p['entity']} is not ready: its launch is still loading composables "
                 f"({ctx.ready_timeout:.0f} s): {loading[p['entity']]} (see "
                 f"{watches[p['entity']].path})") if p["entity"] in loading else
                (f"pilot {p['entity']} never became ready ({ctx.ready_timeout:.0f} s)"
                 + (f": {why[p['entity']][0]}" if why[p["entity"]] else ""))
                for p in waiting)
        if waiting:
            time.sleep(2.0)
    return None


def debug_options(pilots, project=None) -> list:
    """The debug options (results.DEBUG_OPTIONS) any of a stack's pilots has (issue 195; a
    truth_debug aeb_ttc pilot, 092 E1b row 2)."""
    out = [o for o in results.DEBUG_OPTIONS if o not in ("aeb_ttc_truth_debug",
                                                          "pilot_truth_pose")
           and any((p.get("spec") or {}).get(o) is True for p in pilots or ())]
    if any(stackmod.aeb_truth_debug(p.get("spec"), project) for p in pilots or ()):
        out.append("aeb_ttc_truth_debug")
    if any(projectmod.pilot_truth(p.get("spec"), project) for p in pilots or ()):
        out.append("pilot_truth_pose")
    return out


def pose_sources(pilots, project=None) -> dict:
    """Issue 202: each simple pilot's pose source, {entity: sensors | truth_debug}."""
    out = {}
    for p in pilots or ():
        source = projectmod.pose_source(p.get("spec"), project)
        if source is not None:
            out[p.get("entity") or "ego"] = source
    return out


def outcome(result: results.RunResult, expect=None) -> int:
    """The exit code a run contributes: a debug run's is EXIT_DEBUG whatever its verdict."""
    if result.debug:
        return EXIT_DEBUG
    if expect is not None:
        return EXIT_OK if result.verdict == expect else (
            EXIT_INFRA if result.verdict == results.ERROR else EXIT_FAILED)
    return {results.PASSED: EXIT_OK, results.FAILED: EXIT_FAILED}.get(result.verdict, EXIT_INFRA)


def line(result: results.RunResult, run_dir: Path, expect=None) -> str:
    tag = result.verdict + (f" (expected {expect})" if expect else "")
    why = f"  {result.reason}" if result.reason else ""
    warn = judgesmod.contact_warning(run_dir)
    why += f"  {warn}" if warn else ""
    note = judgesmod.contact_note(run_dir)   # issue 345: which judge decided, any disagreement
    why += f"  {note}" if note else ""
    judged = judgesmod.summary(run_dir)
    jud = ("  judges: " + " ".join(f"{k}={v}" for k, v in judged.items())) if judged else ""
    # issue 195: last, so a reader of the first fields (verdict, run, directory) is not misled
    mark = (f"  [debug: {', '.join(result.debug)}; {results.DEBUG_NOTE}]"
            if result.debug else "")
    return f"{tag:<8} {result.run_id}  {run_dir}{jud}{why}{mark}"


# --- the command ----------------------------------------------------------------------------

def context(project_arg=None, seat=None, logs=None, wait=0.0, start=False, stack_command=None,
            stack_timeout=None, map_name=None, **kw) -> Context:
    """The project, its host settings and its live stack. ``start``: when the project has no
    live stack, start one (``start_stack``, its pilots on ``map_name``, the first run's map)
    and wait for it (``stack_timeout``, else ``wait`` when given, else STACK_START_TIMEOUT);
    ``Context.started`` is then that stack, which the caller stops or keeps. A stack that is
    up but differs from the project is refused, never replaced."""
    try:
        project = config.writable_project(config.find_project(project_arg or None))
        over = {}
        if seat not in (None, ""):
            over["seat"] = seat
        if logs:
            over["logs"] = logs
        host = config.host_settings(project, over)
    except config.ConfigError as e:
        raise Refused(str(e)) from None
    started = None
    try:
        rec = find_stack(project, host)
    except NoStack:
        if not start:
            raise
        started = start_stack(project, host, stack_command, kw.get("out"), map_name=map_name)
        try:
            rec = wait_started(started, project, host,
                               stack_timeout or (wait or None) or STACK_START_TIMEOUT)
            started.record = rec
        except BaseException:
            started.stop()   # half up is of no use to anyone; it was ours
            raise
    try:
        rec = check_stack(rec, project, wait)
    except BaseException:
        if started is not None:
            started.stop()
        raise
    return Context(project=project, host=host, stack=rec, runs_root=runs_dir(project, host),
                   started=started, **kw)


def _parse_params(items) -> dict:
    out = {}
    for it in items or []:
        k, sep, v = it.partition("=")
        if not sep or not k:
            raise Refused(f"--param {it!r}: give name=value")
        try:
            out[k] = yaml.safe_load(v)
        except yaml.YAMLError:
            out[k] = v
    return out


def run_suite(ctx: Context, specs, suite_dir: Path = None, resume=False, retry=None) -> int:
    out = ctx.out or sys.stdout
    retry = retry or {}
    times = int(retry.get("times") or 0) if (retry.get("on") or "error") == "error" else 0
    worst = EXIT_OK
    done = {}
    if suite_dir is not None:
        suite_dir.mkdir(parents=True, exist_ok=True)
        if resume:
            _resume_seeds(specs, suite_dir)
        for link in suite_dir.iterdir():
            if not link.is_symlink():
                continue
            if resume and (link / "result.json").is_file():
                done[link.name] = link
            else:
                link.unlink()
    todo = [sp for sp in specs if sp.key not in done]
    if todo:
        lg = logging_for(config.project_settings(ctx.project).get("logging"), todo[0].logging)
        try:
            # retries are not budgeted: they replace a run whose logs keep prunes
            problem = budgetmod.check(lg.get("budget"), len(todo), ctx.runs_root)
        except ValueError as e:
            problem = f"logging.budget: {e}"
        if problem:
            raise Refused(problem)
    for spec in specs:
        if spec.key in done:
            r = runsmod.load(done[spec.key]) or {}
            out.write(f"skipped  {spec.key}  (resume: {r.get('verdict')} in "
                      f"{os.path.realpath(done[spec.key])})\n")
            verdict = r.get("verdict")
            if verdict in results.VERDICTS:
                worst = max(worst, outcome(results.RunResult(spec.key, verdict), spec.expect))
            continue
        for attempt in range(times + 1):
            res = run_spec(ctx, spec, attempt)
            d = ctx.runs_root / res.run_id
            out.write(line(res, d, spec.expect) + "\n")
            out.flush()
            if res.verdict != results.ERROR:
                break
        if suite_dir is not None:
            link = suite_dir / spec.key
            if link.is_symlink():
                link.unlink()
            os.symlink(d, link)
        worst = max(worst, outcome(res, spec.expect))
    if suite_dir is not None:
        csv_path, junit_path = runsmod.summarize(suite_dir)
        out.write(f"summary: {csv_path}\n")
        for note in runsmod.mixed_seats_notes(suite_dir):
            out.write(note + "\n")
    return worst


def main(argv=None, out=None, stack_command=None) -> int:
    out = out or sys.stdout
    ap = argparse.ArgumentParser(
        prog="scensim run",
        description="Run a testbench, one of its suites or scenarios, on its stack (started when "
                    "none serves it, and left up).")
    ap.add_argument("--replay", metavar="RUN_DIR|RECORD",
                    help="run a sample record again, same values and seeds: a sampled run's "
                         "directory, or a record file (.json, .yaml, .jsonl with --index)")
    ap.add_argument("--index", type=int, help="with --replay of a .jsonl: which record (0-based)")
    ap.add_argument("--pre-roll", choices=("back", "shift"), default=None,
                    help="with --replay of a record whose ego starts at speed: a seat spawns at "
                         "rest, so move the ego's start back along its lanes (back) or the rest "
                         "of the scene downstream (shift) by aeb_ttc's pre-roll distance; the "
                         "run's result names the change")
    ap.add_argument("target", nargs="?", help="<testbench> (its default suite), <testbench>/<suite>, "
                                   "<testbench>/<path>, or a scenario, suite or directory path")
    ap.add_argument("--repeat", type=int, help="repetitions (a suite's repetitions: otherwise)")
    ap.add_argument("--seeds", metavar="A-B",
                    help="one run per seed from A to B (rollouts; a suite's seed: otherwise); "
                         "not with --repeat")
    ap.add_argument("--shard", help="i/n: every n-th run from the i-th (1-based)")
    ap.add_argument("--resume", action="store_true", help="skip a suite's runs with a result")
    ap.add_argument("--logs", help="the log root (default: the host settings' logs:)")
    ap.add_argument("--capture", choices=runsmod.LEVELS,
                    help="record at this level and keep it whatever the verdict "
                         "(full: + rosbags of the key topics; debug: + every topic)")
    ap.add_argument("--project", help="for a path target: the testbench directory it belongs to "
                                      "(default: found from the working directory)")
    ap.add_argument("--seat", help="the stack's seat (default: the host settings' seat:)")
    ap.add_argument("--param", action="append", metavar="NAME=VALUE",
                    help="a scenario parameter (repeatable); NAME=[a,b,c] runs each value, one "
                         "more grid axis")
    ap.add_argument("--timeout", type=float,
                    help=f"SSv2's global_timeout, s (default {DEFAULT_TIMEOUT}, or a scenario's own"
                         " time limit plus a margin when longer; this value is not raised)")
    ap.add_argument("--wait", type=float, default=0.0,
                    help="seconds to wait for the stack to become ready (default: refuse now)")
    ap.add_argument("--ready-timeout", type=float, default=READY_TIMEOUT,
                    help=f"seconds a run waits for its pilots' readiness ({READY_TIMEOUT})")
    ap.add_argument("--start-stack", action="store_true",
                    help="start the project's stack when none is up, and leave it up")
    ap.add_argument("--stop-stack", action="store_true",
                    help="as --start-stack, and stop the stack after the runs (one-shot: "
                         "scripts, CI); it stops only a stack this command started, and one "
                         "already up stays up")
    ap.add_argument("--stack-timeout", type=float,
                    help=f"seconds a started stack has to become ready ({STACK_START_TIMEOUT:.0f})")
    ap.add_argument("--seats", metavar="LIST|auto",
                    help="run the suite on these seats at once (0,1 or auto), each with its own "
                         "stack and CARLA (seats.carla), into one report (roadmap 088)")
    ap.add_argument("--keep-stacks", action="store_true",
                    help="with --seats: leave the seats' stacks up afterwards (default: stopped)")
    try:
        args = ap.parse_args(ros_args(sys.argv[1:] if argv is None else argv))
    except SystemExit as e:
        return EXIT_OK if e.code == 0 else EXIT_REFUSED
    if args.repeat is not None and args.repeat < 1:
        sys.stderr.write("scensim run: --repeat must be at least 1\n")
        return EXIT_REFUSED
    args.seed = None
    args.seed_scheme = None
    if args.replay:
        clash = [f for f, v in (("a target", args.target), ("--repeat", args.repeat),
                                ("--seeds", args.seeds), ("--param", args.param),
                                ("--seats", args.seats), ("--shard", args.shard)) if v]
        if clash:
            sys.stderr.write(f"scensim run: refused: --replay runs the record as it is; drop "
                             f"{', '.join(clash)}\n")
            return EXIT_REFUSED
    elif args.target is None:
        sys.stderr.write("scensim run: refused: a target (or --replay)\n")
        return EXIT_REFUSED
    elif args.index is not None:
        sys.stderr.write("scensim run: refused: --index is for --replay\n")
        return EXIT_REFUSED
    if args.pre_roll and not args.replay:
        sys.stderr.write("scensim run: refused: --pre-roll is for --replay\n")
        return EXIT_REFUSED
    if args.seeds is not None:
        try:
            if args.repeat is not None:
                raise Refused("--seeds gives the number of runs itself; drop --repeat")
            args.seed, args.repeat = seeds(args.seeds)
            args.seed_scheme = "plus-k"    # the seeds the user names, A to B (#48)
        except Refused as e:
            sys.stderr.write(f"scensim run: refused: {e}\n")
            return EXIT_REFUSED
    return _main(args, out, stack_command)


def check_scenarios(project: Path, specs, testbench: str = None) -> None:
    """Refuse a run whose scenario the project cannot run (its pilots, its simulator; G66):
    the stack starts without them, so one CARLA-only scenario in an Isaac project refuses
    only the runs that name it."""
    files = list(dict.fromkeys(s.scenario for s in specs if not s.distribution))
    found = projectmod.scenario_problems(project, files)
    if found:
        if testbench is None:
            raise Refused("project check found problems in the scenario:\n" +
                          "\n".join(str(f) for f in found))
        raise Refused("testbench check found problems in the scenario:\n" + "\n".join(
            testbenches.shown_finding(str(f), testbench, project) for f in found))


def check_project_once(project: Path, testbench: str = None, check=None) -> None:
    """``--seats``: what each seat's stack would refuse to start on (a map or dataset not
    fetched, ...), refused once here, before any seat starts, rather than by every seat."""
    found = (check or projectmod.check_stack)(project)
    if not found:
        return
    kind = "testbench" if testbench is not None else "project"
    raise Refused(f"{kind} check found problems; no seat was started:\n" + "\n".join(
        str(f) if testbench is None else testbenches.shown_finding(str(f), testbench, project)
        for f in found))


def open_testbench(target: str, logs=None):
    """``(testbench, its directory to run in, the rest of the target)`` when ``target`` names a
    testbench: ``<tb>[/<rest>]`` from the ament index (its work directory), or a directory
    holding testbench.yaml (itself); None for any other target. Refused (081 step 3): a name
    not built in the sourced chain, or built over another scensim."""
    try:
        sp = testbenches.split(target)
        if sp is not None:
            tb = testbenches.find(sp[0])
            problem = testbenches.version_problem(tb)
            if problem:
                raise Refused(problem)
            over = {"logs": logs} if logs else {}
            return tb, testbenches.work_dir(tb, config.host_settings(None, over)), sp[1]
        t = Path(target).expanduser()
        if not (t.is_dir() and ((t / config.PROJECT_FILE).is_file()
                                or config.old_project_file(t))):
            return None
        tb = testbenches.at_path(t)
        return tb, tb.share, ""
    except (testbenches.TestbenchRefused, config.ConfigError) as e:
        raise Refused(str(e)) from None


def resolve_target(args) -> dict:
    """A testbench target: ``args.project`` and ``args.target`` set to its directory and the
    file run (``<tb>`` alone: its default suite; ``<tb>/<suite>`` before ``<tb>/<path>``).
    ``{name, workspace}``, or None when the target is no testbench."""
    found = open_testbench(args.target, args.logs)
    if found is None:
        return None
    tb, d, rest = found
    try:
        target = testbenches.in_testbench(tb, d, rest)
    except (testbenches.TestbenchRefused, config.ConfigError) as e:
        raise Refused(str(e)) from None
    args.project, args.target = str(d), str(target)
    return {"name": tb.name, "workspace": str(tb.workspace())}


def _dispatch(args, out, tbinfo) -> int:
    """``--seats``: the suite on several seats at once (scensim.dispatch)."""
    from scensim import dispatch, seat as seatmod
    try:
        project = config.writable_project(config.find_project(args.project or None))
        host = config.host_settings(project, {"logs": args.logs} if args.logs else {})
        if config.project_settings(project).get("simulator") != "carla":
            raise Refused(f"--seats runs a CARLA testbench; {project.name} is on "
                          f"{_simulator(project) or 'no simulator'}")
        seats = dispatch.parse_seats(args.seats, host, seatmod.seats_source(project))
        cfg = dispatch.settings(host)
    except (config.ConfigError, dispatch.DispatchRefused) as e:
        raise Refused(str(e)) from None
    specs, suite = expand(Path(args.target), project, args.repeat, _parse_params(args.param),
                         args.seed, args.seed_scheme)
    if args.timeout:
        for s in specs:
            s.timeout = args.timeout
    if args.capture:
        for s in specs:
            s.logging = {**(s.logging or {}), "capture": args.capture, "keep": {}}
    suite_dir = None
    name = report_name(Path(args.target), suite, specs)
    if name is not None:
        suite_dir = stackmod.project_root(host["logs"], project.resolve().name) / "suites" / name
        suite_dir.mkdir(parents=True, exist_ok=True)
    elif args.resume:
        raise Refused("--resume is for suites and rollouts (their runs are linked by name)")
    worst = EXIT_OK
    done = set()
    if suite_dir is not None and args.resume:
        _resume_seeds(specs, suite_dir)
    if suite_dir is not None:
        for link in suite_dir.iterdir():
            if not link.is_symlink():
                continue
            if args.resume and (link / "result.json").is_file():
                r = runsmod.load(link) or {}
                out.write(f"skipped  {link.name}  (resume: {r.get('verdict')} in "
                          f"{os.path.realpath(link)})\n")
                done.add(link.name)
                spec = next((s for s in specs if s.key == link.name), None)
                if spec is not None and r.get("verdict") in results.VERDICTS:
                    worst = max(worst, outcome(results.RunResult(spec.key, r["verdict"]),
                                               spec.expect))
            else:
                link.unlink()
    todo = [s for s in specs if s.key not in done]
    if todo:
        lg = logging_for(config.project_settings(project).get("logging"), todo[0].logging)
        try:
            problem = budgetmod.check(lg.get("budget"), len(todo), runs_dir(project, host))
        except ValueError as e:
            problem = f"logging.budget: {e}"
        if problem:
            raise Refused(problem)
    autoware = dispatch.autoware_pilots(project)
    vram, load = dispatch.seat_needs(cfg, autoware)
    out.write(f"dispatch {len(todo)} run(s) on seat(s) {', '.join(str(s.index) for s in seats)}"
              f"; a seat ({dispatch._what(autoware)}) needs {vram:.0f} MiB free and adds "
              f"about {load:.0f} to the load\n")
    out.flush()
    d = dispatch.Dispatcher(
        todo, seats, cfg, suite_dir, (suite or {}).get("retry"), out=out, autoware=autoware,
        worker_argv=dispatch.worker_argv_for(project, args.logs, args.ready_timeout,
                                             args.stack_timeout, args.keep_stacks, tbinfo))
    return max(worst, d.run())


def _seats_flags(args):
    """The flags --seats does not take, refused before anything else is looked at."""
    if not args.seats:
        if args.keep_stacks:
            raise Refused("--keep-stacks is for --seats")
        return
    for flag, given in (("--seat", args.seat), ("--shard", args.shard), ("--wait", args.wait),
                        ("--stop-stack", args.stop_stack)):
        if given:
            raise Refused(f"--seats takes no {flag}: each seat's stack is started for the suite "
                          "and stopped after it (--keep-stacks leaves them up)")


def _main(args, out, stack_command=None) -> int:
    ctx = None
    try:
        _seats_flags(args)
        tbinfo = resolve_target(args) if not args.replay else None   # a replay names its file
        if tbinfo is not None:
            # a testbench's stack is started when none serves it, and left up (081 step 3)
            args.start_stack = True
        # the scenarios first, before any stack starts for them
        try:
            early = config.find_project(args.project or None)
        except config.ConfigError:
            early = None   # context() refuses it, in its own words
        first_map = None
        if early is not None:
            early_specs = (replay_specs(args.replay, args.index, early, args.pre_roll) if args.replay else
                           expand(Path(args.target), early, args.repeat,
                                  _parse_params(args.param), args.seed, args.seed_scheme)[0])
            check_scenarios(early, early_specs,
                            testbench=early.name if testbenches.is_work_dir(early) else None)
            first_map = next((m for m in (scenario_map(s.scenario) for s in early_specs) if m),
                             None)
        if args.seats:
            if early is not None:
                check_project_once(early, testbench=early.name
                                   if testbenches.is_work_dir(early) else None)
            return _dispatch(args, out, tbinfo)
        ctx = context(args.project, args.seat, args.logs, args.wait,
                      start=args.start_stack or args.stop_stack, stack_command=stack_command,
                      stack_timeout=args.stack_timeout, ready_timeout=args.ready_timeout,
                      out=out, map_name=first_map)
        ctx.testbench = tbinfo
        if args.replay:
            specs, suite = replay_specs(args.replay, args.index, ctx.project, args.pre_roll), None
            target = specs[0].scenario
        else:
            target = Path(args.target)
            specs, suite = expand(target, ctx.project, args.repeat, _parse_params(args.param),
                                  args.seed, args.seed_scheme)
        if args.timeout:
            for s in specs:
                s.timeout = args.timeout
        if args.capture:
            for s in specs:
                s.logging = {**(s.logging or {}), "capture": args.capture, "keep": {}}
        if args.shard:
            specs = shard(specs, args.shard)
        specs = order_by_map(specs, ctx.stack.get("map"))
        suite_dir = None
        name = report_name(target, suite, specs)
        if name is not None:
            if args.shard:
                name += "_shard-" + args.shard.replace("/", "-of-").replace(" ", "")
            suite_dir = stackmod.project_root(ctx.host["logs"], ctx.project.resolve().name) \
                / "suites" / name
        elif args.resume:
            raise Refused("--resume is for suites and rollouts (their runs are linked by name)")
        return run_suite(ctx, specs, suite_dir, args.resume, (suite or {}).get("retry"))
    except Refused as e:
        sys.stderr.write(f"scensim run: refused: {e}\n")
        return EXIT_REFUSED
    except StackFailed as e:
        sys.stderr.write(f"scensim run: error: {e}\n")
        return EXIT_INFRA
    finally:
        release_turn(ctx)
        started = ctx.started if ctx is not None else None
        if started is not None:
            if args.stop_stack:
                out.write(f"stack    stopping the stack this run started (pid "
                          f"{started.proc.pid})\n")
                out.flush()
                started.stop(out=out)
            else:
                where = ", ".join(str(v) for v in (_simulator(ctx.project),
                                                   (ctx.stack or {}).get("map")) if v)
                out.write(f"stack    {stack_name(ctx.project)} on seat {started.seat}: "
                          f"started{f' ({where})' if where else ''}; left up; stop it with: "
                          f"scensim stack {stack_target(ctx.project)} --stop\n")
                out.flush()


class Terminated(KeyboardInterrupt):
    """SIGTERM, as an interrupt: the runner's finally blocks stop what it started (its run's
    pilots and SSv2, a stack it started with --stop-stack) instead of leaving them behind."""


def _on_term(signum, frame):
    raise Terminated()


def cli(argv=None) -> int:
    """The command line: main() with SIGTERM turned into an interrupt, and SIGINT one too
    even when it was inherited ignored (a script's `&` job; scensim.signals)."""
    previous_int = signalsmod.take_sigint()
    previous = signal.signal(signal.SIGTERM, _on_term)
    try:
        return main(argv)
    except KeyboardInterrupt:
        sys.stderr.write("scensim run: interrupted; what this run started is stopped\n")
        return 130
    finally:
        signal.signal(signal.SIGTERM, previous)
        signal.signal(signal.SIGINT, previous_int)


if __name__ == "__main__":
    sys.exit(cli())
