"""``scensim project new|check``: a starter project, and a project checked before it runs.

docs/design/projects-and-pilots.md, "The project file" and "Ownership". The scenario owns its
map, entities, cars and which entities an external pilot drives (a ``Controller`` named
``agent`` or ``Autoware``, or one with the property ``isEgo``); the project file binds a pilot
to each such entity by name (or an fnmatch pattern).

``check_project(path)`` is what the stack calls before it starts; it returns findings, each
printed as ``problem: <file>: <what> (fix: ...)``.
"""
import argparse
import fnmatch
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from scensim import assets, autoware_side, budget as budgetmod, config, ground as groundmod
from scensim import isaac as isaacmod
from scensim import attachments as attachmentsmod, judges as judgesmod, tools as toolsmod, vehicles as vehiclesmod
from scensim import overlays as overlaysmod, profile as profilemod, record as recordmod
from scensim import ssv2 as ssv2mod, world as worldmod
from scensim import component as componentmod
from scensim import stage as stagemod
from scensim import launcher as launchermod
from scensim.findings import REFUSED, Finding, add_project_option, exit_code, on_host, ros_args

TEMPLATES = Path(__file__).resolve().parent / "templates"
DEFAULT_TEMPLATE = "carla-first-drive"
# a template's files whose names a package cannot carry as they are
RENAMES = {"gitignore": ".gitignore"}
# what `new --from` leaves behind: made on each host, never part of a project's source
NOT_COPIED = ("assets", "state", "runs", ".scensim", ".swb", "play_log")

TOP_KEYS = ("simulator", "assets", "maps", "pilots", "vehicles", "ground", "logging", "judges",
            "attachments", "world", "isaac", "carla", "ssv2", "clock", "default", "purpose")
# issue 202: what the testbench's runs are; `debug` is the only one a pilot on the car's true
# pose (pose_source truth_debug) may run in
PURPOSES = ("evaluation", "debug")
REQUIRED = ("simulator", "pilots", "assets")
SIMULATORS = ("carla", "isaac")
KINDS = ("autoware", "carla_basic", "simple", "launch", "command", "none")
LATER_KINDS = ("container",)
CARLA_ONLY = ("carla_basic",)
COMMON_PILOT_KEYS = ("kind", "vehicle", "args", "lifetime", "ready", "inputs", "rviz", "component",
                     "vehicle_interface", "direct_localization", "rmw", "domain",
                     "container_mode", "play_launch_config", "lockstep")
# A pilot's middleware (roadmap 096 A, issue 248): its RMW and, when fixed, its ROS domain.
# The scenario side stays on the stack's Cyclone profile.
RMWS = ("cyclone", "zenoh")
MAX_ROS_DOMAIN = 232
# the stack's Cyclone profile puts higher domains' ports past 65535 (DomainGain 1000)
MAX_CYCLONE_DOMAIN = 57
MIDDLEWARE_ARGS = ("CYCLONEDDS_URI", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID")
# Issue 195: the truth reaches an autopilot's localization only through the pilot's
# `direct_localization` (a debug option; scensim marks its runs). The vehicle sides' own switches
# for it, and acb's retired true-pose seed, are refused as pilot arguments, by name.
DIRECT_LOCALIZATION_FIX = ("direct_localization: true on the pilot (a debug option; its runs are "
                           "marked and never count as an evaluation)")
RETIRED_PILOT_ARGS = {
    "seed_localization_on_attach": (
        "is retired: acb no longer seeds the true pose; Autoware initializes from its GNSS "
        "(issue 195)", "remove it"),
    "publish_direct_localization": ("is acb's old truth switch, retired (issue 195)",
                                    DIRECT_LOCALIZATION_FIX),
    "truth_pose_estimate": ("would put the truth on the pose estimator's topic without the "
                            "debug mark (issue 195)", DIRECT_LOCALIZATION_FIX),
}
DIRECT_LOCALIZATION_STOCK = (
    "direct_localization turns Autoware's NDT off through autoware_sim_profile's ndt:=none; the "
    "stock profile has no such switch",
    "set autoware_profile: scensim, or start your autoware_launch without a pose estimator "
    "yourself and set direct_localization on a launch pilot")

# the args only the scensim profile takes: what pilots/autoware.launch.xml passes to
# autoware_sim_profile's include and not to the stock one (test_profile_args_on_stock keeps
# the two equal). A stock pilot given one would ignore it, so it is refused by name (issue 180).
SCENSIM_PROFILE_ARGS = ("traffic_light_fusion_only", "publish_ground_truth_objects", "gnss_enabled",
                        "gnss_particle_variance", "gnss_particle_yaw_variance", "max_velocity",
                        "lane_height_check", "compare_map_z_ratio")
SCENSIM_PROFILE_ARG_STOCK = (
    "is an autoware_sim_profile argument; the stock profile runs your autoware_launch as it is "
    "and would ignore it",
    "set autoware_profile: scensim, or remove it")


def stock_profile_arg_problems(pilot: dict, args) -> list:
    """The names among ``args`` that only the scensim profile takes, when ``pilot`` is an
    autoware pilot on another profile (issue 180)."""
    if not isinstance(pilot, dict) or pilot.get("kind") != "autoware" or \
            pilot.get("autoware_profile", "stock") == "scensim" or not isinstance(args, dict):
        return []
    return [k for k in args if k in SCENSIM_PROFILE_ARGS]


def retired_arg_problems(args) -> list:
    """``(name, what, fix)`` for each retired truth argument among a pilot's ``args``."""
    return [(k, *RETIRED_PILOT_ARGS[k]) for k in (args if isinstance(args, dict) else {})
            if k in RETIRED_PILOT_ARGS]
KIND_KEYS = {
    "autoware": ("autoware_launch", "autoware_profile", "overlays", "external", "describe"),
    "launch": ("launch", "agent", "overlays"),
    "command": ("run",),
}
KIND_REQUIRED = {"launch": "launch", "command": "run"}
# roadmap 096 C: the parts of an autoware pilot the stack does not start (the split's Autoware on
# another host; or the whole ego, started by its owner); the stack waits for them, never starts
EXTERNAL_PARTS = ("vehicle_side", "driver")
LIFETIMES = ("stack", "run")
# an autoware pilot's Autoware: stock (the user's autoware_launch, the default) or scensim
# (autoware_sim_profile, an optional import)
AUTOWARE_PROFILES = ("stock", "scensim")
INPUTS = ("sensors", "map", "ground_truth")
LEVELS = ("result", "standard", "full", "debug")
VERDICTS = ("passed", "failed", "error")
LOGGING_KEYS = ("capture", "keep", "budget", "topics", "gap_trace", "truth_topic")
# logging keys the stack acts on, so testbench.yaml's only (a suite runs against a stack as it is)
STACK_LOGGING = {"gap_trace": "the stack records the gap trace for every run or none: "
                              "logging.gap_trace: true in testbench.yaml, then restart the stack",
                 "truth_topic": "the stack's bridge publishes /scensim/truth for every run or none: "
                                "logging.truth_topic: true in testbench.yaml, then restart the stack"}
# designed, not built: refused by name rather than accepted and ignored
LOGGING_NOT_YET = {"levels": "per-process ROS log levels are not built yet; give a pilot its"
                             " own (e.g. args: {log_level: warn}) where its launch takes one",
                   "debug": "DEBUG on named groups is not built yet; capture: debug records"
                            " every topic"}
SUITE_KEYS = ("scenarios", "parameters", "cases", "distribution", "repetitions", "seed",
              "seed_scheme", "expect", "retry", "pilot_args", "logging", "ssv2", "sample", "requirements")
SUITE_ITEM_KEYS = ("path", "ssv2")  # a scenarios: item as a mapping
EXTERNAL_CONTROLLERS = ("agent", "autoware")
MAPS_PREFIX = "$(env SCENSIM_MAPS)/"
RETIRED_MAPS_PREFIX = "$(env CARLA_MAPS)/"  # the developers' maps (the justfile), not a project's
FETCH = assets.FETCH


@dataclass
class Entity:
    name: str
    controller: str = ""
    properties: dict = field(default_factory=dict)
    catalog_entry: str = None
    geometry: dict = field(default_factory=dict)  # an inline Vehicle's numeric axles and box
    # "vehicle", "pedestrian" or "misc_object" when declared inline; None for a catalog entry
    kind: str = None

    @property
    def ego(self) -> bool:
        """SSv2's ego: what ``managed_ego`` is about (the concealer's Autoware)."""
        return (self.controller.lower() == "autoware"
                or str(self.properties.get("isEgo", "")).lower() == "true")

    @property
    def external(self) -> bool:
        return (self.controller.lower() in EXTERNAL_CONTROLLERS
                or str(self.properties.get("isEgo", "")).lower() == "true")


@dataclass
class Scenario:
    path: Path
    logic_file: str = None
    entities: list = field(default_factory=list)
    distribution_of: str = None  # a ParameterValueDistribution's ScenarioFile
    variants: int = 1  # runs SSv2 makes of it: TIER IV ScenarioModifiers, or a distribution's
    time_limit: float = None  # s of simulation time by which the scenario ends itself (G53)
    vehicle_catalogs: list = field(default_factory=list)  # VehicleCatalog Directory paths
    # ParameterDeclarations: name -> declared value, the default a run's pilots take for a
    # {param:<name>} the run does not give (#385); empty for a distribution
    parameters: dict = field(default_factory=dict)


# --- reading scenarios: --------------------------------------------------------------------

def _element(tag, value):
    """A TIER IV YAML scenario's tree as XML: mappings are elements, scalars attributes."""
    el = ET.Element(tag)
    if isinstance(value, dict):
        for k, v in value.items():
            if isinstance(v, dict):
                el.append(_element(k, v))
            elif isinstance(v, list):
                for item in v:
                    el.append(_element(k, item if isinstance(item, dict) else {}))
            elif v is not None:
                el.set(k, str(v))
    return el


def _modifier_variants(mods) -> int:
    """A TIER IV scenario's ScenarioModifiers: the product of each modifier's values (a
    ``list``, or ``start``/``step``/``stop``)."""
    items = (mods or {}).get("ScenarioModifier") if isinstance(mods, dict) else None
    n = 1
    for m in items or []:
        if not isinstance(m, dict):
            continue
        if isinstance(m.get("list"), list):
            n *= max(1, len(m["list"]))
        elif all(k in m for k in ("start", "step", "stop")):
            try:
                start, step, stop = (float(m[k]) for k in ("start", "step", "stop"))
                if step:
                    n *= max(1, int(round((stop - start) / step)) + 1)
            except (TypeError, ValueError):
                pass
    return n


def _distribution_variants(root) -> int:
    """An OpenSCENARIO ParameterValueDistribution's deterministic runs: the value sets of
    a DeterministicParameterDistribution, or the product of its single distributions."""
    det = root.find("ParameterValueDistribution/Deterministic")
    if det is None:
        return 1
    sets = det.findall("DeterministicMultiParameterDistribution/ValueSetDistribution/"
                       "ParameterValueSet")
    n = len(sets) or 1
    for single in det.findall("DeterministicSingleParameterDistribution"):
        values = single.findall("DistributionSet/Element")
        if values:
            n *= len(values)
            continue
        rng = single.find("DistributionRange")
        r = rng.find("Range") if rng is not None else None
        try:
            step = float(rng.get("stepWidth"))
            lo, hi = float(r.get("lowerLimit")), float(r.get("upperLimit"))
            if step:
                n *= max(1, int(round((hi - lo) / step)) + 1)
        except (AttributeError, TypeError, ValueError):
            pass
    return n


TIME_RULES = ("greaterThan", "greaterOrEqual", "equalTo")


def _parameters(root) -> dict:
    return {d.get("name"): d.get("value")
            for d in root.iterfind("ParameterDeclarations/ParameterDeclaration")}


def _seconds(v, params):
    v = str(v or "").strip()
    if v.startswith("$"):
        v = str(params.get(v[1:].strip("{}"), ""))
    try:
        return float(v)
    except ValueError:
        return None   # an expression: not worked out here


def _time_alone(trigger, params) -> list:
    """The times (s) at which ``trigger`` fires on simulation time alone: each ConditionGroup
    (its conditions ANDed; the groups ORed) of one SimulationTimeCondition, plus its delay."""
    out = []
    for group in trigger.iterfind("ConditionGroup"):
        conds = group.findall("Condition")
        if len(conds) != 1:
            continue
        stc = conds[0].find("ByValueCondition/SimulationTimeCondition")
        if stc is None or stc.get("rule") not in TIME_RULES:
            continue
        t, delay = _seconds(stc.get("value"), params), _seconds(conds[0].get("delay") or 0,
                                                                params)
        if t is not None:
            out.append(t + (delay or 0))
    return out


def time_limit(root):
    """The simulation time (s) by which a scenario ends itself, or None: the earliest of its
    Storyboard's StopTrigger and the StartTrigger of any Event that exits
    (``CustomCommandAction type="exitSuccess|exitFailure"``), on simulation time alone.
    haruna_down's is 600 s (roadmap 077, G53)."""
    params = _parameters(root)
    times = []
    stop = root.find("Storyboard/StopTrigger")
    if stop is not None:
        times += _time_alone(stop, params)
    for ev in root.iter("Event"):
        if any(str(c.get("type") or "").startswith("exit")
               for c in ev.iterfind("Action/UserDefinedAction/CustomCommandAction")):
            st = ev.find("StartTrigger")
            if st is not None:
                times += _time_alone(st, params)
    return min(times) if times else None


def read_scenario(path: Path) -> Scenario:
    """A scenario's map and entities; raises ValueError naming what does not parse."""
    path = Path(path)
    if path.suffix in (".yaml", ".yml"):
        try:
            data = yaml.safe_load(path.read_text())
        except yaml.YAMLError as e:
            raise ValueError(f"not valid YAML: {e}") from None
        if not isinstance(data, dict) or "OpenSCENARIO" not in data:
            raise ValueError("no OpenSCENARIO: at the top")
        root = _element("OpenSCENARIO", data["OpenSCENARIO"])
        variants = _modifier_variants(data.get("ScenarioModifiers"))
    else:
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError as e:
            raise ValueError(f"not valid XML: {e}") from None
        if root.tag != "OpenSCENARIO":
            raise ValueError(f"the root element is <{root.tag}>, not <OpenSCENARIO>")
        variants = _distribution_variants(root)
    sc = Scenario(path, variants=variants)
    sc.vehicle_catalogs = [d.get("path") for vc in root.iter("VehicleCatalog")
                           for d in vc.iter("Directory") if d.get("path")]
    sf = root.find("ParameterValueDistribution/ScenarioFile")
    if sf is not None:
        sc.distribution_of = sf.get("filepath")
        target = Path(sc.distribution_of or "")
        target = target if target.is_absolute() else path.parent / target
        if "$(" not in str(sc.distribution_of) and target.is_file() and target != path:
            try:   # each variant is the scenario file's run, with its limit
                sc.time_limit = read_scenario(target).time_limit
            except (ValueError, OSError):
                pass
        return sc
    sc.time_limit = time_limit(root)
    sc.parameters = {k: v for k, v in _parameters(root).items() if k and v is not None}
    lf = root.find("RoadNetwork/LogicFile")
    sc.logic_file = lf.get("filepath") if lf is not None else None
    for obj in root.iterfind("Entities/ScenarioObject"):
        ent = Entity(obj.get("name") or "")
        ctl = obj.find("ObjectController/Controller")
        if ctl is not None:
            ent.controller = ctl.get("name") or ""
            for prop in ctl.iterfind("Properties/Property"):
                ent.properties[prop.get("name")] = prop.get("value")
        ref = obj.find("CatalogReference")
        if ref is not None:
            ent.catalog_entry = ref.get("entryName")
        veh = obj.find("Vehicle")
        if veh is not None:
            ent.geometry = vehicle_geometry(veh)
        for tag, kind in (("Vehicle", "vehicle"), ("Pedestrian", "pedestrian"),
                          ("MiscObject", "misc_object")):
            if obj.find(tag) is not None:
                ent.kind = kind
        sc.entities.append(ent)
    return sc


GEOMETRY_TOLERANCE = 0.02   # m: the bridge refuses an ego further than this from its body


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None  # a $parameter: SSv2 fills it in, nothing to compare here


def vehicle_geometry(veh) -> dict:
    """A <Vehicle>'s numeric geometry: axle positions, track, wheel diameter, box."""
    g = {}
    for axle, key in (("FrontAxle", "front"), ("RearAxle", "rear")):
        a = veh.find(f"Axles/{axle}")
        if a is None:
            continue
        for attr, name in (("positionX", "x"), ("trackWidth", "track"),
                           ("wheelDiameter", "wheel_diameter")):
            v = _num(a.get(attr))
            if v is not None:
                g[f"{key}_{name}"] = v
    d = veh.find("BoundingBox/Dimensions")
    if d is not None:
        for attr in ("length", "width", "height"):
            v = _num(d.get(attr))
            if v is not None:
                g[attr] = v
    return g


def catalog_geometry(entry: str, catalog: Path = None):
    """The vehicle catalog's geometry for ``entry`` (sim_vehicle_spec's catalogs/vehicles.xosc),
    or None when the catalog or the entry is not there."""
    if catalog is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            catalog = Path(get_package_share_directory("sim_vehicle_spec")) / "catalogs" / \
                "vehicles.xosc"
        except Exception:  # noqa: BLE001 (not installed: nothing to check against)
            return None
    try:
        root = ET.parse(catalog).getroot()
    except (OSError, ET.ParseError):
        return None
    for veh in root.iter("Vehicle"):
        if veh.get("name") == entry:
            return vehicle_geometry(veh)
    return None


def geometry_problems(declared: dict, catalog: dict) -> list:
    """``name declared x, catalog y`` for every shared value further apart than the
    tolerance."""
    return [f"{k} {declared[k]:g}, the catalog's {catalog[k]:g}" for k in sorted(declared)
            if k in catalog and abs(declared[k] - catalog[k]) > GEOMETRY_TOLERANCE]


def _is_scenario_file(p: Path) -> bool:
    if p.suffix == ".xosc":
        return True
    if p.suffix in (".yaml", ".yml"):  # a TIER IV YAML scenario, not a pose or goal file
        try:
            head = p.read_text(errors="replace")
        except OSError:
            return False
        return re.search(r"^OpenSCENARIO:", head, re.M) is not None
    return False


def _scenarios_in(d: Path):
    return sorted(p for p in d.rglob("*") if p.is_file() and _is_scenario_file(p))


# --- the checks: ---------------------------------------------------------------------------

def _text(path: Path) -> str:
    try:
        return Path(path).read_text()
    except (OSError, UnicodeDecodeError):
        return ""


def _rel(project: Path, p: Path) -> str:
    try:
        return Path(p).resolve().relative_to(project.resolve()).as_posix()
    except ValueError:
        return str(p)


def check_schema(settings: dict) -> list:
    pf = config.PROJECT_FILE
    out = []
    for k in settings:
        if k not in TOP_KEYS:
            out.append(Finding(pf, f"unknown key {k}", f"use only {', '.join(TOP_KEYS)}"))
    for k in REQUIRED:
        if k not in settings:
            out.append(Finding(pf, f"{k}: is required", "see `scensim project new`"))
    if "purpose" in settings and settings["purpose"] not in PURPOSES:
        out.append(Finding(pf, f"purpose {settings['purpose']}: evaluation (the default) or debug",
                           "purpose: debug, for a testbench whose pilots may drive on the truth"))
    default = settings.get("default")
    if "default" in settings and (not isinstance(default, str) or not default or "/" in default):
        out.append(Finding(pf, "default: is not a suite's name", "default: <suite> "
                           "(suites/<suite>.yaml), the suite `scensim run <testbench>` runs"))
    sim = settings.get("simulator")
    if "simulator" in settings and (not isinstance(sim, str) or not sim):
        out.append(Finding(pf, "simulator: is not a name", "carla, isaac or a simulator package"))
    pilots = settings.get("pilots")
    if pilots is not None and not isinstance(pilots, dict):
        out.append(Finding(pf, "pilots: is not a mapping", "pilots: {ego: {kind: autoware}}"))
        pilots = {}
    for name, p in (pilots or {}).items():
        out += _check_pilot(str(name), p, sim if isinstance(sim, str) else "")
    vehicles = settings.get("vehicles")
    if vehicles is not None and (not isinstance(vehicles, list)
                                 or not all(isinstance(v, str) for v in vehicles)):
        out.append(Finding(pf, "vehicles: is not a list of spec files",
                           "vehicles: [vehicles/my_car.yaml]"))
    carla_block = settings.get("carla")
    if carla_block is not None:
        # how the stack starts CARLA: quality and args (077 item 54; scensim.simulator)
        from scensim import simulator as simmod
        if sim not in (None, "carla"):
            out.append(Finding(pf, f"carla: is for simulator carla (this testbench's is {sim})",
                               "take carla: out"))
        for k in (carla_block if isinstance(carla_block, dict) else {}):
            if k not in simmod.LAUNCH_KEYS:
                out.append(Finding(pf, f"carla.{k}: unknown key (the testbench's carla block "
                                   f"holds {', '.join(simmod.LAUNCH_KEYS)}; root, port, start "
                                   "and ready_timeout are host settings)",
                                   "move it to ~/.config/scensim/host.yaml or .scensim/local.yaml"))
        for msg in simmod.launch_problems(carla_block):
            out.append(Finding(pf, msg, "carla: {quality: epic|low, args: [<CARLA argument>]}"))
    maps = settings.get("maps")
    if maps is not None and (not isinstance(maps, list) or not maps
                             or not all(isinstance(m, str) and m for m in maps)):
        out.append(Finding(pf, "maps: is not a list of map names",
                           "maps: [Town01, Town05] (each under assets/maps/)"))
    for where, msg in groundmod.problems(None, settings.get("ground")):
        out.append(Finding(pf, f"{where}: {msg}", "ground: {Town01: {surfaces: ground/t.yaml}}"))
    for where, msg in judgesmod.problems(settings.get("judges")):
        out.append(Finding(pf, f"{where}: {msg}",
                           "judges: [{name: comfort, run: [python3, -m, my_judges.comfort]}]"))
    for where, msg in attachmentsmod.problems(settings.get("attachments"),
                                              sim if isinstance(sim, str) else None):
        out.append(Finding(pf, f"{where}: {msg}",
                           "attachments: [{name: netsim, run: [python3, -m, my_v2x.mobility]}]"))
    out += _check_logging(pf, "logging", settings.get("logging"), stack=True)
    from scensim import truth as truthmod  # loads the gap trace reader only when called
    for where, msg in truthmod.problems(settings):
        out.append(Finding(pf, f"{where}: {msg}", "clock: {mode: paced, max_lag_s: 0.05}"))
    for where, msg in worldmod.problems(settings, sim if isinstance(sim, str) else ""):
        out.append(Finding(pf, f"{where}: {msg}"))
    for where, msg in ssv2mod.problems(settings.get("ssv2")):
        out.append(Finding(pf, f"{where}: {msg}", "ssv2: {global_timeout: 600, frame_rate: 20}"))
    return out


def aeb_truth_debug(spec, project) -> bool:
    """A simple pilot whose config file (args.config) runs aeb_ttc on the truth stream (092 E1b
    row 2): a debug pilot, the only one the scenario domain is given to."""
    if (spec or {}).get("kind") != "simple":
        return False
    cfg = (spec.get("args") or {}).get("config") or ""
    if not cfg:
        return False
    path = Path(cfg)
    if not path.is_absolute() and project is not None:
        path = Path(project) / path
    try:
        doc = yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return False
    return isinstance(doc, dict) and (doc.get("aeb_ttc") or {}).get("source") == "truth_debug"


def _simple_config(spec, project):
    """A simple pilot's config file (args.config), read; {} when there is none."""
    cfg = ((spec or {}).get("args") or {}).get("config") or ""
    if not cfg:
        return {}
    path = Path(cfg)
    if not path.is_absolute() and project is not None:
        path = Path(project) / path
    try:
        doc = yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}
    return doc if isinstance(doc, dict) else {}


def pose_source(spec, project) -> str:
    """Issue 202: a simple pilot's pose source, its args' pose_source over its config file's;
    None for other kinds."""
    if (spec or {}).get("kind") != "simple":
        return None
    given = ((spec.get("args") or {}).get("pose_source")
             or _simple_config(spec, project).get("pose_source") or "sensors")
    return str(given)


def pose_truth_debug(spec, project) -> bool:
    """Issue 202: a simple pilot that drives on the car's true pose (a debug pilot)."""
    return pose_source(spec, project) == "truth_debug"


def debug_purpose(project) -> bool:
    """The testbench says `purpose: debug` (issue 202)."""
    try:
        return config.project_settings(project).get("purpose") == "debug"
    except config.ConfigError:
        return False


POSE_TRUTH_TAIL = (" (a debug pilot); a run refuses it unless the testbench says purpose: "
                   "debug (issue 202)")
POSE_TRUTH_REFUSAL = "pose_source truth_debug drives on the car's true pose" + POSE_TRUTH_TAIL


# Issue 229 (the user's ruling): what a kind reads whatever its spec says. carla_basic is
# CARLA's BasicAgent on the simulator's own state of the car and of the actors around it.
KIND_INPUTS = {"carla_basic": ("ground_truth",)}


def pilot_inputs(spec) -> list:
    """A pilot's inputs: its spec's `inputs`, then what its kind reads (KIND_INPUTS)."""
    spec = spec or {}
    declared = list(spec.get("inputs") or [])
    return declared + [i for i in KIND_INPUTS.get(spec.get("kind"), ()) if i not in declared]


def truth_reason(spec, project):
    """Issue 202: how a pilot would get the car's true pose (a simple pilot's pose_source
    truth_debug; any pilot's inputs [ground_truth], 133's ruling (c); a kind that reads the
    truth, issue 229), or None."""
    if pose_truth_debug(spec, project):
        return "pose_source truth_debug drives on the car's true pose"
    if (spec or {}).get("kind") == "carla_basic":
        return ("kind carla_basic drives on CARLA's true state of the car (its inputs are "
                "[ground_truth], issue 229)")
    if "ground_truth" in pilot_inputs(spec):
        return "inputs [ground_truth] gives the pilot the car's true pose"
    return None


def pilot_truth(spec, project) -> bool:
    """Issue 202: the pilot gets the car's true pose (truth_reason)."""
    return truth_reason(spec, project) is not None


def pose_truth_findings(settings: dict, project: Path) -> list:
    """Issue 202: a simple pilot on the true pose is refused outside a purpose: debug testbench
    (default-deny), and a note inside one."""
    out = []
    debug = (settings or {}).get("purpose") == "debug"
    for name, p in ((settings or {}).get("pilots") or {}).items():
        source = pose_source(p, project) if isinstance(p, dict) else None
        if source not in (None, "sensors", "truth_debug"):
            out.append(Finding(config.PROJECT_FILE, f"pilots.{name}: pose_source {source}: "
                               "sensors or truth_debug", "pose_source: sensors (the default)"))
        elif isinstance(p, dict) and truth_reason(p, project):
            why = truth_reason(p, project)
            if debug:
                out.append(Finding(config.PROJECT_FILE, (
                    f"pilots.{name}: {why}: a debug pilot, its runs marked debug, never an "
                    f"evaluation"), "the car's own sensors for an evaluation", note=True))
            else:
                out.append(Finding(config.PROJECT_FILE, f"pilots.{name}: {why}{POSE_TRUTH_TAIL}",
                                   "the car's own sensors (a simple pilot's default), or "
                                   "purpose: debug"))
    return out


def truth_debug_notes(settings: dict, project: Path) -> list:
    """092 E1b row 2: a note (not refused) per simple pilot whose aeb_ttc reads truth_debug."""
    out = []
    for name, p in ((settings or {}).get("pilots") or {}).items():
        if isinstance(p, dict) and aeb_truth_debug(p, project):
            out.append(Finding(config.PROJECT_FILE, (
                f"pilots.{name}: aeb_ttc truth_debug is a debug pilot (the walker's true box, "
                f"not perception): its runs are marked debug, never an evaluation, and a suite "
                f"refuses it"), "source: lidar for an evaluation", note=True))
    return out


def container_problems(settings, project, launcher) -> list:
    """A pilot's play_launch config (roadmap 096 B): in the testbench, present, setting nothing
    scensim owns; and neither container key under the ros2 launcher (both are play_launch's)."""
    pf = config.PROJECT_FILE
    out = []
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    try:
        resolved = toolsmod.launcher(launcher)[0]
    except Exception:   # noqa: BLE001  (toolsmod.findings names a bad launcher)
        resolved = None
    for name, p in pilots.items():
        if not isinstance(p, dict) or p.get("kind") == "carla_basic":
            continue
        where = f"pilots.{name}"
        set_keys = [k for k in ("container_mode", "play_launch_config") if p.get(k) is not None]
        if set_keys and resolved == "ros2":
            out += on_host([Finding(pf, f"{where}: {', '.join(set_keys)} under launcher: ros2, "
                                    "which has no containers' modes or runtime config "
                                    "(play_launch's)", "remove it, or launcher: play_launch")])
        cfg = p.get("play_launch_config")
        if cfg is None:
            continue
        path = (project / str(cfg)).resolve()
        if not path.is_relative_to(project.resolve()):
            out.append(Finding(pf, f"{where}: play_launch_config {cfg} is outside the testbench",
                               "put the file in the testbench directory"))
        elif not path.is_file():
            out.append(Finding(pf, f"{where}: play_launch_config {cfg}: no such file"))
        else:
            for why in launchermod.config_problems(path):
                out.append(Finding(pf, f"{where}: play_launch_config {cfg} {why}",
                                   "remove it from the file"))
    return out


def _external_problems(pf, where, p) -> list:
    """An autoware pilot's `external:` parts and `describe:` command (roadmap 096 C)."""
    out = []
    ext, d = p.get("external"), p.get("describe")
    if ext is not None:
        if not isinstance(ext, list) or not ext:
            out.append(Finding(pf, f"{where}: external: is a list of the parts the stack does "
                               f"not start", "external: [driver] or [vehicle_side, driver]"))
        else:
            bad = [x for x in ext if x not in EXTERNAL_PARTS]
            if bad:
                out.append(Finding(pf, f"{where}: external part {bad[0]} is not one of "
                                   f"{', '.join(EXTERNAL_PARTS)}"))
            elif "driver" not in ext:
                out.append(Finding(pf, f"{where}: external: [vehicle_side] would have the stack "
                                   f"start Autoware against a vehicle side it does not run",
                                   "external: [vehicle_side, driver]; or [driver] alone"))
    if d is not None:
        if ext is None:
            out.append(Finding(pf, f"{where}: describe: says what an outside part ran; this "
                               f"pilot has no external: parts", "remove describe:, or add "
                               "external: [driver]"))
        elif not isinstance(d, list) or not d or not all(isinstance(x, str) and x for x in d):
            out.append(Finding(pf, f"{where}: describe: is an argument list",
                               "describe: [ssh, orin, describe-ego]"))
    return out


def _lockstep_problems(where, p, kind, sim) -> list:
    """``lockstep`` (scensim #201): the simple pilot on CARLA, its logs in the run's directory.
    The world server's tick and gate settings are checked with the project (lockstep_world)."""
    pf = config.PROJECT_FILE
    on = p.get("lockstep")
    if on is None or on is False:
        return []
    if not isinstance(on, bool):
        return [Finding(pf, f"{where}: lockstep {on!r} is not true or false")]
    out = []
    if kind != "simple":
        out.append(Finding(pf, f"{where}: lockstep on kind {kind}: only the simple pilot "
                           "answers each frame on its inputs (Autoware's control has no frame "
                           "trigger)", "lockstep: false, or kind: simple", refused=True))
    if sim and sim != "carla":
        out.append(Finding(pf, f"{where}: lockstep runs on CARLA only, the simulator is {sim}"
                           " (no tick gate there)", "lockstep: false", refused=True))
    if p.get("lifetime", "stack") != "run":
        out.append(Finding(pf, f"{where}: lockstep needs lifetime: run (its per-frame logs go "
                           "to the run's directory)", "lifetime: run", refused=True))
    return out


def lockstep_world(settings: dict, project) -> list:
    """A pilot in lockstep against the CARLA world server's settings: one tick per SSv2 step
    (the gate waits once per step) and the waits in order (scensim.lockstep)."""
    from . import lockstep as lockstepmod
    pf = config.PROJECT_FILE
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    on = [n for n, p in pilots.items() if isinstance(p, dict) and p.get("lockstep") is True]
    if not on or settings.get("simulator") != "carla":
        return []
    world = settings.get("world") if isinstance(settings.get("world"), dict) else {}
    ws = lockstepmod.world_settings(project, world)
    frame_rate = float(ssv2mod.merge(ssv2mod.DEFAULTS, settings.get("ssv2")
                                     if isinstance(settings.get("ssv2"), dict) else {})
                       ["frame_rate"])
    out = []
    for name in on:
        where = f"pilots.{name}"
        ticks = lockstepmod.ticks_per_step(frame_rate, ws)
        if ticks != 1:
            out.append(Finding(pf, f"{where}: lockstep needs one CARLA tick per SSv2 step, not "
                               f"{ticks} ({frame_rate:g} Hz frames, carla_tick_seconds "
                               f"{ws['carla_tick_seconds']}, substeps {ws['substeps']:g}): "
                               "the gate waits once "
                               "per step, so a substep's tick would go ahead unanswered",
                               "carla_tick_seconds equal to 1 / ssv2.frame_rate", refused=True))
        why = lockstepmod.order_problem(ws)
        if why:
            out.append(Finding(pf, f"{where}: lockstep's waits are out of order: {why}",
                               "tick_gate_timeout_ms above "
                               f"{lockstepmod.ACB_CONTROL_WAIT_MS:g} in the world config",
                               refused=True))
    return out


def _check_pilot(name, p, sim) -> list:
    pf = config.PROJECT_FILE
    where = f"pilots.{name}"
    if not isinstance(p, dict):
        return [Finding(pf, f"{where}: is not a mapping", f"{name}: {{kind: autoware}}")]
    kind = p.get("kind")
    if kind is None:
        return [Finding(pf, f"{where}: kind: is required", f"one of {', '.join(KINDS)}")]
    if kind in LATER_KINDS:
        return [Finding(pf, f"{where}: kind {kind} is not available yet",
                        f"one of {', '.join(KINDS)}")]
    if kind not in KINDS:
        return [Finding(pf, f"{where}: unknown kind {kind}", f"one of {', '.join(KINDS)}")]
    out = []
    allowed = COMMON_PILOT_KEYS + KIND_KEYS.get(kind, ())
    for k in p:
        if k not in allowed:
            out.append(Finding(pf, f"{where}: unknown key {k} for kind {kind}",
                               f"use only {', '.join(allowed)}"))
    req = KIND_REQUIRED.get(kind)
    if req and not p.get(req):
        out.append(Finding(pf, f"{where}: kind {kind} needs {req}:"))
    if kind == "command" and p.get("run") is not None and (
            not isinstance(p["run"], list) or not p["run"]):
        out.append(Finding(pf, f"{where}: run: is not an argument list",
                           "run: [python3, -m, my_pilot]"))
    for k in ("container_mode", "play_launch_config"):
        if kind == "carla_basic" and p.get(k) is not None:
            out.append(Finding(pf, f"{where}: {k} on kind carla_basic, which has no containers",
                               f"remove {k}"))
    mode = p.get("container_mode")
    if mode is not None and kind != "carla_basic" and mode not in launchermod.CONTAINER_MODES:
        out.append(Finding(pf, f"{where}: container_mode {mode} is not "
                           f"{' or '.join(launchermod.CONTAINER_MODES)}"))
    if kind in CARLA_ONLY and sim and sim != "carla":
        out.append(Finding(pf, f"{where}: kind {kind} runs on CARLA only, the simulator is"
                           f" {sim}", "another kind (autoware, simple, launch, command)"))
    if p.get("lifetime") is not None and p["lifetime"] not in LIFETIMES:
        out.append(Finding(pf, f"{where}: lifetime {p['lifetime']} is not stack or run"))
    inputs = p.get("inputs")
    if inputs is not None:
        bad = [i for i in (inputs if isinstance(inputs, list) else [inputs]) if i not in INPUTS]
        if bad or not isinstance(inputs, list):
            out.append(Finding(pf, f"{where}: inputs {bad or inputs} not among"
                               f" {', '.join(INPUTS)}"))
    if kind == "autoware":
        out += _external_problems(pf, where, p)
    if kind == "autoware" and p.get("autoware_profile") not in (None,) + AUTOWARE_PROFILES:
        out.append(Finding(pf, f"{where}: autoware_profile {p['autoware_profile']} is not "
                           f"{' or '.join(AUTOWARE_PROFILES)}",
                           "autoware_profile: stock (your Autoware as it is) or scensim "
                           "(autoware_sim_profile's tuning)"))
    if p.get("args") is not None and not isinstance(p["args"], dict):
        out.append(Finding(pf, f"{where}: args: is not a mapping", "args: {name: value}"))
    for k, what, fix in retired_arg_problems(p.get("args")):
        out.append(Finding(pf, f"{where}.args.{k}: {what}", fix))
    for k in stock_profile_arg_problems(p, p.get("args")):
        out.append(Finding(pf, f"{where}.args.{k}: {SCENSIM_PROFILE_ARG_STOCK[0]}",
                           SCENSIM_PROFILE_ARG_STOCK[1]))
    dl = p.get("direct_localization")
    if dl is not None and not isinstance(dl, bool):
        out.append(Finding(pf, f"{where}: direct_localization {dl!r} is not true or false"))
    elif dl and kind == "autoware" and p.get("autoware_profile", "stock") != "scensim":
        out.append(Finding(pf, f"{where}: {DIRECT_LOCALIZATION_STOCK[0]}",
                           DIRECT_LOCALIZATION_STOCK[1]))
    if p.get("vehicle") is not None and not isinstance(p["vehicle"], str):
        out.append(Finding(pf, f"{where}: vehicle: is not a catalog name"))
    out += _lockstep_problems(where, p, kind, sim)
    out += _middleware_problems(where, p, sim)
    if kind in overlaysmod.KINDS:
        out += overlaysmod.schema_problems(name, p)
    out += componentmod.schema_problems(name, p, sim if isinstance(sim, str) else "")
    return out


def _middleware_problems(where, p, sim) -> list:
    """A pilot's ``rmw:`` and ``domain:`` (roadmap 096 A): what stays refused."""
    pf = config.PROJECT_FILE
    out = []
    rmw = p.get("rmw", "cyclone")
    if rmw not in RMWS:
        out.append(Finding(pf, f"{where}: rmw {rmw} is not cyclone or zenoh",
                           "rmw: cyclone (the stack's, the default) or rmw: zenoh"))
    elif rmw == "zenoh" and sim == "isaac":
        out.append(Finding(pf, f"{where}: rmw zenoh on Isaac: its rig publishes the ego's car "
                           "on the stack's Cyclone profile, which a zenoh pilot would not see "
                           "(issue 252)", "rmw: cyclone on Isaac"))
    d = p.get("domain")
    if d is not None:
        if isinstance(d, bool) or not isinstance(d, int) or not 0 <= d <= MAX_ROS_DOMAIN:
            out.append(Finding(pf, f"{where}: domain {d!r} is not a ROS domain (an integer, "
                               f"0 to {MAX_ROS_DOMAIN})"))
        elif rmw != "zenoh" and d > MAX_CYCLONE_DOMAIN:
            out.append(Finding(pf, f"{where}: domain {d} on Cyclone: at most "
                               f"{MAX_CYCLONE_DOMAIN} (the stack's profile puts higher domains' "
                               "ports past 65535)", "a domain outside every seat's, at most 57"))
    args = p.get("args") if isinstance(p.get("args"), dict) else {}
    for k in MIDDLEWARE_ARGS:
        if k in args:
            out.append(Finding(pf, f"{where}.args.{k}: a pilot's middleware is its rmw: and "
                               "domain:, not an argument", "remove it; set rmw: and domain: on "
                               "the pilot"))
    return out


def _check_logging(file, where, lg, stack=False) -> list:
    if lg is None:
        return []
    if not isinstance(lg, dict):
        return [Finding(file, f"{where}: is not a mapping")]
    out = []
    for k in lg:
        if k in STACK_LOGGING and not stack:
            out.append(Finding(file, f"{where}.{k}: {STACK_LOGGING[k]}", f"remove {k}:"))
        elif k in LOGGING_NOT_YET:
            out.append(Finding(file, f"{where}.{k}: {LOGGING_NOT_YET[k]}", f"remove {k}:"))
        elif k not in LOGGING_KEYS:
            out.append(Finding(file, f"{where}: unknown key {k}",
                               f"use only {', '.join(LOGGING_KEYS)}"))
    if lg.get("capture") is not None and lg["capture"] not in LEVELS:
        out.append(Finding(file, f"{where}.capture: {lg['capture']} is not a level",
                           f"one of {', '.join(LEVELS)}"))
    for key in ("gap_trace", "truth_topic"):
        if stack and lg.get(key) is not None and not isinstance(lg[key], bool):
            out.append(Finding(file, f"{where}.{key}: {lg[key]!r} is not true or false"))
    for msg in recordmod.topics_problems(lg.get("topics")):
        out.append(Finding(file, f"{where}.{msg}", "topics: [/localization/kinematic_state]"))
    for msg in budgetmod.problems(lg.get("budget")):
        out.append(Finding(file, f"{where}.budget: {msg}", "budget: {per_run: 2GB, total: 200GB}"))
    keep = lg.get("keep")
    if keep is not None:
        if not isinstance(keep, dict):
            out.append(Finding(file, f"{where}.keep: is not a mapping",
                               "keep: {passed: result, failed: full}"))
        else:
            for v, lvl in keep.items():
                if v not in VERDICTS:
                    out.append(Finding(file, f"{where}.keep: unknown verdict {v}",
                                       f"one of {', '.join(VERDICTS)}"))
                elif lvl not in LEVELS:
                    out.append(Finding(file, f"{where}.keep.{v}: {lvl} is not a level",
                                       f"one of {', '.join(LEVELS)}"))
    return out


def pilot_for(pilots: dict, entity: str):
    """The pilot key for an entity: its own name first, then the first matching pattern."""
    if entity in pilots:
        return entity
    for key in pilots:
        if fnmatch.fnmatchcase(entity, str(key)):
            return key
    return None


def suite_items(listed):
    """A suite's ``scenarios:`` as ``([(path, ssv2 settings)], problems)``: each item a path,
    or a mapping ``{path: <file or directory>, ssv2: {...}}`` (run settings for its runs)."""
    if listed is None:
        return [], []
    if isinstance(listed, str):
        listed = [listed]
    if not isinstance(listed, list):
        return [], ["scenarios: is not a list"]
    out, bad = [], []
    for i, item in enumerate(listed):
        if isinstance(item, dict):
            unknown = [k for k in item if k not in SUITE_ITEM_KEYS]
            if unknown:
                bad.append(f"scenarios[{i}]: unknown key {unknown[0]} (use only "
                           f"{', '.join(SUITE_ITEM_KEYS)})")
            if not isinstance(item.get("path"), str) or not item["path"]:
                bad.append(f"scenarios[{i}]: path: is required (a file or a directory)")
                continue
            probs = ssv2mod.problems(item.get("ssv2"), f"scenarios[{i}].ssv2")
            bad += [f"{w}: {m}" for w, m in probs]
            out.append((item["path"], dict(item.get("ssv2") or {}) if not probs else {}))
        else:
            out.append((str(item), {}))
    return out, bad


def unmanaged_scenarios(project: Path, settings: dict) -> set:
    """The scenario files some layer runs with ``managed_ego: false`` (testbench.yaml's ``ssv2:``
    makes it every one); their ego needs no pilot."""
    base = ssv2mod.merge(settings.get("ssv2") if isinstance(settings.get("ssv2"), dict) else {})
    out = set()
    sdir = project / "scenarios"
    if not ssv2mod.managed(base) and sdir.is_dir():
        out |= {p.resolve() for p in _scenarios_in(sdir)}
    for suite in sorted((project / "suites").glob("*.y*ml")) if (project / "suites").is_dir() \
            else []:
        try:
            data = config.read_yaml(suite)
        except config.ConfigError:
            continue
        top = data.get("ssv2") if isinstance(data.get("ssv2"), dict) else {}
        items, _ = suite_items(data.get("scenarios"))
        for path, own in items:
            if ssv2mod.managed(ssv2mod.merge(base, top, own)):
                continue
            p = project / path
            if not p.exists() and (suite.parent / path).exists():
                p = suite.parent / path
            files = _scenarios_in(p) if p.is_dir() else [p] if p.is_file() else []
            out |= {f.resolve() for f in files}
    return out


def layout_problems(project: Path, settings: dict) -> list:
    """Each scenario binding a knob whose values name a prop layout (092 K9f-b) the run could
    not add: a layout no place has (or both have), one wrong for the scenario map's anchors, or
    a prop that is already a scenario entity; and a prop the layout places on a lane inside a
    reversed stretch of SSv2's spline (issue 174; a map whose lanelets do not load is said, as
    a host finding). One rule with the run (scensim.layouts, scensim.lane_positions)."""
    from scensim import anchors as anchorsmod, knobs as knobsmod, layouts as layoutsmod  # noqa: PLC0415
    world = settings.get("world") if isinstance(settings.get("world"), dict) else {}
    wknobs = world.get("knobs") if isinstance(world.get("knobs"), dict) else {}
    named = {k: sorted({str(m["layout"]) for m in ((d or {}).get("values") or {}).values()
                        if isinstance(m, dict) and m.get("layout")})
             for k, d in wknobs.items() if isinstance(d, dict)}
    if not any(named.values()):
        return []
    files, _ = collect_scenarios(project)
    out = []
    for f in files:
        if "scensim.knob." not in _text(Path(f)):
            continue
        try:
            bound = knobsmod.bound(Path(f), {})
            sc = read_scenario(f)
        except Exception:   # noqa: BLE001 -- check_scenario reports an unreadable scenario
            continue
        lf = sc.logic_file or ""
        map_name = lf[len(MAPS_PREFIX):].strip("/") if lf.startswith(MAPS_PREFIX) else None
        rel = _rel(project, f)
        for k in bound:
            for name in named.get(k) or []:
                try:
                    if not map_name:
                        raise layoutsmod.LayoutError("a layout needs the scenario's project map")
                    path = layoutsmod.find(project, map_name, name)
                    props = layoutsmod.place(layoutsmod.read(path),
                                             anchorsmod.for_map(project, map_name),
                                             where=f"layout {name}")
                    layoutsmod.inject(Path(f), props)
                except (layoutsmod.LayoutError, ValueError) as e:
                    out.append(Finding(rel, f"knob {k}: {e}", "fix the layout or the scenario",
                                       refused=True))
                    continue
                out += _layout_stretch_findings(project, rel, k, map_name, name, props)
    return out


def _layout_stretch_findings(project: Path, rel: str, knob, map_name, name, props) -> list:
    """Issue 174: a layout's lane props inside a reversed stretch of SSv2's spline, refused as a
    written-in LanePosition is (issue 166); a map that does not load, a host finding."""
    from scensim import lane_positions as lanepos   # noqa: PLC0415
    md = project / "assets" / "maps" / map_name
    if not md.is_dir() or not any("lanelet" in p for p in props):
        return []
    try:
        return [Finding(rel, f"knob {knob}: {msg}", "move s outside the stretch", refused=True)
                for msg in lanepos.placed_problems(md, name, props)]
    except lanepos.MapUnreadable as e:   # not checked: said, not refused
        return [Finding(rel, f"knob {knob}: layout {name}: {e}", f"run `{FETCH}` in the project",
                        host=True)]


def zone_problems(project: Path, settings: dict) -> list:
    """Each scenario binding a knob whose values set zones (092 K9f-a) the run could not set: a
    zone its surface map lacks, a class not in the table, a class on a soil zone, a field the
    scenario sets too. One rule with the run (scensim.zones.check); zones on CARLA are refused
    with the knob (knobs.simulator_problem)."""
    from scensim import knobs as knobsmod, zones as zonesmod  # noqa: PLC0415
    world = settings.get("world") if isinstance(settings.get("world"), dict) else {}
    wknobs = world.get("knobs") if isinstance(world.get("knobs"), dict) else {}
    valued = {k: {str(v): m["zones"] for v, m in ((d or {}).get("values") or {}).items()
                  if isinstance(m, dict) and isinstance(m.get("zones"), dict)}
              for k, d in wknobs.items() if isinstance(d, dict)}
    if not any(valued.values()) or settings.get("simulator") == "carla":
        return []
    files, _ = collect_scenarios(project)
    out = []
    for f in files:
        if "scensim.knob." not in _text(Path(f)):
            continue
        try:
            bound = knobsmod.bound(Path(f), {})
            sc = read_scenario(f)
        except Exception:   # noqa: BLE001 -- check_scenario reports an unreadable scenario
            continue
        lf = sc.logic_file or ""
        map_name = lf[len(MAPS_PREFIX):].strip("/") if lf.startswith(MAPS_PREFIX) else None
        rel = _rel(project, f)
        for k in bound:
            if not valued.get(k):
                continue
            try:
                if not map_name:
                    raise zonesmod.ZoneError("zones need the scenario's project map")
                facts = zonesmod.source_facts(Path(f))
                smap = zonesmod.read_map(zonesmod.find_map(project, map_name,
                                                           facts["surface_map"], settings))
                table = zonesmod.load_table(smap["table"] or zonesmod.default_table())
            except (zonesmod.ZoneError, ValueError) as e:
                out.append(Finding(rel, f"knob {k}: {e}", "fix the knob's zones or the "
                                   "scenario's surface map", refused=True))
                continue
            for v in sorted(valued[k]):
                for msg in zonesmod.check(k, v, valued[k][v], smap, table, facts["sets"]):
                    out.append(Finding(rel, msg, "fix the knob's zones or the scenario",
                                       refused=True))
    return out


def wet_look_problems(project: Path, settings: dict) -> list:
    """Each scenario that binds a knob whose weather: names the road's wet look (wetness,
    precipitation_deposits) and sets a RoadCondition: two writers, refused (086 C7 owns the
    look; knobs.wet_look_problem, which the run refuses by too)."""
    from scensim import knobs as knobsmod   # noqa: PLC0415
    world = settings.get("world") if isinstance(settings.get("world"), dict) else {}
    wknobs = world.get("knobs") if isinstance(world.get("knobs"), dict) else {}
    if not wknobs:
        return []
    files, _ = collect_scenarios(project)
    out = []
    for f in files:
        if "scensim.knob." not in _text(Path(f)) or "RoadCondition" not in _text(Path(f)):
            continue
        try:
            bound = knobsmod.bound(Path(f), {})
            road = knobsmod.has_road_condition(Path(f))
        except Exception:   # noqa: BLE001 -- check_scenario reports an unreadable scenario
            continue
        if not road:
            continue
        for k in bound:
            d = wknobs.get(k)
            why = knobsmod.wet_look_problem(k, (d or {}).get("values") if isinstance(d, dict)
                                            else None)
            if why:
                out.append(Finding(_rel(project, f), why, "drop the knob's wetness and "
                                   "precipitation_deposits, or the scenario's RoadCondition",
                                   refused=True))
    return out


def profile_problems(project: Path, settings: dict) -> list:
    """The Autoware profile's refusals (check_launch_args) of each ``autoware`` pilot's
    ``args``, and of a suite's ``pilot_args`` over them (scensim.profile)."""
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    out = []
    for key, p in pilots.items():
        if not isinstance(p, dict) or p.get("kind") != "autoware" or \
                not isinstance(p.get("args") or {}, dict):
            continue
        for msg in profilemod.arg_problems(p.get("args") or {}, project):
            out.append(Finding(config.PROJECT_FILE, f"pilots.{key}.args: {msg}",
                               "the Autoware profile refuses it at start (check_launch_args)"))
    sdir = project / "suites"
    for suite in sorted(sdir.glob("*.y*ml")) if sdir.is_dir() else []:
        try:
            data = config.read_yaml(suite)
        except config.ConfigError:
            continue
        pa = data.get("pilot_args")
        for entity, extra in (pa.items() if isinstance(pa, dict) else []):
            for k, what, fix in retired_arg_problems(extra):
                out.append(Finding(_rel(project, suite), f"pilot_args.{entity}.{k}: {what}", fix))
            key = pilot_for(pilots, str(entity))
            p = pilots.get(key) if key is not None else None
            for k in stock_profile_arg_problems(p, extra):
                out.append(Finding(_rel(project, suite),
                                   f"pilot_args.{entity}.{k}: {SCENSIM_PROFILE_ARG_STOCK[0]}",
                                   SCENSIM_PROFILE_ARG_STOCK[1]))
            if not isinstance(p, dict) or p.get("kind") != "autoware" or \
                    not isinstance(extra, dict):
                continue
            merged = {**(p.get("args") if isinstance(p.get("args"), dict) else {}), **extra}
            own = set(profilemod.arg_problems(p.get("args") or {}, project))
            for msg in profilemod.arg_problems(merged, project):
                if msg not in own:
                    out.append(Finding(_rel(project, suite), f"pilot_args.{entity}: {msg}",
                                       "the Autoware profile refuses it at start"
                                       " (check_launch_args)"))
    return out


def cases_problems(cases, parameters=None) -> list:
    """Every way a suite's ``cases:`` is wrong, as messages. ``cases`` is a list of parameter
    sets, each one mapping name -> value and each run as it is (a list, where ``parameters:``
    is a grid); a name may not be in both, and two cases may not be the same (roadmap 088
    step 3)."""
    if cases is None:
        return []
    if not isinstance(cases, list) or not cases:
        return ["cases: a list of parameter sets, each a mapping name -> value"]
    out, seen = [], []
    grid_names = set(parameters) if isinstance(parameters, dict) else set()
    for i, c in enumerate(cases):
        if not isinstance(c, dict) or not c:
            out.append(f"cases[{i}]: a mapping name -> value, not {c!r}")
            continue
        bad = [k for k, v in c.items() if isinstance(v, (list, dict))]
        if bad:
            out.append(f"cases[{i}]: {bad[0]}: one value per case (a list of values is "
                       "parameters:, the grid)")
        both = sorted(grid_names & set(c))
        if both:
            out.append(f"cases[{i}]: {both[0]} is in parameters: too; give it in one of them")
        if c in seen:
            out.append(f"cases[{i}]: the same as cases[{seen.index(c)}]")
        seen.append(c)
    return out


def collect_scenarios(project: Path):
    """``(scenario files, findings)``: scenarios/ and every suite's scenarios."""
    files, findings = [], []
    sd = project / "scenarios"
    if sd.is_dir():
        files += _scenarios_in(sd)
    sdir = project / "suites"
    for suite in sorted(sdir.glob("*.y*ml")) if sdir.is_dir() else []:
        rel = _rel(project, suite)
        try:
            data = config.read_yaml(suite)
        except config.ConfigError as e:
            findings.append(Finding(rel, str(e).split(": ", 1)[-1]))
            continue
        for k in data:
            if k not in SUITE_KEYS:
                findings.append(Finding(rel, f"unknown key {k}",
                                        f"use only {', '.join(SUITE_KEYS)}"))
        findings += _check_logging(rel, "logging", data.get("logging"))
        for msg in cases_problems(data.get("cases"), data.get("parameters")):
            findings.append(Finding(rel, msg, "cases: [{speed: 10, gap: 5}, {speed: 20, gap: 8}]"))
        for where, msg in ssv2mod.problems(data.get("ssv2")):
            findings.append(Finding(rel, f"{where}: {msg}"))
        items, bad = suite_items(data.get("scenarios"))
        findings += [Finding(rel, msg) for msg in bad]
        listed = [path for path, _ in items]
        if data.get("distribution"):
            listed = list(listed) + [data["distribution"]]
        for item in listed:
            if str(item).startswith("pkg://"):   # another package's (issue 054)
                try:
                    p = config.pkg_path(str(item))
                except config.ConfigError as e:
                    findings.append(Finding(rel, str(e).split(" (fix: ")[0],
                                            "build it, or source the workspace that installs it",
                                            host=True))
                    continue
            else:
                p = project / str(item)
                if not p.exists() and (suite.parent / str(item)).exists():
                    p = suite.parent / str(item)
            if p.is_dir():
                files += _scenarios_in(p)
            elif p.is_file():
                files.append(p)
            elif Path(str(item)).parts[:1] == ("assets",):
                # fetched with the testbench's assets, never part of the package (issue 056)
                findings.append(Finding(rel, f"scenario {item}: not fetched",
                                        "scensim assets fetch", host=True))
            else:
                findings.append(Finding(rel, f"scenario {item}: no such file or directory"))
    seen, out = set(), []
    for f in files:
        r = f.resolve()
        if r not in seen:
            seen.add(r)
            out.append(f)
    return out, findings


def _map_fix(name, settings):
    for e in settings.get("assets") or []:
        if isinstance(e, dict) and name in (e.get("take") or []):
            return f"{FETCH}"
    return (f"add it to assets: (e.g. - dataset: carla-town-autoware-maps, take: [{name}]),"
            f" then {FETCH}")


# The installed vehicle catalog, named directly: one body (the cars' default, CARLA 0.9.16's)
# whatever simulator runs it (roadmap 083)
INSTALLED_CATALOG = "$(find-pkg-share sim_vehicle_spec)/catalogs"
VEHICLES_CATALOG = "$(env SCENSIM_VEHICLES)"


def _is_zero(value: str) -> bool:
    """Whether a scenario value is written as 0 (a $parameter may be anything)."""
    try:
        return float(value) == 0.0
    except ValueError:
        return False


PARAM_REF = re.compile(r"\{param:([^{}]*)\}")


def _param_refs(value) -> list:
    """The names of every ``{param:<name>}`` in a pilot's spec (strings, lists, dicts)."""
    if isinstance(value, dict):
        return [n for v in value.values() for n in _param_refs(v)]
    if isinstance(value, list):
        return [n for v in value for n in _param_refs(v)]
    return PARAM_REF.findall(value) if isinstance(value, str) else []


def pilot_param_problems(rel: str, sc: Scenario, key: str, entity: str, p: dict) -> list:
    """#385: a ``lifetime: run`` pilot's ``{param:x}`` that the scenario does not declare: a
    run without ``--param x=...`` is refused once the stack is up, so check refuses it first.
    A declared one takes the declaration's value when the run gives none. (A ``lifetime:
    stack`` pilot's is refused when the stack is planned.)"""
    if p.get("lifetime") != "run":
        return []
    out = []
    for name in dict.fromkeys(_param_refs(p)):
        if name not in sc.parameters:
            out.append(Finding(rel, f"pilots.{key} ({entity}): {{param:{name}}}, but the "
                               f"scenario declares no parameter {name}, so a run without "
                               f"--param {name}=... is refused",
                               f'<ParameterDeclaration name="{name}" parameterType="string" '
                               'value="<default>"/> in the scenario', refused=True))
    return out


def check_scenario(project: Path, sc: Scenario, settings: dict, managed: bool = True) -> list:
    """``managed``: False when the scenario runs with ``managed_ego: false`` (its ego needs
    no pilot)."""
    rel = _rel(project, sc.path)
    out = []
    if any(d.rstrip("/") == INSTALLED_CATALOG for d in sc.vehicle_catalogs):
        out.append(Finding(rel, f"its VehicleCatalog is {INSTALLED_CATALOG}, the cars on one "
                           "body (CARLA 0.9.16's): on CARLA 1.0 the scenario bridge refuses "
                           "the ego, whose body is not that catalog's",
                           f'<Directory path="{VEHICLES_CATALOG}" />, the catalog the stack '
                           "makes for the simulator it runs (and the testbench's own cars)"))
    if sc.distribution_of is not None:
        target = Path(sc.distribution_of)
        if not target.is_absolute():
            target = sc.path.parent / target
        if "$(" not in sc.distribution_of and not target.is_file():
            out.append(Finding(rel, f"ScenarioFile {sc.distribution_of}: no such file"))
        return out
    lf = sc.logic_file
    if not lf:
        out.append(Finding(rel, "no RoadNetwork/LogicFile",
                           f'<LogicFile filepath="{MAPS_PREFIX}<map>"/>'))
    elif not lf.startswith(MAPS_PREFIX):
        tail = re.sub(r"^\$\(env [A-Z_]+\)/", "", lf).rstrip("/").split("/")[-1]
        what = f"LogicFile {lf} does not name a project map"
        if lf.startswith(RETIRED_MAPS_PREFIX):
            # retired for projects (roadmap 076 step 10): the developers' map directory
            what += " (CARLA_MAPS is the developers' map directory, not the project's)"
        elif lf.startswith("$(env SWB_MAPS)/"):
            what += " (SWB_MAPS was renamed SCENSIM_MAPS with the project)"
        out.append(Finding(rel, what, f'filepath="{MAPS_PREFIX}{tail}"'))
    else:
        name = lf[len(MAPS_PREFIX):].strip("/")
        if not (project / "assets" / "maps" / name).is_dir():
            out.append(Finding(rel, f"map {name} is not fetched (assets/maps/{name})",
                               _map_fix(name, settings), refused=True, host=True))
    # issues 175 and 204: a model entity's initial speed, where the world server starts it
    # at rest
    if sc.path.suffix == ".xosc":
        out += [Finding(rel, msg, "remove the SpeedAction (a model entity starts at rest), "
                        "simulator: carla, or run the scenario in the batch", refused=True)
                for msg in attachmentsmod.initial_speed_problems(
                    sc.path, sc.entities, settings.get("simulator"))]
    # issue 166: a LanePosition written into the scenario inside a reversed stretch of SSv2's
    # spline (an entity placed there faces backward)
    if lf and lf.startswith(MAPS_PREFIX) and "LanePosition" in _text(sc.path):
        md = project / "assets" / "maps" / lf[len(MAPS_PREFIX):].strip("/")
        if md.is_dir() and sc.path.suffix == ".xosc":
            from scensim import lane_positions as lanepos   # noqa: PLC0415
            try:
                out += [Finding(rel, msg, "move s outside the stretch", refused=True)
                        for msg in lanepos.fixed_problems(sc.path, md)]
            except lanepos.MapUnreadable as e:   # not checked: said, not refused
                out.append(Finding(rel, str(e), f"run `{FETCH}` in the project", host=True))
    # roadmap 092 K9d: a scenario's anchor bindings against the world's anchors (its map's
    # resolved file and world.anchors), checked as far as they can be without a sample
    if lf and lf.startswith(MAPS_PREFIX) and "scensim.anchor." in _text(sc.path):
        out += _anchor_findings(project, rel, sc.path, lf[len(MAPS_PREFIX):].strip("/"))
    # roadmap 092 K9 (CS3): the pilot's map variant the scenario binds, against the world's
    if lf and lf.startswith(MAPS_PREFIX) and "scensim.pilot_map" in _text(sc.path):
        from scensim import pilot_maps as pilotmapsmod   # noqa: PLC0415
        w = settings.get("world") if isinstance(settings.get("world"), dict) else {}
        out += [Finding(rel, msg, f"declare it under world.{pilotmapsmod.KEY} in "
                        f"{config.PROJECT_FILE}, or bind a declared variant", refused=True)
                for msg in pilotmapsmod.scenario_problems(w.get(pilotmapsmod.KEY),
                                                          lf[len(MAPS_PREFIX):].strip("/"),
                                                          sc.path)]
    # roadmap 080: the scenario properties of the old name (swb.spec_hash, swb.zone.*, ...)
    # are not read by any part; each is named with its successor
    for old in sorted(set(re.findall(r'name="(swb\.[^"]+)"', _text(sc.path)))):
        out.append(Finding(rel, f"property {old} was renamed with the project",
                           f'name="scensim.{old[len("swb."):]}"', refused=True))
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    sim = settings.get("simulator")
    external = [e for e in sc.entities if e.external]
    for ent in external:
        key = pilot_for(pilots, ent.name)
        how = f"controller {ent.controller}" if ent.controller else "isEgo"
        if key is None and not managed and ent.ego:
            continue   # managed_ego: false, SSv2 hands its ego to nobody
        if key is None:
            out.append(Finding(rel, f"entity {ent.name} ({how}) has no pilot",
                               f"pilots: {{{ent.name}: {{kind: autoware}}}} in"
                               f" {config.PROJECT_FILE}"))
            continue
        p = pilots[key] if isinstance(pilots[key], dict) else {}
        out += pilot_param_problems(rel, sc, key, ent.name, p)
        if p.get("kind") == "none" and ent.controller.lower() == "autoware" and managed:
            # G34: SSv2's managed ego waits for a vehicle side, and kind none starts none
            out.append(Finding(rel, f"entity {ent.name} (controller {ent.controller}) is bound"
                               f" to pilot {key} of kind none, which starts no vehicle side;"
                               " SSv2's Autoware ego needs one",
                               f"pilots: {{{key}: {{kind: autoware}}}} in {config.PROJECT_FILE};"
                               " or, for a process of your own, the scenario's"
                               ' <Controller name="agent"> on that entity',
                               refused=True))
        speed = (attachmentsmod.init_speeds(sc.path) if sc.path.suffix == ".xosc"
                 else {}).get(ent.name)
        if p.get("kind") == "autoware" and speed is not None and not _is_zero(speed):
            # issue 204: Autoware cannot start moving (it localizes and engages at rest)
            out.append(Finding(rel, f"entity {ent.name}: Init speed {speed} for pilot {key}, "
                               "kind autoware: an Autoware ego starts at rest (it localizes "
                               "and is engaged standing; scensim issue 204)",
                               "remove the ego's Init SpeedAction (or write it as 0), or a "
                               "kind simple pilot", refused=True))
        car = p.get("vehicle")
        if car and ent.catalog_entry and car != ent.catalog_entry:
            out.append(Finding(rel, f"entity {ent.name} is a {ent.catalog_entry}, its pilot"
                               f" {key} drives a {car}",
                               "one car: change the scenario's CatalogReference or the"
                               " pilot's vehicle:"))
        if car and ent.geometry:
            cat = catalog_geometry(car)
            bad = geometry_problems(ent.geometry, cat) if cat else []
            if bad:
                out.append(Finding(rel, f"entity {ent.name} declares a car that is not the"
                                   f" catalog's {car}: " + "; ".join(bad),
                                   f"use the catalog's {car} (a CatalogReference), or its"
                                   " numbers; the bridge refuses an ego more than"
                                   f" {GEOMETRY_TOLERANCE * 100:g} cm off", refused=True))
    if sim == "isaac":
        # Isaac has no driver of its own (roadmap 077, G66): the world server refuses the
        # spawn, and SSv2 reports only "Spawn entity ... resulted in failure"
        for ent in sc.entities:
            if ent.controller.lower() == "simulator_autopilot":
                out.append(Finding(rel, f"entity {ent.name}: controller simulator_autopilot runs"
                                   " on CARLA only, the simulator is isaac (Isaac has no"
                                   " driver of its own)",
                                   "script the entity's motion (a route or trajectory), or"
                                   " simulator: carla", refused=True))
    if sim == "isaac" and len(external) > 1:
        out.append(Finding(rel, f"{len(external)} externally driven entities"
                           f" ({', '.join(e.name for e in external)}); Isaac drives one",
                           "one ego per scenario on Isaac, or simulator: carla"))
    return out


def _anchor_findings(project: Path, rel, path: Path, map_name: str) -> list:
    from scensim import anchors as anchorsmod   # noqa: PLC0415
    from scensim_sampler.anchors import AnchorError   # noqa: PLC0415
    try:
        anchors = anchorsmod.for_map(project, map_name)
    except AnchorError as e:
        return [Finding(rel, str(e), "fetch the map again (scensim assets fetch), or its "
                        "author resolves its anchors again", refused=True)]
    return [Finding(rel, msg, fix or "", refused=True)
            for msg, fix in anchorsmod.binding_problems(path, anchors)]


def own_car_problems(project: Path, settings: dict) -> list:
    """``vehicles:`` (roadmap 077, G5): names and bodies of their own; an autoware pilot of
    an own car needs the car's Autoware packages installed. On Isaac the stack makes the car's
    rig from its spec (roadmap 091 W5)."""
    pf = config.PROJECT_FILE
    out = [Finding(pf, m, refused=True) for m in vehiclesmod.problems(project, settings)]
    try:
        own = {n for n, _, _ in vehiclesmod.spec_names(project, settings)}
    except vehiclesmod.VehicleError:
        return out
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    for key, p in pilots.items():
        if not isinstance(p, dict) or p.get("vehicle") not in own:
            continue
        car = p["vehicle"]
        if p.get("kind") == "autoware" and not _package_installed(f"{car}_description"):
            out.append(Finding(pf, f"pilots.{key}: an autoware pilot of {car} needs Autoware's"
                               f" packages of the car ({car}_description, {car}_sensor_kit_*),"
                               " installed", "generate them from the spec (autoware_sim_vehicle"
                               "'s autoware_gen), build and source them; or another pilot kind",
                               refused=True))
    return out


def _package_installed(name: str) -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory(name)
        return True
    except Exception:  # noqa: BLE001 (not found, or no ROS environment)
        return False


def project_notes(path) -> list:
    """Warnings for the project at ``path`` that do not stop it (a host path in testbench.yaml;
    an Autoware the car's Autoware packages support but were not tested on; a knob ramp the
    world will trail by much)."""
    try:
        settings = config.project_settings(config.find_project(path))
    except config.ConfigError:
        return []
    return (overlaysmod.notes(settings) + autoware_side_notes(settings)
            + componentmod.notes(config.find_project(path), settings)
            + stagemod.notes(config.find_project(path))
            + profile_lag_notes(config.find_project(path), settings))


def profile_lag_notes(project: Path, settings: dict) -> list:
    """Each scenario's knob ramps (roadmap 092 K9) the world will trail by more than a quarter
    of their end value, at their declared defaults (knobs.lag_notes). A scenario that cannot be
    read, or whose profile does not evaluate, is check_scenario's to report."""
    from scensim import knobs as knobsmod   # noqa: PLC0415
    world_knobs = ((settings.get("world") or {}).get("knobs")
                   if isinstance(settings.get("world"), dict) else None) or {}
    if not any(knobsmod.is_profile_knob(d) for d in world_knobs.values()
               if isinstance(d, dict)):
        return []
    files, _ = collect_scenarios(project)
    out = []
    for f in files:
        if "scensim.knob." not in _text(Path(f)):
            continue
        try:
            profiles = knobsmod.bound_profiles(Path(f), {})
        except Exception:   # noqa: BLE001 -- check_scenario reports it
            continue
        if not profiles:
            continue
        speeds = {}
        lanes = {lane for coord, lane, _ in profiles.values() if coord != "time"}
        if lanes:
            try:
                sc = read_scenario(f)
                lf = sc.logic_file or ""
                if lf.startswith(MAPS_PREFIX):
                    from scensim import anchors as anchorsmod   # noqa: PLC0415
                    a = anchorsmod.for_map(project, lf[len(MAPS_PREFIX):].strip("/"))
                    for lane in lanes:
                        v = ((a.get(lane) or {}).get("speed_limit")
                             if isinstance(a, dict) else None)
                        if isinstance(v, (int, float)) and v > 0:
                            speeds[lane] = float(v)
            except Exception:   # noqa: BLE001 -- the anchor check reports it
                pass
        rel = _rel(project, f)
        out += [f"{rel}: {n}" for n in knobsmod.lag_notes(world_knobs, profiles, speeds)]
    return out


def autoware_side_problems(settings: dict, env=None, share=None) -> list:
    """Each autoware pilot whose car's Autoware packages are missing from the sourced
    workspaces, or whose sourced Autoware is outside a package's supported releases, refused by
    name (autoware_side)."""
    kw = {"env": env} if share is None else {"env": env, "share": share}
    problems, _ = autoware_side.assess(_pilots(settings), **kw)
    return [Finding(config.PROJECT_FILE, f"{where}: {what}", fix, refused=True, host=True)
            for where, what, fix in problems]


def not_applied_notes(project: Path, settings: dict) -> list:
    """What each own car's spec says that the testbench's simulator does not apply (roadmap
    091 W24: a body.contact on CARLA): notes, not problems. The stack names it again at its
    start, with the generated files' full list, and the run's provenance keeps it."""
    try:
        cars = vehiclesmod.spec_names(project, settings)
    except vehiclesmod.VehicleError:
        return []
    sim = settings.get("simulator")
    out = []
    for name, spec, _ in cars:
        missing = vehiclesmod.spec_not_applied(spec, sim)
        if missing:
            out.append(f"vehicles: {name}: {sim} does not apply its spec's "
                       f"{', '.join(missing)}; the car runs there without it")
    return out


def autoware_side_notes(settings: dict, env=None, share=None) -> list:
    kw = {"env": env} if share is None else {"env": env, "share": share}
    return autoware_side.assess(_pilots(settings), **kw)[1]


def _pilots(settings: dict) -> dict:
    return settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}


# what an autoware pilot's car needs from the simulation side: its description (the stock cars'
# come with scensim). Its Autoware packages, the vehicle and sensor kit launches, are checked
# by autoware_side_problems against the sourced Autoware
VEHICLE_PACKAGES = ("{car}_description",)


def _installed(pkg: str) -> bool:
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix(pkg)
        return True
    except Exception:  # noqa: BLE001 (not installed, or no ROS environment)
        return False


def vehicle_package_problems(settings: dict, installed=None) -> list:
    """Each ``autoware`` pilot's car whose packages the sourced chain lacks, refused by name
    (081 step 3): the pilot would fail at launch, minutes later, with only Autoware's
    "package not found"."""
    installed = installed or _installed
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    out = []
    for key, p in pilots.items():
        if not isinstance(p, dict) or p.get("kind") != "autoware":
            continue
        car = p.get("vehicle")
        if not isinstance(car, str) or not car:
            continue
        missing = [n.format(car=car) for n in VEHICLE_PACKAGES
                   if not installed(n.format(car=car))]
        if missing:
            out.append(Finding(config.PROJECT_FILE,
                               f"pilots.{key}: vehicle {car}: package "
                               f"{' and '.join(missing)} not installed",
                               "the stock cars' descriptions come with scensim: source its "
                               f"setup.bash; for a car of your own, build {car}_description in "
                               "your workspace", refused=True, host=True))
    return out


def check_project(path, scenarios: bool = True) -> list:
    """Every finding for the project at ``path`` (a directory or pkg://<package>).
    ``scenarios=False``: the project's own findings only, what a stack starts on; each
    scenario's (`check_scenario`) refuses the run that names it instead (`scenario_problems`,
    G66: one CARLA-only scenario in an Isaac project must not stop the others)."""
    try:
        project = config.find_project(path)
        settings = config.project_settings(project)
    except config.ConfigError as e:
        return [Finding(str(path or "."), str(e), refused=True)]
    out = check_schema(settings)
    out += truth_debug_notes(settings, project)
    out += lockstep_world(settings, project)
    out += pose_truth_findings(settings, project)
    try:
        launcher = config.host_settings(project).get("launcher")
    except config.ConfigError:
        launcher = "auto"
    out += on_host(toolsmod.findings(launcher))
    out += container_problems(settings, project, launcher)
    out += on_host(toolsmod.rmw_findings())
    out += on_host(toolsmod.zenoh_findings(settings))
    out += on_host(toolsmod.agent_findings(settings))
    out += on_host(assets.check(project, settings))
    out += on_host(assets.hub_findings(project, settings))
    out += vehicle_package_problems(settings)
    out += autoware_side_problems(settings)
    missing = False
    for v in settings.get("vehicles") or []:
        if isinstance(v, str) and not (project / v).is_file():
            out.append(Finding(config.PROJECT_FILE, f"vehicles: {v}: no such file"))
            missing = True
    if settings.get("vehicles") and not missing and isinstance(settings["vehicles"], list):
        out += own_car_problems(project, settings)
    if isinstance(settings.get("ground"), dict):
        for where, msg in groundmod.problems(project, settings["ground"]):
            f = str(msg).split(" ", 1)[0]
            if "is not a file" in msg and Path(f).parts[:1] == ("assets",):
                # fetched with the testbench's assets, never part of it (issue 055)
                out.append(Finding(config.PROJECT_FILE, f"{where}: {f} is not fetched",
                                   "scensim assets fetch", host=True))
            elif "is not a file" in msg or "is not installed" in msg:
                out.append(Finding(config.PROJECT_FILE, f"{where}: {msg}",
                                   host="is not installed" in msg))
    maps = settings.get("maps")
    for m in maps if isinstance(maps, list) else []:
        if isinstance(m, str) and m and not (project / "assets" / "maps" / m).is_dir():
            out.append(Finding(config.PROJECT_FILE, f"maps: {m} is not fetched (assets/maps/{m})",
                               _map_fix(m, settings), refused=True, host=True))
    sim = settings.get("simulator") if isinstance(settings.get("simulator"), str) else ""
    if sim == "carla":
        # a carla.root that is set but no CARLA install (an old path after a move or a cleanup):
        # refused by name here, not only when the stack comes to start CARLA from it (133)
        from scensim import simulator as simmod
        try:
            root = (config.host_settings(project).get("carla") or {}).get("root")
        except config.ConfigError:
            root = None
        if root and not simmod.layout(root):
            out.append(Finding("host settings", f"carla.root {root} is not a CARLA install "
                               f"(no {' or '.join(r[0] for r in simmod.LAYOUTS)})",
                               "set carla.root in ~/.config/scensim/host.yaml to this host's CARLA "
                               "(or remove it)", refused=True, host=True))
    if sim == "carla" and isinstance(maps, list):
        from scensim import simulator as simmod
        try:
            carla = config.host_settings(project).get("carla") or {}
        except config.ConfigError:
            carla = {}
        try:
            launch = simmod.launch_settings(settings.get("carla"), carla)
        except simmod.SimulatorRefused as e:
            launch = None
            if any(carla.get(k) is not None for k in simmod.LAUNCH_KEYS):
                out.append(Finding(".scensim/local.yaml", str(e), "the host's carla block: "
                                   "quality: epic|low, args: [<CARLA argument>]", refused=True,
                                   host=True))
        # Low across towns, on the CARLA this host starts (its carla.root's version)
        if launch and carla.get("root") and simmod.layout(carla["root"]) and \
                carla.get("start", "auto") != "external":
            problem = simmod.quality_problem(launch, simmod.root_version(carla["root"]), maps,
                                             simmod.town_alias())
            if problem:
                out.append(Finding(config.PROJECT_FILE, problem, "carla: {quality: epic}",
                                   refused=True, host=True))
        for m, town, dirs in simmod.town_problems(maps, carla):
            out.append(Finding(config.PROJECT_FILE, f"maps: {m}: this host's CARLA has no town "
                               f"{town} (no {town}.umap under {', '.join(map(str, dirs))})",
                               "install its CARLA map package, or name where this host's are: "
                               "carla: {map_packages: [<dir>]} in ~/.config/scensim/host.yaml",
                               refused=True, host=True))
    shape = set(worldmod.problems(settings, sim))
    for where, msg in worldmod.problems(settings, sim, project):
        if (where, msg) not in shape:   # the files (check_schema reported the rest)
            out.append(Finding(config.PROJECT_FILE, f"{where}: {msg}",
                               refused="not fetched" in msg, host="not fetched" in msg))
    out += profile_problems(project, settings)
    out += wet_look_problems(project, settings)
    out += layout_problems(project, settings)
    out += zone_problems(project, settings)
    try:
        host = config.host_settings(project)
    except config.ConfigError:
        host = {}
    out += on_host(overlaysmod.problems(project, settings, host))
    if sim == "isaac":
        out += on_host(isaacmod.findings(config.host_settings(project)))
        comp = componentmod.problems(project, settings, host)
        out += on_host(comp)
        if not any(f.refused for f in comp):
            out += on_host(componentmod.isaac_findings(project, settings, host))
        # 091 W16: each authored map's stage (units, axes, no vehicle prim, resolved)
        out += stagemod.map_findings(project, settings, host)
    files, found = collect_scenarios(project)
    out += found
    # a scenario still to be fetched is one (issue 056): its finding is the host's
    if not files and not any(f.host for f in found):
        out.append(Finding("scenarios/", "no scenario", "add one, e.g. scenarios/drive.xosc"))
    if scenarios:
        out += scenario_problems(project, files, settings)
    return out


def check_stack(path) -> list:
    """What a stack refuses to start on: the project's findings, without its scenarios' and
    without the notes."""
    from .findings import problems
    return problems(check_project(path, scenarios=False))


def scenario_problems(project: Path, files, settings: dict = None) -> list:
    """The findings of each scenario in ``files`` against the project (its pilots, its
    simulator, its maps): what refuses a run of it."""
    settings = config.project_settings(project) if settings is None else settings
    unmanaged = unmanaged_scenarios(project, settings)
    out = []
    for f in files:
        try:
            sc = read_scenario(f)
        except (ValueError, OSError) as e:
            out.append(Finding(_rel(project, f), str(e)))
            continue
        out += check_scenario(project, sc, settings, managed=Path(f).resolve() not in unmanaged)
    return out


# --- new: ----------------------------------------------------------------------------------

def templates() -> list:
    return sorted(p.name for p in TEMPLATES.iterdir() if p.is_dir()) if TEMPLATES.is_dir() else []


def new_project(dest: Path, template: str = DEFAULT_TEMPLATE) -> Path:
    src = TEMPLATES / template
    if not src.is_dir():
        raise config.ConfigError(f"no template {template} (fix: one of {', '.join(templates())})")
    dest = _empty_dest(dest)
    dest.mkdir(parents=True, exist_ok=True)
    name = dest.resolve().name
    for f in sorted(src.rglob("*")):
        if f.is_dir() or "__pycache__" in f.parts:
            continue
        rel = f.relative_to(src)
        out = dest / rel.parent / RENAMES.get(rel.name, rel.name)
        out.parent.mkdir(parents=True, exist_ok=True)
        if f.suffix in (".md", ".yaml"):
            out.write_text(f.read_text().replace("@PROJECT@", name))
        else:
            shutil.copyfile(f, out)
    return dest


def _empty_dest(dest: Path) -> Path:
    dest = Path(dest).expanduser()
    if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):
        raise config.ConfigError(f"{dest}: exists and is not empty (fix: a new directory)")
    return dest


def source_project(src, old_name=False) -> Path:
    """The project directory ``src`` names: a directory, or ``pkg://<package>[/<subdir>]``
    (an installed example: ``pkg://scensim_examples/projects/first_drive``). ``old_name``: a
    directory whose project file is still swb.yaml is one too (issue 061: a copy renames it)."""
    src = str(src)
    if src.startswith("pkg://"):
        return config.find_project(src)
    p = Path(src).expanduser()
    if old_name and is_old_project(p):
        return p.resolve()
    if not (p / config.PROJECT_FILE).is_file():
        raise config.ConfigError(f"{p}: no {config.PROJECT_FILE} (fix: a project directory,"
                                 " e.g. pkg://scensim_examples/projects/first_drive)")
    return p.resolve()


def is_old_project(d) -> bool:
    """A project of before roadmap 080: swb.yaml, no testbench.yaml."""
    d = Path(d).expanduser()
    return (d / config.OLD_PROJECT_FILE).is_file() and not (d / config.PROJECT_FILE).is_file()


# what roadmap 080 renamed inside a project, as check_project's refusals name it: (old, new,
# what it is); and 083's catalog, which a testbench must name instead of the installed one
OLD_NAMES = (
    ("$(env SWB_MAPS)", "$(env SCENSIM_MAPS)", "SWB_MAPS"),
    ('name="swb.', 'name="scensim.', "the swb.* scenario properties"),
    (f'path="{INSTALLED_CATALOG}/"', f'path="{VEHICLES_CATALOG}"', "the installed VehicleCatalog"),
    (f'path="{INSTALLED_CATALOG}"', f'path="{VEHICLES_CATALOG}"', "the installed VehicleCatalog"),
)
OLD_NAMED_FILES = (".xosc", ".yaml", ".yml", ".xml")


def rename_old(dest: Path) -> list:
    """In the copy ``dest`` of a project of before roadmap 080: swb.yaml made testbench.yaml,
    and each old name in its scenarios and settings made its successor (OLD_NAMES). One note
    per file and name, saying what was renamed."""
    dest = Path(dest)
    notes = []
    old = dest / config.OLD_PROJECT_FILE
    if old.is_file() and not (dest / config.PROJECT_FILE).exists():
        old.rename(dest / config.PROJECT_FILE)
        notes.append(f"{config.OLD_PROJECT_FILE} renamed {config.PROJECT_FILE} (the project "
                     "was renamed scensim)")
    for f in sorted(dest.rglob("*")):
        if not f.is_file() or f.suffix not in OLD_NAMED_FILES:
            continue
        text = new = f.read_text(errors="replace")
        done = []
        for a, b, what in OLD_NAMES:
            if a in new:
                new = new.replace(a, b)
                if what not in done:
                    done.append(what)
                    notes.append(f"{f.relative_to(dest)}: {what} renamed: {b}")
        if new != text:
            f.write_text(new)
    return notes


def copy_project(src, dest: Path, old_name=False) -> Path:
    """A copy of the project ``src`` (e.g. an installed, read-only example) in the new
    directory ``dest``: its files, without what each host makes (assets/, state/, runs,
    .scensim/, play_log/). The copies are the user's own: writable, symlinks followed."""
    root = source_project(src, old_name)
    dest = _empty_dest(dest)
    full = dest.resolve()
    if full == root or root in full.parents:
        raise config.ConfigError(f"{dest}: inside the project it copies (fix: another directory)")
    files = []
    for f in sorted(root.rglob("*")):
        rel = f.relative_to(root)
        if rel.parts[0] in NOT_COPIED or "__pycache__" in rel.parts or not f.is_file():
            continue
        files.append(rel)
    dest.mkdir(parents=True, exist_ok=True)
    for rel in files:
        out = dest / rel
        out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / rel, out)
        out.chmod(((root / rel).stat().st_mode & 0o777) | 0o600)
    return dest


def main(argv=None):
    parser = argparse.ArgumentParser(prog="scensim project",
                                     description="Make a starter project, or check one.")
    sub = parser.add_subparsers(dest="cmd", required=True)
    n = sub.add_parser("new", help="write a starter project into a new directory")
    n.add_argument("dir")
    how = n.add_mutually_exclusive_group()
    how.add_argument("--template", default=None,
                     help=f"one of {', '.join(templates())} (default {DEFAULT_TEMPLATE})")
    how.add_argument("--from", dest="source", metavar="PROJECT",
                     help="copy this project instead (a directory or pkg://<package>/<dir>,"
                          " e.g. an installed example), without assets/, state/, runs/")
    c = sub.add_parser("check", help="validate the project against its scenarios and assets")
    c.add_argument("dir", nargs="?")
    add_project_option(c)
    args = parser.parse_args(ros_args(sys.argv[1:] if argv is None else argv))
    if args.cmd == "new":
        try:
            if args.source:
                dest = copy_project(args.source, Path(args.dir))
                what = f"a copy of {args.source}"
            else:
                dest = new_project(Path(args.dir), args.template or DEFAULT_TEMPLATE)
                what = args.template or DEFAULT_TEMPLATE
        except config.ConfigError as e:
            print(f"problem: {e}", file=sys.stderr)
            return REFUSED
        print(f"wrote {dest} ({what}); next: cd {args.dir} && {FETCH}")
        return 0
    findings = check_project(args.dir or args.project)
    for f in findings:
        print(f)
    try:
        where = config.find_project(args.dir or args.project)
        note = toolsmod.tensorrt_note(where, config.project_settings(where),
                                      config.host_settings(where))
        engines = toolsmod.engine_note(config.project_settings(where),
                                       config.host_settings(where))
    except config.ConfigError:
        note = engines = ""
    for w in (note, engines):
        if w:
            print(f"warning: {w}")
    for n in project_notes(args.dir or args.project):
        print(f"warning: {n}")
    try:
        where = config.find_project(args.dir or args.project)
        setting = config.host_settings(where).get("launcher")
        print(toolsmod.launcher_line(setting))
        pilots = config.project_settings(where).get("pilots")
        kinds = [p.get("kind") for p in pilots.values() if isinstance(p, dict)] \
            if isinstance(pilots, dict) else []
        for n in toolsmod.launcher_notes(toolsmod.launcher(setting)[0], kinds):
            print(f"note: {n}")
        for n in toolsmod.rviz_display_note(pilots if isinstance(pilots, dict) else {}):
            print(f"warning: {n}")
    except config.ConfigError:
        pass
    if not findings:
        print("project: ok")
    return exit_code(findings)


if __name__ == "__main__":
    sys.exit(main())
