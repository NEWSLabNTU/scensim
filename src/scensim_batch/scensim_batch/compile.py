"""A scenario and N sample records as one batch's tensors (roadmap 092 K2.2; batch-executor.md
section 4): the entity table, each slot's parameters, and each entity's initial pose and speed.

    c = compile_scenario("cs2.xosc", records, world)

The scenario must pass the compilable subset (`scensim_sampler.subset.check`), and the
environment must meet every condition its verdict lists: `provides` names those it meets (for
example "SSv2's default controller", which scensim_batch.npc provides). The map is the world
adapter's (`world.lane_pose(lane_id, s, offset)` -> (x, y, yaw) per slot, `world.route(x, y,
yaw, length)` -> centreline points), so this module reads no map format itself.

Compiled today: Init TeleportActions to WorldPosition, LanePosition, RelativeWorldPosition and
RelativeObjectPosition (relative to an entity already placed); Init SpeedActions to an absolute
target; inline BoundingBoxes, and an entity's from its catalog (a CatalogReference: the
scenario's CatalogLocations directory, `$(env NAME)` from the environment, or `catalogs`
{catalog name: file or directory}; 092 K2.4); parameters as `$name` (each slot's record value,
else the declared default) or literals. Anything else in Init and an expression `${...}` are
refused here by name (K2.3 and later).
"""
import copy
import math
import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import torch

from scensim_sampler import subset

PROVIDED = ("SSv2's default controller",   # the conditions scensim_batch itself meets
            "SSv2's default controller, blind",   # isBlind: see_around off (npc)
            "RoadCondition")              # carried per slot (`road`); an engine with physics
                                          # refuses it until its wheels apply it (R2)


class CompileError(ValueError):
    pass


@dataclass
class Entity:
    name: str
    role: str          # "ego", "default" (SSv2's default behaviour), "prop", "model" (a
                       # behaviour model, 092 K10: `model` names it)
    kind: str          # "vehicle", "pedestrian", "misc"
    length: float
    width: float
    height: float
    cx: float = 0.0    # the box's centre in the entity's frame (BoundingBox/Center)
    cy: float = 0.0
    model: dict = None  # a model entity's {"entry": "scensim.behaviour:<name>", "params": [N
                        # dicts], "anchors": [N dicts], "seeds": [N]}, per slot
    performance: dict = None  # a vehicle's Performance: max_speed, max_acceleration,
                              # max_deceleration and their rates (inf when absent, as SSv2)
    blind: list = None        # a default vehicle's controller isBlind, per slot (None: all
                              # False): SSv2's see_around = not isBlind
    jerk_range: tuple = (-math.inf, math.inf)   # its controller's (minJerk, maxJerk): SSv2's
                              # out-of-range job (add_entity_action.cpp 96)
    max_speed: float = None   # a default vehicle's controller maxSpeed (None: absent, SSv2's
                              # 50): its behaviour's max_speed and velocity limit
                              # (simulator_core.hpp 357-381); 0 for a static entity (092 K2.3)


@dataclass
class Compiled:
    scenario: str
    n: int
    entities: list
    params: dict                     # name -> [N] tensor (numeric) or list of N (string)
    x: torch.Tensor                  # [N, E] initial pose and speed
    y: torch.Tensor
    yaw: torch.Tensor
    speed: torch.Tensor
    placed: torch.Tensor             # [N, E] bool: Init placed it
    speed_set: torch.Tensor = None   # [N, E] bool: an Init SpeedAction set its speed
    verdict: object = None
    seeds: list = field(default_factory=list)
    storyboard: object = None        # storyboard.Storyboard (K2.3)
    goal_waypoints: list = None      # the ego's Init routing: [(x, y, yaw) [N]], the route goal
    records: list = field(default_factory=list)
    road_init: list = None           # N (surfaces.RoadCondition, SurfaceMap): the Init's road
                                     # condition per slot; None: none in the Init (the default)
    road_used: bool = False          # the scenario sets a road condition (Init or Story)
    present0: torch.Tensor = None    # [N, E] bool: present (and added) at reset; None: all. An
                                     # entity only a story's AddEntityAction places starts absent
                                     # (092 section 13; BatchRun.present, BatchRun.added)
    layouts: list = None             # N lists of {knob, layout, sha256}: each slot's prop layouts
                                     # (issue 245); [] where it binds none
    signals: object = None           # traffic_signals.BatchSignals: RoadNetwork's TrafficSignals
                                     # and the lights the signal actions set (092 K2.3); None: none

    def index(self, name):
        return [e.name for e in self.entities].index(name)

    def of_role(self, role):
        return [i for i, e in enumerate(self.entities) if e.role == role]


def _number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


class _Reads:
    """Which parameters the storyboard's compile reads, and how (094 P4). A read inside a live
    frame (a `floats` called by the compiler itself, or a position the compiler resolves) made
    tensors the storyboard keeps as they are: their recompute is registered, and a reset writes
    the slot's new values into them (Storyboard.rebind). Any other read was baked into the
    compiled structure (a lane name, an execution count, a parameter condition): fixed, and a
    start pool refuses to draw it per episode."""

    def __init__(self):
        self.frames = []           # [(kind, names)]: the open frames, innermost last
        self.fixed = set()
        self.live = set()
        self.entries = []          # [(recompute(P) -> tuple of tensors, the tensors)]

    def read(self, name):
        if self.frames:
            self.frames[-1][1].add(name)
        else:
            self.fixed.add(name)

    def frame(self, kind, fn, recompute=None):
        """fn() inside a frame; a live frame that read a parameter registers its outputs."""
        self.frames.append((kind, set()))
        try:
            out = fn()
        finally:
            _, names = self.frames.pop()
        if names:
            if self.frames:                       # nested: the outer frame owns the reads
                self.frames[-1][1].update(names)
            elif kind == "fixed":
                self.fixed.update(names)
            else:
                outs = out if isinstance(out, tuple) else (out,)
                if not all(isinstance(o, torch.Tensor) for o in outs if o is not None):
                    self.fixed.update(names)      # not tensors: baked
                else:
                    self.live.update(names)
                    self.entries.append((recompute, outs))
        return out


class _Params:
    def __init__(self, declared, records):
        self.declared, self.records = declared, records
        self.n = len(records)
        self.cache = {}
        self.reads = None          # a _Reads while the storyboard compiles

    def value(self, text, where):
        """An attribute: a literal, or `$name` per slot. Returns a list of N."""
        if text is None:
            raise CompileError(f"{where}: missing")
        text = text.strip()
        if text.startswith("${"):
            raise CompileError(f"{where}: expression {text!r} (not compiled yet)")
        if text.startswith("-$"):          # a negated parameter, as SSv2 reads it (CS2's -$decel)
            vals = self.value(text[1:], where)
            nums = [_number(v) for v in vals]
            if any(v is None for v in nums):
                raise CompileError(f"{where}: {text!r} negates a parameter that is not a number")
            return [repr(-v) for v in nums]
        if text.startswith("$"):
            name = text[1:]
            if self.reads is not None:
                self.reads.read(name)
            if name in self.cache:
                return self.cache[name]
            if name not in self.declared:
                raise CompileError(f"{where}: parameter {name!r} is not declared")
            ptype, default = self.declared[name]
            out = []
            for r in self.records:
                v = (r.get("values") or {}).get(name, default)
                out.append(v)
            self.cache[name] = out
            return out
        return [text] * self.n

    def floats(self, text, where):
        if self.reads is not None and not self.reads.frames:
            # called by the storyboard's compiler itself: its tensor is kept as it is
            return self.reads.frame("live", lambda: self._floats(text, where),
                                    recompute=lambda P: (P._floats(text, where),))
        return self._floats(text, where)

    def _floats(self, text, where):
        vals = self.value(text, where)
        out = [_number(v) for v in vals]
        if any(v is None for v in out):
            raise CompileError(f"{where}: {text!r} is not a number in every slot")
        return torch.tensor(out, dtype=torch.float64)


CATALOG_KINDS = ("Vehicle", "Pedestrian", "MiscObject")
_ENV = re.compile(r"\$\(env ([A-Za-z_][A-Za-z0-9_]*)\)")


def _catalog_dirs(root, spath, catalogs):
    """{catalog kind (VehicleCatalog, ...): directory} of the scenario's CatalogLocations,
    `$(env NAME)` substituted, relative paths from the scenario's directory."""
    out = {}
    for loc in root.findall("CatalogLocations/*"):
        d = loc.find("Directory")
        if d is None or not d.get("path"):
            continue
        raw = d.get("path")
        missing = [m for m in _ENV.findall(raw) if m not in os.environ]
        if missing:
            out[loc.tag] = (None, f"{raw}: {', '.join(missing)} not in the environment")
            continue
        path = Path(_ENV.sub(lambda m: os.environ[m.group(1)], raw))
        out[loc.tag] = (path if path.is_absolute() else Path(spath).parent / path, None)
    return out


def _catalog_entry(ref, where, dirs, catalogs, cache):
    """The catalog's element (Vehicle, Pedestrian or MiscObject) a CatalogReference names."""
    name, entry = ref.get("catalogName"), ref.get("entryName")
    places = []
    if catalogs and name in catalogs:
        places.append(Path(catalogs[name]))
    places += [d for d, _ in dirs.values() if d is not None]
    for place in places:
        files = sorted(place.glob("*.xosc")) if place.is_dir() else [place]
        for f in files:
            if f not in cache:
                try:
                    cache[f] = ET.parse(f).getroot()
                except (ET.ParseError, OSError):
                    cache[f] = None
            croot = cache[f]
            if croot is None:
                continue
            for cat in croot.iter("Catalog"):
                if cat.get("name") != name:
                    continue
                for el in cat:
                    if el.tag in CATALOG_KINDS and el.get("name") == entry:
                        return el
    why = "; ".join(w for _, w in dirs.values() if w)
    raise CompileError(f"{where}: catalog {name!r} has no {entry!r} in "
                       f"{', '.join(map(str, places)) or 'no catalog location'}"
                       + (f" ({why})" if why else ""))


def _resolved(obj, where, dirs, catalogs, cache):
    """The ScenarioObject with its CatalogReference replaced by the entry it names. A
    parameterised bounding box is refused (the catalog's parameters are not compiled)."""
    ref = obj.find("CatalogReference")
    if ref is None:
        return obj
    el = copy.deepcopy(_catalog_entry(ref, where, dirs, catalogs, cache))
    for node in el.iter("BoundingBox"):
        for sub in node.iter():
            bad = [k for k, v in sub.attrib.items() if v.strip().startswith("$")]
            if bad:
                raise CompileError(f"{where}: catalog entry {el.get('name')!r}'s BoundingBox "
                                   f"{sub.tag}@{bad[0]} is a parameter (not compiled)")
    out = copy.copy(obj)
    out[:] = [el if c is ref else c for c in obj]
    return out


def _box(obj, where):
    dims = obj.find(".//BoundingBox/Dimensions")
    if dims is None:
        raise CompileError(f"{where}: no BoundingBox")
    centre = obj.find(".//BoundingBox/Center")
    cx, cy = ((float(centre.get("x", 0)), float(centre.get("y", 0))) if centre is not None
              else (0.0, 0.0))
    return tuple(float(dims.get(k)) for k in ("length", "width", "height")) + (cx, cy)


def _performance(obj):
    """A Vehicle's Performance as SSv2 reads it (openscenario_interpreter performance.cpp 33-41:
    each attribute infinity when absent), or None (no Vehicle, or a value not a number)."""
    perf = obj.find(".//Vehicle/Performance")
    if perf is None:
        return None
    out = {}
    for attr, key in (("maxSpeed", "max_speed"), ("maxAcceleration", "max_acceleration"),
                      ("maxDeceleration", "max_deceleration"),
                      ("maxAccelerationRate", "max_acceleration_rate"),
                      ("maxDecelerationRate", "max_deceleration_rate")):
        raw = perf.get(attr)
        try:
            out[key] = math.inf if raw is None else float(raw)
        except ValueError:
            return None
    return out


def _kind(obj):
    for tag, kind in (("Vehicle", "vehicle"), ("Pedestrian", "pedestrian"),
                      ("MiscObject", "misc")):
        if obj.find(tag) is not None:
            return kind
    return None


MODEL_PREFIX = "scensim.behaviour:"
ANCHOR = "anchor."      # a model's property of the crossing's geometry, not one of its params


def _models_provided():
    """The behaviour models scensim_batch runs batched: each one whose class declares torch."""
    try:
        from scensim import behaviour
    except ImportError:
        return []
    return [f"behaviour model {MODEL_PREFIX}{name}" for name, cls in behaviour.MODELS.items()
            if "torch" in getattr(cls, "array_api", ())]


def _model_of(obj):
    """The behaviour model an entity's ObjectController names, or None."""
    for c in obj.iter("Controller"):
        for prop in c.iter("Property"):
            if prop.get("name") == "model" and (prop.get("value") or "").startswith(MODEL_PREFIX):
                return prop.get("value")
    return None


def _model_spec(obj, name, where, P, records):
    """A model entity's entry point, its parameters and anchors per slot (each property's
    value resolved as any attribute: a literal or `$name`), and its seed per slot (the
    record's `seeds.pilots.<entity>`, else the scenario's)."""
    from scensim import behaviour
    entry = _model_of(obj)
    model = entry[len(MODEL_PREFIX):]
    if model not in behaviour.MODELS:
        raise CompileError(f"{where}: behaviour model {entry!r} unknown (known: "
                           f"{', '.join(MODEL_PREFIX + m for m in behaviour.MODELS)})")
    n = P.n
    params, anchors = [dict() for _ in range(n)], [dict() for _ in range(n)]
    for c in obj.iter("Controller"):
        for prop in c.iter("Property"):
            key = prop.get("name")
            if key == "model":
                continue
            vals = P.value(prop.get("value"), f"{where}/.../Property[@name='{key}']")
            for i in range(n):
                if key.startswith(ANCHOR):
                    anchors[i][key[len(ANCHOR):]] = _number(vals[i])
                else:
                    params[i][key] = vals[i]
    cls = behaviour.MODELS[model]
    for i in range(n):
        try:
            params[i] = behaviour.walker.resolve(params[i]) if cls is behaviour.walker.GapAcceptanceWalker \
                else params[i]
        except ValueError as e:
            raise CompileError(f"{where}: slot {i}: {e}") from None
    seeds = []
    for i, r in enumerate(records):
        sd = r.get("seeds") or {}
        s = (sd.get("pilots") or {}).get(name, sd.get("scenario"))
        if s is None:
            raise CompileError(f"{where}: slot {i}: no seed for {name!r} (seeds.pilots.{name} "
                               "or seeds.scenario)")
        seeds.append(int(s))
    return {"entry": entry, "model": model, "params": params, "anchors": anchors,
            "seeds": seeds}


INIT_ROAD = "Storyboard/Init/Actions/GlobalAction/EnvironmentAction/Environment/RoadCondition"
MAPS_PREFIX = "$(env SCENSIM_MAPS)/"    # scensim.project's: a project map's LogicFile


def _world_knobs(project):
    """The testbench's world.knobs ({} without one)."""
    from scensim import config   # noqa: PLC0415
    try:
        world = config.project_settings(Path(project)).get("world") or {}
    except config.ConfigError as e:
        raise CompileError(f"{project}: {e}") from None
    return (world.get("knobs") or {}) if isinstance(world, dict) else {}


def _map_name(root, map_name):
    """The project map a scenario runs on: `map_name`, else its LogicFile's (a project map's
    `$(env SCENSIM_MAPS)/<map>`), else None."""
    if map_name is not None:
        return map_name
    lf = root.find("RoadNetwork/LogicFile")
    f = (lf.get("filepath") or "") if lf is not None else ""
    return f[len(MAPS_PREFIX):].strip("/") if f.startswith(MAPS_PREFIX) else None


def _ground(root, project, map_name, surface_maps):
    """Issue 300: the surface maps a slot runs on, as a seats run of `project` takes them
    (scensim.ground links them where the Isaac world server reads them; scensim.zones.find_map
    resolves them the same way). Returns `(surface_maps, base)`: {name: file}, the maps a
    `scensim.surface_map` can name (ground.<map>.surface_maps, then the map directory's
    surfaces/, as surfaces.named_maps), and the world's own map in force from world start
    (ground.<map>.surfaces, else the map directory's surfaces.yaml; None: none). Without a
    project, `surface_maps` as given and no base. A project and `surface_maps` are two writers."""
    if project is None:
        return surface_maps, None
    if surface_maps is not None:
        raise CompileError(f"{project}: surface_maps and a project: two writers of the surface "
                           f"maps (a project's are its ground, as a seats run takes them)")
    map_name = _map_name(root, map_name)
    if map_name is None:
        return {}, None
    from scensim import config, ground, zones   # noqa: PLC0415
    try:
        settings = config.project_settings(Path(project))
    except config.ConfigError as e:
        raise CompileError(f"{project}: {e}") from None
    g = ((settings.get("ground") or {}).get(map_name) or {})
    mdir = Path(project) / "assets" / "maps" / str(map_name) / ground.NAMED_DIR
    names = set(g.get(ground.NAMED) or {})
    names |= {p.stem for p in sorted(mdir.glob("*.yaml"))
              if ground.NAME.match(p.stem)} if mdir.is_dir() else set()
    try:
        maps = {n: str(zones.find_map(project, map_name, n, settings)) for n in sorted(names)}
        if not g.get("surfaces") and not (mdir.parent / ground.KINDS["surfaces"]).is_file():
            return maps, None           # no map of its own: every wheel on the reference class
        path = zones.find_map(project, map_name, settings=settings)
    except (zones.ZoneError, ground.GroundError) as e:
        raise CompileError(f"{project}: {e}") from None
    try:
        from . import road as roadmod
    except ImportError as e:
        raise CompileError(f"{project}: ground.{map_name}: its surface map needs "
                           f"scensim_isaac_world (scensim_batch.road), which does not import "
                           f"here: {e}") from None
    try:
        return maps, roadmod.world_map(path, f"ground.{map_name}.surfaces ({path})")
    except roadmod.RoadError as e:
        raise CompileError(f"{project}: {e}") from None


def _zone_props(root, spath, records, project, world_knobs, map_name):
    """Issue 301: per slot the zone properties its knob values set ([(name, value)],
    scensim.zones.properties of zones.for_run, the seats run's own call, once per distinct
    record), which seats writes into its copy's Init RoadCondition (zones.write); None when no
    bound knob sets zones. zones.for_run's refusals (a zone the map lacks, a class not in the
    table or on a soil zone, a field the source sets too) are a CompileError."""
    if project is None or not any(subset.is_zone_knob(d) for d in (world_knobs or {}).values()):
        return None
    from scensim import zones as Z   # noqa: PLC0415
    map_name = _map_name(root, map_name)
    out, by_key = [], {}
    for k, r in enumerate(records):
        vals = r.get("values") or {}
        key = tuple(sorted((str(a), str(b)) for a, b in vals.items()))
        if key not in by_key:
            try:
                by_key[key] = Z.properties(Z.for_run(Path(project), spath, vals, world_knobs,
                                                     map_name))
            except Z.ZoneError as e:
                raise CompileError(f"{spath}: slot {k}: {e}") from None
        out.append(by_key[key])
    return out if any(out) else None


def _canon(el):
    """An element as (tag, attributes, children), whitespace ignored: a prop in a seats copy
    against the same prop added here."""
    return (el.tag, sorted(el.attrib.items()), [_canon(c) for c in el])


def _anchor_sources(spath, project, map_name, anchors_file):
    """Issue 353: the project's map, where a layout's lanes come from, refused by name when it
    is not fetched (as the seats runner refuses it, issue 159); and with `anchors_file` (a
    replay's other copy of the map's anchors, agreement_run's --map) refused when that file
    and the project's are not the same bytes: two sources."""
    import hashlib   # noqa: PLC0415
    from scensim_sampler import anchors as A   # noqa: PLC0415
    md = Path(project) / "assets" / "maps" / map_name
    if not md.is_dir():
        raise CompileError(f"{spath}: map {map_name} is not fetched (assets/maps/{map_name}), "
                           "so the layout's lanes are unknown: run `scensim assets fetch` in "
                           f"the project {project}")
    if anchors_file is None:
        return

    def digest(f):
        return hashlib.sha256(f.read_bytes()).hexdigest() if f.is_file() else "absent"
    mine, given = md / A.RESOLVED, Path(anchors_file)
    if digest(mine) != digest(given):
        raise CompileError(f"{spath}: the map's anchors from two sources: {given} "
                           f"({digest(given)[:12]}) and the project's {mine} "
                           f"({digest(mine)[:12]}); a replay reads one")


def _layouts(root, spath, records, project, world_knobs, map_name, anchors_file=None):
    """Issue 245: the prop layouts each slot's knob values bind, placed by seats' own code
    (scensim.layouts.for_run, per distinct value) and added to `root` (layouts.add) once each.
    Returns (N lists of {knob, layout, sha256}, {prop: [N bool] present} for the props not in
    every slot). A prop the scenario already holds is a seats run's copy when it is exactly the
    layout's (its entity and Init teleport): then it must be in every slot. Otherwise, and for
    two layouts naming one prop differently, two writers."""
    n = len(records)
    knobs = [k for k, d in (world_knobs or {}).items() if subset.is_layout_knob(d)]
    if not knobs:
        return [[] for _ in range(n)], {}
    from scensim import layouts as L   # noqa: PLC0415
    from scensim_sampler.xosc import Scenario   # noqa: PLC0415
    sc = Scenario(spath)
    bound = {k: p for k, p in sc.knobs.items() if k in knobs}
    if not bound:
        return [[] for _ in range(n)], {}
    map_name = _map_name(root, map_name)
    wk = {k: world_knobs[k] for k in bound}
    by_key, slot_layouts, placed, present = {}, [], {}, {}
    checked = False
    for k, r in enumerate(records):
        vals = r.get("values") or {}
        key = tuple(str(vals.get(p, sc.parameters[p][1])) for p in bound.values())
        if key not in by_key:
            params = {p: v for p, v in zip(bound.values(), key)}
            if not checked and map_name and L.bound(spath, params, wk):
                _anchor_sources(spath, project, map_name, anchors_file)
                checked = True
            try:
                by_key[key] = L.for_run(Path(project), spath, params, wk, map_name)
            except L.LayoutError as e:
                raise CompileError(f"{spath}: {e}") from None
        lays = by_key[key]
        slot_layouts.append([{"knob": x["knob"], "layout": x["layout"], "sha256": x["sha256"]}
                             for x in lays])
        for x in lays:
            for p in x["props"]:
                if p["name"] in placed and placed[p["name"]] != p:
                    raise CompileError(f"{spath}: prop {p['name']}: placed differently by two "
                                       "layouts: two writers")
                placed[p["name"]] = p
                present.setdefault(p["name"], [False] * n)[k] = True
    if not placed:
        return slot_layouts, {}
    ents = root.find("Entities")
    actions = root.find("Storyboard/Init/Actions")
    if ents is None or actions is None:
        raise CompileError(f"{spath}: no Entities or Storyboard/Init/Actions to add props to")
    have = {so.get("name"): so for so in ents.findall("ScenarioObject")}
    new = []
    for name in sorted(placed):
        if name not in have:
            new.append(placed[name])
            continue
        # a seats run's copy: the entity and its Init teleport exactly as layouts.add writes them
        want = ET.Element("OpenSCENARIO")
        ET.SubElement(want, "Entities")
        ET.SubElement(ET.SubElement(ET.SubElement(want, "Storyboard"), "Init"), "Actions")
        L.add(want, [placed[name]])
        mine = [pr for pr in actions.findall("Private") if pr.get("entityRef") == name]
        same = (_canon(have[name]) == _canon(want.find("Entities/ScenarioObject"))
                and len(mine) == 1
                and _canon(mine[0]) == _canon(want.find("Storyboard/Init/Actions/Private")))
        if not same:
            raise CompileError(f"{spath}: {name}: a layout's prop and the scenario's entity: two "
                               "writers, rename one")
        if not all(present[name]):
            off = present[name].index(False)
            raise CompileError(f"{spath}: {name} is in the scenario's copy, so in every slot, and "
                               f"slot {off}'s knob value adds no layout holding it: compile the "
                               "source scenario, whose props the knob adds per slot")
    L.add(root, new)
    return slot_layouts, {k: m for k, m in present.items() if not all(m)}


def compile_scenario(path, records, world, provides=(), device="cpu", catalogs=None,
                     surface_maps=None, ego="policy", project=None, map_name=None, camera=True,
                     anchors_file=None):
    """The batch for `records` (N sample records, slot i = records[i]) of scenario `path`.
    `catalogs`: {catalog name: file or directory}, searched before the scenario's
    CatalogLocations. `surface_maps`: {name: file}, the surface maps a RoadCondition's
    `scensim.surface_map` can name (the testbench's `ground.<map>.surface_maps`). `ego`:
    "policy", or "truth" for an ego played back from a seats run's truth (agreement_run
    --ego-from-truth only; issue 244): the bindings that reach only the ego's inputs are then
    played back, in the result's verdict.played_back. `project`: the testbench, whose
    world.knobs say which knobs are prop layouts and whose layouts and anchors place them
    (issue 245; `map_name`: the map, else the scenario's LogicFile's); without it such a knob is
    refused as any other world knob. A bound layout needs the project's map fetched, and with
    `anchors_file` (the replay's --map copy of the map's anchors) the two files the same bytes
    (issue 353). `camera`: False for an ego with no camera (the batch
    search's point mass, scensim #53): the bindings only a camera reads (subset.CAMERA_INPUTS) are
    played back, in verdict.played_back, instead of needing a slot camera."""
    if not records:
        raise CompileError(f"{path}: no records (a batch of no slots)")
    world_knobs = _world_knobs(project) if project is not None else None
    v = subset.check(path, ego=ego, camera=camera,
                     **({"world_knobs": world_knobs} if world_knobs else {}))
    if not v.compiles:
        raise CompileError(f"{path}: {v.line()}")
    met = set(PROVIDED) | set(provides) | set(_models_provided())
    # a condition is "<what>: <reason>"; a behaviour model's <what> has a colon of its own
    # (scensim.behaviour:<name>), so a condition is met by the <what> it starts with
    unmet = [c for c in v.conditions if not any(c.startswith(m + ": ") for m in met)]
    if unmet:
        raise CompileError(f"{path}: compiles only if: {'; '.join(unmet)}; this environment "
                           f"provides {', '.join(sorted(met))}")
    root, spath = subset.read(path)
    surface_maps, base = _ground(root, project, map_name, surface_maps)
    from scensim_sampler.xosc import Scenario
    declared = Scenario(spath).parameters
    P = _Params(declared, records)
    n = len(records)
    slot_layouts, prop_present = _layouts(root, spath, records, project, world_knobs,
                                          map_name, anchors_file)

    entities = []
    dirs, cache = _catalog_dirs(root, spath, catalogs), {}
    for obj in root.findall("Entities/ScenarioObject"):
        name = obj.get("name")
        where = f"Entities/ScenarioObject[@name='{name}']"
        obj = _resolved(obj, where, dirs, catalogs, cache)
        kind = _kind(obj)
        if kind is None:
            raise CompileError(f"{where}: neither Vehicle, Pedestrian nor MiscObject")
        length, width, height, cx, cy = _box(obj, where)
        if name in v.egos:
            role = "ego"
        elif kind == "misc":
            role = "prop"
        elif _model_of(obj) is not None:
            role = "model"         # a behaviour model drives it (092 K10)
        elif kind == "vehicle" and all(
                {p.get("name") for p in c.findall(".//Property")}
                <= DEFAULT_PROPERTIES | STATIC_PROPERTIES
                for c in obj.iter("Controller")):
            # no controller, or one that sets nothing (an empty Properties) or only isBlind and
            # the jerk range: SSv2's default vehicle behaviour, as its interpreter gives such an
            # entity (092 K2.4; isBlind: batch-executor.md section 12; minJerk/maxJerk: issue 220);
            # a static entity's scensim.static and maxSpeed 0 too: SSv2 ignores the first and
            # holds the car by the second, a default vehicle that never moves (092 K2.3)
            role = "default"
        elif kind == "pedestrian" and all(not c.findall(".//Property")
                                           for c in obj.iter("Controller")):
            # SSv2's default pedestrian: it moves here only by FollowTrajectoryAction; outside
            # one, its lane following is refused at the tick it would move (092 K2.3)
            role = "pedestrian"
        else:
            raise CompileError(f"{where}: a {kind} with a controller or behaviour model "
                               "(not compiled yet)")
        ent = Entity(name, role, kind, length, width, height, cx, cy,
                     performance=_performance(obj))
        if role == "default":
            ent.blind, ent.jerk_range, ent.max_speed = _default_controller(obj, where, P)
        if role == "model":
            ent.model = _model_spec(obj, name, where, P, records)
        entities.append(ent)
    names = [e.name for e in entities]
    e = len(entities)
    z = torch.zeros(n, e, dtype=torch.float64)
    x, y, yaw, speed = z.clone(), z.clone(), z.clone(), z.clone()
    placed = torch.zeros(n, e, dtype=torch.bool)
    speed_set = torch.zeros(n, e, dtype=torch.bool)
    goal = None
    init_routes = []     # (entity index, waypoints [(x, y, yaw) [N]], lanes, action): a default vehicle's Init route
    routed = {}          # entity index -> where its Init AcquirePositionAction is

    for pr in root.findall("Storyboard/Init/Actions/Private"):
        ref = pr.get("entityRef")
        if ref not in names:
            raise CompileError(f"Init/Private[@entityRef='{ref}']: no such entity")
        i = names.index(ref)
        for k, pa in enumerate(pr.findall("PrivateAction")):
            where = f"Storyboard/Init/Actions/Private[@entityRef='{ref}']/PrivateAction[{k + 1}]"
            pos = pa.find("TeleportAction/Position")
            sp = pa.find("LongitudinalAction/SpeedAction/SpeedActionTarget/AbsoluteTargetSpeed")
            if entities[i].role == "model" and pos is None:
                _model_init_action(pa, sp, where, ref)
            if pos is not None and i in routed:
                # SSv2 applies Init's actions in document order: this teleport re-places the
                # vehicle after its route was asked for, which is not modelled
                raise CompileError(f"{where}: a TeleportAction after the Init "
                                   f"AcquirePositionAction of {ref!r} ({routed[i]}; batch "
                                   "executor pending: put the TeleportAction first)")
            if pos is not None:
                px, py, pyaw = _position(pos, where, P, world, names, x, y, yaw, placed)
                x[:, i], y[:, i], yaw[:, i] = px, py, pyaw
                placed[:, i] = True
            elif sp is not None:
                speed[:, i] = P.floats(sp.get("value"), where + "/.../AbsoluteTargetSpeed")
                speed_set[:, i] = True
            elif pa.find("ControllerAction") is not None:
                continue   # the ego's pilot: the batch's policy (subset.check said so)
            elif pa.find("RoutingAction") is not None:
                from . import storyboard as sbmod
                ra = next(iter(pa.find("RoutingAction")))
                if ra.tag in ("AcquirePositionAction", "AssignRouteAction") and \
                        entities[i].role == "default" and entities[i].kind == "vehicle":
                    # SSv2's default vehicle: the story form's NpcRouteAction, started on each
                    # slot's first tick (storyboard.Storyboard.start_init)
                    try:
                        wps = sbmod.routing_waypoints(
                            ra, f"{where}/RoutingAction/{ra.tag}",
                            lambda p_, w_: _position(p_, w_, P, world, names, x, y, yaw, placed))
                        lanes = sbmod.route_lanes(ra, P, f"{where}/RoutingAction/{ra.tag}")
                    except sbmod.StoryboardError as err:
                        raise CompileError(str(err)) from None
                    init_routes.append((i, wps, lanes, ra.tag))
                    routed[i] = where
                    continue
                if ra.tag not in sbmod.EGO_GOAL or entities[i].role != "ego":
                    raise CompileError(f"{where}: RoutingAction/{ra.tag} on {ref!r} (batch "
                                       "executor pending)")
                # the policy's task: the slot's route goal (Init positions may be relative)
                try:
                    goal = sbmod.routing_waypoints(
                        ra, f"{where}/RoutingAction/{ra.tag}",
                        lambda p_, w_: _position(p_, w_, P, world, names, x, y, yaw, placed))
                except sbmod.StoryboardError as err:
                    raise CompileError(str(err)) from None
            else:
                tag = next(iter(pa), None)
                raise CompileError(f"{where}: {getattr(tag, 'tag', 'empty')} in Init "
                                   "(not compiled yet)")
    params = {}
    for name, (ptype, _) in declared.items():
        vals = P.value("$" + name, f"ParameterDeclaration {name}")
        nums = [_number(t) for t in vals]
        params[name] = (torch.tensor(nums, dtype=torch.float64)
                        if ptype in ("double", "int", "unsignedInt", "unsignedShort")
                        and all(t is not None for t in nums) else list(vals))
    seeds = [(r.get("seeds") or {}).get("scenario") for r in records]
    # the road condition (scensim_batch.road, which needs scensim_isaac_world) only when the
    # scenario has one: a scenario without imports nothing of it
    road_init, road_used = None, False
    zone_props = _zone_props(root, spath, records, project, world_knobs, map_name)
    init_rc = root.find(INIT_ROAD) if zone_props else None
    for k, ga in enumerate(root.findall("Storyboard/Init/Actions/GlobalAction")):
        env = ga.find("EnvironmentAction")
        if env is None:
            continue
        where = f"Storyboard/Init/Actions/GlobalAction[{k + 1}]/EnvironmentAction"
        here_rc = env.find("Environment/RoadCondition")
        states = road_condition(env, where, P, surface_maps,
                                [m for _, m in road_init] if road_init
                                else [base] * n if base is not None else None,
                                zone_props if here_rc is not None and here_rc is init_rc
                                else None)
        if states is not None:
            road_init, road_used = states, True
    if zone_props and init_rc is None:
        # issue 301: no Init RoadCondition in the source; seats adds one (scale 1, dry) holding
        # only the zones (zones.write)
        road_init, road_used = _zone_roads(zone_props, surface_maps, base), True
    knob_roads = _knob_roads(spath, records, world_knobs, surface_maps, base, zone_props)
    if knob_roads is not None:
        road_init, road_used = knob_roads, True
    if road_init is None and base is not None:
        # issue 300: the project's map is in force from world start, no condition or not
        from . import road as roadmod
        road_init, road_used = [roadmod.default(base) for _ in range(n)], True
    from . import storyboard as sbmod
    info = _StoryInfo(n, P, entities, world, names, x, y, yaw, placed)
    # 092 K8 gap 3: an optional entity (scensim.present = $<boolean>), absent where its
    # parameter is false, as SSv2's never-added entity; the checker has refused every other form
    present = {}
    for obj in root.findall("Entities/ScenarioObject"):
        prop = subset.present_property(obj)
        if prop is None or obj.get("name") not in names:
            continue
        k = names.index(obj.get("name"))
        where = f"Entities/ScenarioObject[@name='{obj.get('name')}']/.../{subset.PRESENT}"
        present[k] = torch.tensor([str(t).strip().lower() in ("true", "1")
                                   for t in P.value(prop.get("value"), where)],
                                  dtype=torch.bool)
        info.absent_able.add(k)
    # the entities a story's AddEntityAction places and the Init does not: absent until added
    # (SSv2: not in the entity manager, teleport_action.cpp 55-56); a DeleteEntityAction's
    # entity may be absent too
    for ea in root.iterfind("Storyboard/Story//EntityAction"):
        ref = ea.get("entityRef")
        if ref not in names:
            continue
        k = names.index(ref)
        if ea.find("AddEntityAction") is not None and not bool(placed[:, k].any()):
            info.absent_able.add(k)
            info.added_only.add(k)
        if ea.find("DeleteEntityAction") is not None:
            info.absent_able.add(k)
    info.surface_maps = surface_maps
    info.init_routes = init_routes
    info.signals = traffic_signals(root, P, world, n, device)
    info.init_el = root.find("Storyboard/Init")
    info.road_bases = [m for _, m in road_init] if road_init else None
    sb_el = root.find("Storyboard")
    try:
        story = sbmod.compile_storyboard(sb_el, info) if sb_el is not None else None
    except sbmod.StoryboardError as e:
        raise CompileError(str(e)) from None
    present0 = None
    if info.absent_able:
        # an added entity's reset pose is its add position, where its route is planned at
        # reset; absent there
        present0 = torch.ones(n, len(entities), dtype=torch.bool)
        for k, here in present.items():
            present0[:, k] = here
        for k in info.added_only:
            px, py, pyaw = (torch.as_tensor(t, dtype=torch.float64) for t in info.add_pose[k])
            x[:, k], y[:, k], yaw[:, k] = px, py, pyaw
            present0[:, k] = False
    if prop_present:
        # issue 245: a layout's prop is present in the slots whose knob value adds it
        if present0 is None:
            present0 = torch.ones(n, len(entities), dtype=torch.bool)
        for name, mask in prop_present.items():
            present0[:, [e.name for e in entities].index(name)] = torch.tensor(mask)
    to = (lambda t: t.to(device))
    return Compiled(str(spath), n, entities, params, to(x), to(y), to(yaw), to(speed),
                    placed.to(device), speed_set.to(device), v, seeds, storyboard=story,
                    records=list(records), goal_waypoints=goal, road_init=road_init,
                    road_used=road_used or info.road_used,
                    present0=None if present0 is None else present0.to(device),
                    layouts=slot_layouts, signals=info.signals)


def _fixed(P, text, where):
    """An attribute every slot reads the same: a signal's id, state, name or time is compiled
    in. One that differs between slots is refused by name."""
    vals = [str(v) for v in P.value(text, where)]
    if any(v != vals[0] for v in vals):
        raise CompileError(f"{where}: {text!r} differs between slots (batch executor pending: "
                           "a traffic signal's attributes are compiled in)")
    return vals[0]


def traffic_signals(root, P, world, n, device=None):
    """RoadNetwork's TrafficSignals, compiled for the slots (traffic_signals.BatchSignals), or
    None for a scenario with no controller and no signal action. The map export must carry the
    lights (v5): an older one is refused, naming the export to make again."""
    from . import traffic_signals as T
    ctrls = root.findall("RoadNetwork/TrafficSignals/TrafficSignalController")
    actions = root.findall(".//TrafficSignalAction")
    if not ctrls and not actions:
        return None
    export = getattr(world, "signals", None)
    if export is None:
        raise CompileError("RoadNetwork/TrafficSignals or a TrafficSignalAction: the map export "
                           "has no traffic lights (a v5 export carries them: python3 -m "
                           "scensim_batch.map_export)")
    controllers = []
    try:
        for c in ctrls:
            name = _fixed(P, c.get("name", ""), "TrafficSignalController/@name")
            here = f"RoadNetwork/TrafficSignals/TrafficSignalController[@name='{name}']"
            phases = []
            for ph in c.findall("Phase"):
                pname = _fixed(P, ph.get("name", ""), here + "/Phase/@name")
                pw = f"{here}/Phase[@name='{pname}']"
                states = [T.TrafficSignalState(_fixed(P, st.get("trafficSignalId", ""), pw),
                                               _fixed(P, st.get("state", ""), pw))
                          for st in ph.findall("TrafficSignalState")]
                for st in states:            # SSv2 resolves every channel's id: a bad one errs
                    T.SignalState(export).lights(st.id)
                dur = ph.get("duration")
                phases.append(T.Phase(pname, float(_fixed(P, dur, pw + "/@duration"))
                                      if dur is not None else float("inf"), states))
            delay = c.get("delay")
            controllers.append(T.Controller(
                name, phases,
                float(_fixed(P, delay, here + "/@delay")) if delay is not None else float("nan"),
                _fixed(P, c.get("reference", ""), here + "/@reference") if c.get("reference")
                else ""))
        return T.BatchSignals(controllers, export, n, device)
    except (ValueError, T.SignalSemanticError) as e:
        raise CompileError(f"RoadNetwork/TrafficSignals: {e}") from None


def _zone_roads(zone_props, surface_maps, base):
    """Issue 301: per slot the road of an added Init RoadCondition (scale 1, dry) holding only
    its zone properties (zones.write), the default road where a slot sets none."""
    from . import road as roadmod
    out = []
    for k, zp in enumerate(zone_props):
        try:
            out.append(roadmod.check(1.0, "dry", dict(zp), surface_maps, base,
                                     f"the knobs' zones (slot {k})") if zp
                       else roadmod.default(base))
        except roadmod.RoadError as e:
            raise CompileError(str(e)) from None
    return out


def _knob_roads(spath, records, world_knobs, surface_maps, base=None, zone_props=None):
    """Scensim #53: each slot's Init road condition from its record's road knob value (a knob
    value's `road: {wetness, friction_scale}`), as seats write it into their run's copy
    (scensim.roads): N `(surfaces.RoadCondition, the map)`, or None when no bound knob sets
    the road in any slot (a seats copy that holds it already compiles from its own
    RoadCondition). Two writers, by name, as on seats."""
    if not world_knobs or not any(isinstance(d, dict) and any(
            isinstance(m, dict) and m.get("road") is not None
            for m in (d.get("values") or {}).values()) for d in world_knobs.values()):
        return None
    from scensim import roads as roadsmod   # noqa: PLC0415
    runs = []
    for k, r in enumerate(records):
        try:
            runs.append(roadsmod.for_run(spath, r.get("values") or {}, world_knobs))
        except roadsmod.RoadError as e:
            raise CompileError(f"{spath}: slot {k}: {e}") from None
    if not any(runs):
        return None
    from . import road as roadmod
    out = []
    for k, rr in enumerate(runs):
        zp = dict(zone_props[k]) if zone_props else {}
        if not rr:
            out.extend(_zone_roads([zp], surface_maps, base) if zp else [roadmod.default(base)])
            continue
        road = rr[0]["road"]
        try:
            out.append(roadmod.check(road["friction_scale"], road["wetness"], zp, surface_maps,
                                     base, where=f"slot {k}: knob {rr[0]['knob']}"))
        except roadmod.RoadError as e:
            raise CompileError(f"{spath}: {e}") from None
    return out


def road_condition(env, where, P, surface_maps, bases, extra=None):
    """An EnvironmentAction's RoadCondition per slot: N `(surfaces.RoadCondition, the map)`
    checked as the Isaac world server checks it (`road.check`) against each slot's map in force
    `bases` (None: the world's own), or None when its Environment has none (time of day and
    weather alone: the subset check's business). An Environment from a catalog is refused by
    name; a RoadCondition without scensim_isaac_world importable is refused naming it.
    `extra`: N lists of (name, value), the properties a slot's knobs add to it (issue 301)."""
    if env.find("Environment") is None:
        raise CompileError(f"{where}: an Environment from a CatalogReference (not compiled yet)")
    rc = env.find("Environment/RoadCondition")
    if rc is None:
        return None
    here = where + "/Environment/RoadCondition"
    try:
        from . import road as roadmod
    except ImportError as e:
        raise CompileError(f"{here}: a road condition needs scensim_isaac_world (the Isaac world "
                           f"server's surfaces rule, plain numpy: scensim_batch.road), which "
                           f"does not import here: {e}") from None
    scale = P.value(rc.get("frictionScaleFactor"), here + "/@frictionScaleFactor")
    wet = (P.value(rc.get("wetness"), here + "/@wetness") if rc.get("wetness") is not None
           else ["dry"] * P.n)
    props = [{} for _ in range(P.n)]
    for p in rc.findall("Properties/Property"):
        vals = P.value(p.get("value"), f"{here}/Properties/Property[@name='{p.get('name')}']")
        for k in range(P.n):
            props[k][p.get("name")] = vals[k]
    for k, more in enumerate(extra or ()):
        props[k].update(more)
    out = []
    for k in range(P.n):
        try:
            out.append(roadmod.check(scale[k], wet[k], props[k], surface_maps,
                                     bases[k] if bases else None,
                                     f"{here} (slot {k})"))
        except roadmod.RoadError as e:
            raise CompileError(str(e)) from None
    return out


DEFAULT_PROPERTIES = {"isBlind", "minJerk", "maxJerk"}
# a static entity's (092 K2.3): scensim_sampler.subset requires maxSpeed 0 beside scensim.static
STATIC_PROPERTIES = {subset.STATIC, "maxSpeed"}


def _default_controller(obj, where, P):
    """A default vehicle's controller properties: isBlind per slot (SSv2's see_around = not
    isBlind, simulator_core.hpp 369), (minJerk, maxJerk) for SSv2's out-of-range job
    (simulator_core.hpp 671-682: -inf and inf when absent) and maxSpeed (None when absent).

    maxSpeed is SSv2's velocity limit and behaviour max_speed (simulator_core.hpp 357-381).
    Only a static entity's 0 is compiled, the value k23_static holds to seats; another, or
    maxSpeed without scensim.static, is refused by name (not compiled yet)."""
    props = {p.get("name"): p.get("value") for c in obj.iter("Controller")
             for p in c.findall(".//Property")}
    blind = None
    if "isBlind" in props:
        vals = P.value(props["isBlind"], where + "/ObjectController/.../isBlind")
        blind = [str(v).strip().lower() == "true" for v in vals]
    jerk = []
    for name, absent in (("minJerk", -math.inf), ("maxJerk", math.inf)):
        if name not in props:
            jerk.append(absent)
            continue
        vals = {v for v in P.value(props[name], f"{where}/ObjectController/.../{name}")}
        if len(vals) != 1 or _number(next(iter(vals))) is None:
            raise CompileError(f"{where}: {name} {props[name]!r}: a number, the same in every "
                               "slot (not compiled yet otherwise)")
        jerk.append(_number(next(iter(vals))))
    max_speed = None
    if "maxSpeed" in props:
        vals = {v for v in P.value(props["maxSpeed"], f"{where}/ObjectController/.../maxSpeed")}
        static = subset._true(props.get(subset.STATIC))
        if not static or len(vals) != 1 or _number(next(iter(vals))) != 0.0:
            raise CompileError(f"{where}: controller maxSpeed {props['maxSpeed']!r}"
                               f"{'' if static else ' without ' + subset.STATIC}: only a "
                               f"static entity's 0 is compiled (092 K2.3; not compiled yet "
                               f"otherwise)")
        max_speed = 0.0
    return blind, tuple(jerk), max_speed


def _model_init_action(pa, sp, where, ref):
    """Issue 175: in Init a model entity takes a TeleportAction (its placement) and, in the
    batch only, a step AbsoluteTargetSpeed (its speed at reset); anything else is refused by
    name, since only its model moves it. Seats refuse the speed too."""
    dyn = pa.find("LongitudinalAction/SpeedAction/SpeedActionDynamics")
    if sp is not None and dyn is not None and dyn.get("dynamicsShape") == "step":
        return
    first = next(iter(pa), None)
    inner = next(iter(first), None) if first is not None else None
    what = "/".join(x.tag for x in (first, inner) if x is not None) or "an empty PrivateAction"
    if sp is not None:
        what += f" with dynamicsShape {dyn.get('dynamicsShape') if dyn is not None else None!r}"
    raise CompileError(f"{where}: {what} on {ref!r}, a model entity: only its model moves it; "
                       "in Init it takes a TeleportAction and a step AbsoluteTargetSpeed "
                       "(issue 175)")


class _StoryInfo:
    """What the storyboard's compile reads: the slots, parameters, entities, map."""

    def __init__(self, n, P, entities, world, names, x, y, yaw, placed):
        self.n, self.P, self.entities, self.world = n, P, entities, world
        self.names, self.x, self.y, self.yaw, self.placed = names, x, y, yaw, placed
        self.defaults = [i for i, e in enumerate(entities) if e.role == "default"]
        self.surface_maps, self.road_bases = None, None   # compile sets them (road)
        self.road_used = False      # a Story's EnvironmentAction sets a road condition
        self.absent_able = set()    # entity columns an Add or a Delete makes absent at times
        self.added_only = set()     # those only a story's AddEntityAction places
        self.add_pose = {}          # entity column -> its AddEntityAction's (x, y, yaw) [N]
        self.init_routes = []       # compile sets them: Init's AcquirePositionActions
        self.signals = None         # compile sets it: traffic_signals.BatchSignals, or None
        self.init_el = None         # compile sets it: the Storyboard's Init (its GlobalActions)

    def index(self, name, where):
        if name not in self.names:
            raise CompileError(f"{where}: no entity {name!r}")
        return self.names.index(name)

    def position(self, pos, where):
        return self.position_with(self.P, pos, where)

    def position_with(self, P, pos, where):
        """position() with another slot set's parameters (a reset's records, Storyboard.rebind)."""
        if pos is None:
            raise CompileError(f"{where}: missing")
        return _position(pos, where, P, self.world, self.names, self.x, self.y, self.yaw,
                         self.placed)


def _position(pos, where, P, world, names, x, y, yaw, placed):
    w = pos.find("WorldPosition")
    if w is not None:
        h = w.get("h")
        return (P.floats(w.get("x"), where + "/WorldPosition@x"),
                P.floats(w.get("y"), where + "/WorldPosition@y"),
                P.floats(h, where + "/WorldPosition@h") if h is not None
                else torch.zeros(P.n, dtype=torch.float64))
    lp = pos.find("LanePosition")
    if lp is not None:
        lanes = P.value(lp.get("laneId"), where + "/LanePosition@laneId")
        s = P.floats(lp.get("s"), where + "/LanePosition@s")
        off = P.floats(lp.get("offset") or "0", where + "/LanePosition@offset")
        px, py, pyaw = world.lane_pose(lanes, s, off)
        pyaw = torch.as_tensor(pyaw, dtype=torch.float64)
        ori = lp.find("Orientation")
        if ori is not None and ori.get("h") is not None:   # the standard's: relative to the lane
            h = P.floats(ori.get("h"), where + "/LanePosition/Orientation@h")
            kind = ori.get("type", "relative")
            if kind not in ("relative", "absolute"):
                raise CompileError(f"{where}/LanePosition/Orientation@type: {kind!r}")
            pyaw = pyaw + h if kind == "relative" else h
        return (torch.as_tensor(px, dtype=torch.float64), torch.as_tensor(py, dtype=torch.float64),
                pyaw)
    for tag in ("RelativeWorldPosition", "RelativeObjectPosition"):
        rp = pos.find(tag)
        if rp is not None:
            ref = rp.get("entityRef")
            if ref not in names or not bool(placed[:, names.index(ref)].all()):
                raise CompileError(f"{where}/{tag}: entity {ref!r} is not placed before it")
            j = names.index(ref)
            dx = P.floats(rp.get("dx"), f"{where}/{tag}@dx")
            dy = P.floats(rp.get("dy"), f"{where}/{tag}@dy")
            if tag == "RelativeObjectPosition":   # in the reference's own frame
                c, s_ = torch.cos(yaw[:, j]), torch.sin(yaw[:, j])
                dx, dy = c * dx - s_ * dy, s_ * dx + c * dy
            return x[:, j] + dx, y[:, j] + dy, yaw[:, j].clone()
    tag = next(iter(pos), None)
    raise CompileError(f"{where}: {getattr(tag, 'tag', 'empty')} (not compiled yet)")


__all__ = ["CompileError", "Compiled", "Entity", "PROVIDED", "compile_scenario"]
_ = math
