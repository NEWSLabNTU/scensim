"""Requirements over the truth trace, their per-step margins and the trace's robustness
(testing framework step 1, docs/design/testing-framework.md section 2.1).

A requirement is one top-level `always`, or `eventually ... before T`, over a fixed set of
predicates combined by "and" (the minimum of their margins). Each predicate is a built-in
quantity against a threshold, and its margin is signed, in the quantity's unit: positive where
it holds. No nesting. A requirement's robustness over a run is the minimum of its step margins
for `always`, the maximum up to T for `eventually`; the run fails it at robustness <= 0.

    from scensim import requirements, truth
    traces = truth.load(run_dir)
    req = requirements.parse("no_contact")                   # a catalogue name
    req = requirements.parse({"name": "keep_3m", "always": ["gap > 3"]})
    requirements.robustness(req, traces, map_dir=None)       # float
    requirements.margins(req, traces)                        # [(sim_time, margin)] per frame

The catalogue (requirements.yaml) names `no_contact`, `ttc_min`, `in_lane`, `comfort_decel`
(quality) and `reach_goal`. A dict naming a catalogue entry with `args` sets that entry's
arguments (`{"name": "reach_goal", "args": {"goal": [x, y]}}`). Without one, the run's goal is
used: the WorldPosition of the ego's Init AcquirePositionAction (`scenario_goal`, #343).

The built-in quantities, measured on the ego's box (`truth.boxes`: the declared box at the
simulator's pose):

- `gap`: the minimum over the other entities of `gap_geometry.signed_distance`, box to box, m
  (+inf with no other entity: nothing to touch). `no_contact`'s robustness is `truth.closest`'s
  gap. Robustness is not clipped here; the claim's gate clips robustness / scale to its own
  bound (scensim_sampler.gates, GATE_CLIP).
- `ttc`: per other entity, the gap over the closing speed, the closing speed from consecutive
  frames' box centres over sim_time; +inf where not closing (no previous frame, or the centres
  not getting closer), or where the other is not on the shared path: its centre ahead of the
  ego along the ego's heading and in the lanelet holding the ego's centre or one following
  it. The minimum over the others, clipped at `cap_s`. A closing entity ahead needs the map
  (`map_dir`); one not closing, or behind, does not.
- `lane_margin`: the minimum over the ego box's corners of the signed distance to the left and
  right bounds of the lanelet holding the ego's centre, m, positive inside. The lanelet's ends
  are not edges. A box straddling a bound has a negative margin, so `in_lane` fails a
  deliberate lane change by design: a claim over lane changes declares no `in_lane`. An ego
  whose centre is in no lanelet has minus its centre's distance to the nearest one.
- `ax`: the ego's longitudinal acceleration, from consecutive frames' measured velocity
  projected on its heading, m/s^2 (none on a frame without a previous one).
- `goal_distance`: the distance from the ego box's centre to the goal (`args.goal`, [x, y]), m.

`map_dir` is a Lanelet2 map directory (exported through `scensim_batch.map_export`, which needs
lanelet2) or a file that export wrote.
"""
import json
import math
import re
from dataclasses import dataclass, field, replace
from pathlib import Path

from scensim import truth

TEMPORALS = ("always", "eventually")
KINDS = ("safety", "quality")
OPS = (">", ">=", "<", "<=")
QUANTITIES = ("gap", "ttc", "lane_margin", "ax", "goal_distance")
CATALOGUE = Path(__file__).with_name("requirements.yaml")


class RequirementError(ValueError):
    """A requirement that cannot be parsed or evaluated, named."""


@dataclass(frozen=True)
class Predicate:
    quantity: str
    op: str
    threshold: float
    args: dict = field(default_factory=dict)

    def margin(self, value):
        return value - self.threshold if self.op in (">", ">=") else self.threshold - value


@dataclass(frozen=True)
class Requirement:
    name: str
    kind: str
    temporal: str
    predicates: tuple
    horizon_s: object      # float | None: `eventually ... before T`, T from the first frame
    scale: float


# --- parsing ------------------------------------------------------------------------------

_PRED = re.compile(r"^\s*([a-z_]+)\s*(>=|<=|>|<)\s*(\S+)\s*$")


def _predicate(p, where):
    if isinstance(p, str):
        m = _PRED.match(p)
        if not m:
            raise RequirementError(f"{where}: {p!r} is not '<quantity> <op> <threshold>'")
        q, op, th = m.group(1), m.group(2), m.group(3)
        args = {}
    elif isinstance(p, dict):
        if any(k in p for k in TEMPORALS):
            raise RequirementError(f"{where}: nesting {sorted(k for k in TEMPORALS if k in p)} "
                                   "inside a requirement is not supported")
        q, op, th, args = p.get("quantity"), p.get("op"), p.get("threshold"), p.get("args", {})
    else:
        raise RequirementError(f"{where}: a predicate is a string or a mapping, not {p!r}")
    if q not in QUANTITIES:
        raise RequirementError(f"{where}: unknown quantity {q!r} (built in: "
                               f"{', '.join(QUANTITIES)})")
    if op not in OPS:
        raise RequirementError(f"{where}: unknown comparison {op!r}")
    try:
        th = float(th)
    except (TypeError, ValueError):
        raise RequirementError(f"{where}: threshold {th!r} is not a number")
    if not isinstance(args, dict):
        raise RequirementError(f"{where}: args must be a mapping")
    return Predicate(q, op, th, dict(args))


def _formula(spec, name):
    temporals = [k for k in TEMPORALS if k in spec]
    if len(temporals) != 1:
        raise RequirementError(f"{name}: exactly one top-level 'always' or 'eventually', "
                               f"not {temporals or 'none'}")
    temporal = temporals[0]
    body = spec[temporal]
    if isinstance(body, dict):
        if any(k in body for k in TEMPORALS):
            raise RequirementError(f"{name}: nesting ({temporal} over "
                                   f"{[k for k in TEMPORALS if k in body][0]}) is not supported")
        body = [body]
    if isinstance(body, str):
        body = [body]
    if not isinstance(body, list) or not body:
        raise RequirementError(f"{name}: {temporal} takes a list of predicates")
    preds = tuple(_predicate(p, f"{name}.{temporal}[{i}]") for i, p in enumerate(body))
    horizon = spec.get("before")
    if horizon is not None:
        if temporal != "eventually":
            raise RequirementError(f"{name}: 'before' belongs to 'eventually'")
        horizon = float(horizon)
    kind = spec.get("kind", "safety")
    if kind not in KINDS:
        raise RequirementError(f"{name}: kind {kind!r} is not one of {', '.join(KINDS)}")
    scale = float(spec.get("scale", 1.0))
    if not scale > 0:
        raise RequirementError(f"{name}: scale must be positive")
    return Requirement(name, kind, temporal, preds, horizon, scale)


def _with_args(req, args):
    if not isinstance(args, dict):
        raise RequirementError(f"{req.name}: args must be a mapping")
    preds = tuple(replace(p, args={**p.args, **args}) for p in req.predicates)
    return replace(req, predicates=preds)


_CATALOGUE = None


def catalogue() -> dict:
    """The named requirements of requirements.yaml: {name: Requirement}."""
    global _CATALOGUE
    if _CATALOGUE is None:
        import yaml
        doc = yaml.safe_load(CATALOGUE.read_text())
        _CATALOGUE = {name: _formula(spec, name) for name, spec in doc["requirements"].items()}
    return dict(_CATALOGUE)


def parse(spec) -> Requirement:
    """A catalogue name, a catalogue name with `args`, or a one-level formula:
    {name, kind?, scale?, always|eventually: [predicate, ...], before?}, a predicate being
    '<quantity> <op> <threshold>' or {quantity, op, threshold, args?}."""
    cat = catalogue()
    if isinstance(spec, str):
        if spec not in cat:
            raise RequirementError(f"unknown requirement {spec!r} (catalogue: "
                                   f"{', '.join(sorted(cat))})")
        return cat[spec]
    if not isinstance(spec, dict):
        raise RequirementError(f"a requirement is a name or a mapping, not {spec!r}")
    name = spec.get("name", "formula")
    if not any(k in spec for k in TEMPORALS):
        if name not in cat:
            raise RequirementError(f"unknown requirement {name!r} (catalogue: "
                                   f"{', '.join(sorted(cat))})")
        return _with_args(cat[name], spec.get("args", {}))
    return _formula(spec, name)


# --- the map ------------------------------------------------------------------------------

_MAPS = {}


def _lanelets(map_dir):
    if map_dir is None:
        return None
    p = Path(map_dir)
    key = str(p.resolve())
    if key not in _MAPS:
        if p.is_file():
            doc = json.loads(p.read_text())
        else:
            from scensim_batch import map_export
            doc = map_export.export(p)
        _MAPS[key] = {int(k): v for k, v in doc["lanelets"].items()}
    return _MAPS[key]


def _polygon(ll):
    return [tuple(q[:2]) for q in ll["left_bound"]] + [tuple(q[:2]) for q in
                                                     reversed(ll["right_bound"])]


def _inside(poly, x, y):
    hit = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def _containing(lanelets, x, y):
    return [i for i, ll in lanelets.items()
            if ll.get("subtype") != "crosswalk" and _inside(_polygon(ll), x, y)]


def _side(bound, x, y):
    """The signed distance of (x, y) to the polyline `bound`, positive on its left (looking
    along the bound), from its nearest segment, the end segments extended."""
    best = None
    pts = [tuple(q[:2]) for q in bound]
    n = len(pts) - 1
    for k, ((x1, y1), (x2, y2)) in enumerate(zip(pts, pts[1:])):
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 == 0:
            continue
        t = ((x - x1) * dx + (y - y1) * dy) / l2
        tc = max(0.0 if k > 0 else -math.inf, min(1.0 if k < n - 1 else math.inf, t))
        px, py = x1 + tc * dx, y1 + tc * dy
        d = math.hypot(x - px, y - py)
        cross = dx * (y - y1) - dy * (x - x1)
        signed = d if cross >= 0 else -d
        if best is None or d < abs(best):
            best = signed
    if best is None:
        raise RequirementError("a lanelet bound with no length")
    return best


def _polygon_distance(poly, x, y):
    best = math.inf
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / l2))
        best = min(best, math.hypot(x - (x1 + t * dx), y - (y1 + t * dy)))
    return best


def _lane_margin(lanelets, box):
    ids = _containing(lanelets, box.cx, box.cy)
    if not ids:     # off every lanelet: out of lane by at least the centre's distance to one
        return -min(_polygon_distance(_polygon(ll), box.cx, box.cy)
                    for ll in lanelets.values() if ll.get("subtype") != "crosswalk")
    best = None
    for i in ids:
        ll = lanelets[i]
        m = min(min(-_side(ll["left_bound"], x, y), _side(ll["right_bound"], x, y))
                for x, y in box.corners())
        best = m if best is None else max(best, m)
    return best


# --- the quantities -----------------------------------------------------------------------

def _gg():
    return truth._module("gap_geometry")


def _steps(traces):
    """Per frame with the ego's box: (trace, frame, ego name, boxes, previous (frame, boxes) of
    the same episode or None)."""
    for t in traces:
        egos = [h.name for h in t.headers if h.kind == "ego"]
        if not egos:
            continue
        ego, prev = egos[0], None
        for f in t.frames:
            b = truth.boxes(t, f)
            if ego not in b:
                continue
            yield t, f, ego, b, prev
            prev = (f, b)


def _speed(f, ego):
    s = f.entities[ego]
    if s.velocity is None or s.sim_pose is None:
        return None
    vx, vy = s.velocity[0], s.velocity[1]
    yaw = s.sim_pose.yaw
    return vx * math.cos(yaw) + vy * math.sin(yaw)


def _shared(lanelets, ego_box, other_box):
    ux, uy = math.cos(ego_box.yaw), math.sin(ego_box.yaw)
    if (other_box.cx - ego_box.cx) * ux + (other_box.cy - ego_box.cy) * uy <= 0:
        return False                                         # behind, or beside
    if lanelets is None:
        raise RequirementError("ttc: an entity closing ahead needs the map (map_dir) for the "
                               "shared-path test")
    mine = set(_containing(lanelets, ego_box.cx, ego_box.cy))
    path = mine | {n for i in mine for n in lanelets[i].get("following") or []}
    return bool(path & set(_containing(lanelets, other_box.cx, other_box.cy)))


def _value(p, step, lanelets):
    t, f, ego, b, prev = step
    me = b[ego]
    if p.quantity == "gap":
        gg = _gg()
        ds = [gg.signed_distance(me, box) for n, box in b.items() if n != ego]
        return min(ds) if ds else math.inf
    if p.quantity == "ttc":
        cap = float(p.args.get("cap_s", math.inf))
        best = math.inf
        gg = _gg()
        for n, box in b.items():
            if n == ego:
                continue
            ttc = math.inf
            if prev is not None and n in prev[1] and ego in prev[1]:
                pf, pb = prev
                dt = f.sim_time - pf.sim_time
                d0 = math.hypot(pb[n].cx - pb[ego].cx, pb[n].cy - pb[ego].cy)
                d1 = math.hypot(box.cx - me.cx, box.cy - me.cy)
                closing = (d0 - d1) / dt if dt > 0 else 0.0
                if closing > 0 and _shared(lanelets, me, box):
                    ttc = max(gg.signed_distance(me, box), 0.0) / closing
            best = min(best, ttc)
        return min(best, cap)
    if p.quantity == "lane_margin":
        if lanelets is None:
            raise RequirementError("lane_margin needs the map (map_dir)")
        return _lane_margin(lanelets, me)
    if p.quantity == "ax":
        if prev is None:
            return None
        pf = prev[0]
        v0, v1 = _speed(pf, ego), _speed(f, ego)
        dt = f.sim_time - pf.sim_time
        if v0 is None or v1 is None or dt <= 0:
            return None
        return (v1 - v0) / dt
    if p.quantity == "goal_distance":
        goal = p.args.get("goal")
        if goal is None:
            raise RequirementError("goal_distance needs args.goal ([x, y]): the run's goal")
        return math.hypot(me.cx - float(goal[0]), me.cy - float(goal[1]))
    raise RequirementError(f"unknown quantity {p.quantity!r}")


# --- margins and robustness ---------------------------------------------------------------

def margins(req, traces, map_dir=None) -> list:
    """[(sim_time, margin)] per frame with the ego's box: the minimum over the requirement's
    predicates of their signed margins (a frame where none is defined, `ax`'s first, is left
    out)."""
    lanelets = _lanelets(map_dir)
    out, seen = [], False
    for step in _steps(traces):
        seen = True
        ms = []
        for p in req.predicates:
            v = _value(p, step, lanelets)
            if v is not None:
                ms.append(p.margin(v))
        if ms:
            out.append((step[1].sim_time, min(ms)))
    if not seen:
        raise RequirementError("no ego frames")
    return out


def robustness(req, traces, map_dir=None) -> float:
    """The trace's robustness: the minimum of the step margins for `always`; for `eventually`
    the maximum over the frames up to `horizon_s` after the first (all, without one)."""
    ms = margins(req, traces, map_dir=map_dir)
    if not ms:
        raise RequirementError(f"{req.name}: no frame where it is defined")
    if req.temporal == "always":
        return min(m for _, m in ms)
    t0 = ms[0][0]
    within = [m for t, m in ms if req.horizon_s is None or t - t0 <= req.horizon_s + 1e-9]
    return max(within)


# --- a run's set: resolution and its result block (testing framework T2) -------------------

SCENARIO_PROPERTY = "scensim.requirements"


@dataclass(frozen=True)
class Resolved:
    """A run's requirements: the scenario's names with the suite's entries over them (by
    name), in that order; the set's sha256; and each override, {name, scenario, suite}, both
    formulas in `spec_of`'s form."""
    requirements: tuple
    sha256: str
    overrides: list


def spec_of(req) -> dict:
    """A requirement as the one-level formula `parse` reads back to the same requirement."""
    d = {"name": req.name, "kind": req.kind, "scale": req.scale,
         req.temporal: [{"quantity": p.quantity, "op": p.op, "threshold": p.threshold,
                         "args": dict(p.args)} for p in req.predicates]}
    if req.horizon_s is not None:
        d["before"] = req.horizon_s
    return d


def scenario_names(scenario_path) -> list:
    """The catalogue names a scenario declares: its FileHeader property
    `scensim.requirements`, comma separated; [] without one."""
    import xml.etree.ElementTree as ET
    try:
        root = ET.parse(str(scenario_path)).getroot()
    except (ET.ParseError, OSError):
        return []
    for prop in root.iter("Property"):
        if prop.get("name") == SCENARIO_PROPERTY:
            return [n.strip() for n in (prop.get("value") or "").split(",") if n.strip()]
    return []


def _ego_names(root) -> set:
    """The scenario's egos as SSv2 has them (the truth trace's kind "ego"): an Autoware
    controller or the property isEgo."""
    out = set()
    for obj in root.iter("ScenarioObject"):
        for c in obj.iter("Controller"):
            if (c.get("name") or "").lower() == "autoware" or any(
                    p.get("name") == "isEgo" and (p.get("value") or "").lower() == "true"
                    for p in c.iter("Property")):
                out.add(obj.get("name"))
    return out


def scenario_goal(scenario_path, parameters=None):
    """The run's goal ([x, y]) for `resolve` (#343): the WorldPosition of the ego's Init
    RoutingAction/AcquirePositionAction, `$name` values read from the scenario's
    ParameterDeclarations with the run's `parameters` over them; None when the scenario gives
    the ego no such goal (another position kind needs the map, and is not read here)."""
    import xml.etree.ElementTree as ET
    try:
        root = ET.parse(str(scenario_path)).getroot()
    except (ET.ParseError, OSError):
        return None
    params = {d.get("name"): d.get("value")
              for d in root.iterfind("ParameterDeclarations/ParameterDeclaration")}
    params.update(parameters or {})

    def value(v):
        v = (v or "").strip()
        if v.startswith("$"):
            v = str(params.get(v[1:].strip("{}"), ""))
        return float(v)

    egos = _ego_names(root)
    for private in root.iterfind("Storyboard/Init/Actions/Private"):
        if private.get("entityRef") not in egos:
            continue
        for wp in private.iterfind("PrivateAction/RoutingAction/AcquirePositionAction/"
                                   "Position/WorldPosition"):
            try:
                return [value(wp.get("x")), value(wp.get("y"))]
            except ValueError:
                return None
    return None


def _with_goal(req, goal):
    """`req` with the run's goal as args.goal of each goal_distance predicate that has none;
    new Predicate objects, never the catalogue's (they are shared)."""
    missing = [p for p in req.predicates if p.quantity == "goal_distance"
               and p.args.get("goal") is None]
    if not missing:
        return req
    if goal is None:
        raise RequirementError(f"{req.name}: goal_distance needs args.goal ([x, y]); the "
                               "suite gives none and the run has no goal")
    goal = [float(goal[0]), float(goal[1])]
    preds = tuple(replace(p, args={**p.args, "goal": goal})
                  if p.quantity == "goal_distance" and p.args.get("goal") is None else p
                  for p in req.predicates)
    return replace(req, predicates=preds)


def resolve(scenario_names, suite, goal=None) -> Resolved:
    """The run's requirements: each name the scenario declares (`scenario_names`), then each
    suite entry (a name, a name with args, or a formula, as `parse` takes them). A suite entry
    whose name the scenario declares replaces it there and is recorded as an override; any
    other is added. `goal` ([x, y]) fills args.goal where a goal_distance predicate has none;
    a requirement still without one is refused."""
    order, by = [], {}
    for n in scenario_names:
        r = parse(n)
        if r.name not in by:
            order.append(r.name)
        by[r.name] = r
    overrides = []
    for entry in suite or []:
        r = parse(entry)
        if r.name in by:
            old = by[r.name]
            if spec_of(old) != spec_of(r):
                overrides.append({"name": r.name, "scenario": spec_of(old),
                                  "suite": spec_of(r)})
        else:
            order.append(r.name)
        by[r.name] = r
    reqs = tuple(_with_goal(by[n], goal) for n in order)
    body = json.dumps([spec_of(r) for r in reqs], sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False)
    import hashlib
    return Resolved(reqs, hashlib.sha256(body.encode()).hexdigest(), overrides)


def result_block(resolved, traces, map_dir=None) -> dict:
    """result.json's `requirements`: {sha256, overrides, items: {name: {kind, robustness,
    passed}}}; a requirement that cannot be evaluated on these traces gives {kind, error}."""
    items = {}
    for r in resolved.requirements:
        try:
            rho = robustness(r, traces, map_dir=map_dir)
            items[r.name] = {"kind": r.kind, "robustness": rho, "passed": rho > 0}
        except RequirementError as e:
            items[r.name] = {"kind": r.kind, "error": str(e)}
    return {"sha256": resolved.sha256, "overrides": list(resolved.overrides), "items": items}


def block_problems(b) -> list:
    """Every way a result's `requirements` block is malformed."""
    if not isinstance(b, dict):
        return ["requirements: expected an object"]
    out = []
    sha = b.get("sha256")
    if not (isinstance(sha, str) and re.fullmatch(r"[0-9a-f]{64}", sha)):
        out.append("requirements.sha256: expected 64 hex digits")
    if not isinstance(b.get("overrides"), list) or not all(
            isinstance(o, dict) and {"name", "scenario", "suite"} <= set(o)
            for o in b.get("overrides") or []):
        out.append("requirements.overrides: expected a list of {name, scenario, suite}")
    items = b.get("items")
    if not isinstance(items, dict):
        return out + ["requirements.items: expected an object, {name: {kind, robustness, "
                      "passed}}"]
    for name, it in items.items():
        w = f"requirements.items.{name}"
        if not isinstance(it, dict) or it.get("kind") not in KINDS:
            out.append(f"{w}.kind: expected one of {', '.join(KINDS)}")
            continue
        if "error" in it:
            if not isinstance(it["error"], str):
                out.append(f"{w}.error: expected a string")
            continue
        rho = it.get("robustness")
        if not (isinstance(rho, (int, float)) and not isinstance(rho, bool)
                and not math.isnan(rho)):
            out.append(f"{w}.robustness: expected a number (+inf allowed)")
        elif it.get("passed") is not (rho > 0):
            out.append(f"{w}.passed: expected {rho > 0} (robustness {rho})")
    return out
