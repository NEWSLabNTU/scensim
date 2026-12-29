"""The compilable subset of OpenSCENARIO: which constructs a batch executor (an Isaac Lab
environment, roadmap 092 K2) can run per slot, and which only run on seats (SSv2 with a
simulator). The spec is docs/design/compilable-subset.md; this module is its table, and the
checker behind `scensim-sample compilable`.

Every element in a scenario's Storyboard and every entity's controller is classified:

- batch: compiles per slot;
- derived: compiles once rewritten (named), e.g. TimeToCollisionCondition as a distance on a
  derived parameter;
- conditional: compiles when the slot provides something (a camera and a renderer for weather,
  a batched model for a behaviour), which the verdict lists;
- seats: never batches, with the reason.

An element the table does not list is refused as "not in the subset": the table grows by
decision, not by default. "batch" is a claim until K2's adapter runs each construct and
compares it against seats (K2's acceptance).

Reads .xosc, and SSv2's YAML scenario format (read as the same XML tree). A
ParameterValueDistribution is read through to its ScenarioFile: a distribution changes values,
not constructs.
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

BATCH, DERIVED, CONDITIONAL, SEATS = "batch", "derived", "conditional", "seats"
UNIMPLEMENTED = "unimplemented"   # SSv2 does not implement it: it runs nowhere here

# containers and data: they hold the constructs, and compile when their contents do
STRUCTURE = set("""
Storyboard Init Actions Private PrivateAction Story Act ManeuverGroup Actors EntityRef Maneuver
Event Action StartTrigger StopTrigger ConditionGroup Condition ByEntityCondition
TriggeringEntities EntityCondition ByValueCondition GlobalAction UserDefinedAction
LongitudinalAction LateralAction RoutingAction Position Orientation Properties Property
ParameterDeclarations ParameterDeclaration ParameterAssignments ParameterAssignment
CatalogReference Route Waypoint SpeedActionDynamics SpeedActionTarget LaneChangeActionDynamics
LaneChangeTarget Trajectory Shape Polyline Vertex TimeReference Timing TrajectoryFollowingMode
TrajectoryRef DynamicConstraints SpeedProfileEntry InfrastructureAction TrafficSignalAction
TimeToCollisionConditionTarget RelativeLaneRange ByType EnvironmentAction Environment Weather
EntityAction
""".split())

PER_SLOT = "per slot, vectorised"
TABLE = {
    # positions and placing
    "TeleportAction": (BATCH, "a per-slot reset pose"),
    "WorldPosition": (BATCH, PER_SLOT),
    "LanePosition": (BATCH, "resolved on the world's map once per slot"),
    "RelativeWorldPosition": (BATCH, PER_SLOT),
    "RelativeObjectPosition": (BATCH, PER_SLOT),
    # motion
    "SpeedAction": (BATCH, "a speed profile per slot (step, linear, cubic)"),
    "AbsoluteTargetSpeed": (BATCH, PER_SLOT),
    "RelativeTargetSpeed": (BATCH, PER_SLOT),
    "SpeedProfileAction": (BATCH, "a speed profile per slot"),
    "LaneChangeAction": (BATCH, "a lateral profile per slot"),
    "AbsoluteTargetLane": (BATCH, PER_SLOT),
    "RelativeTargetLane": (BATCH, PER_SLOT),
    "FollowTrajectoryAction": (BATCH, "precomputed per slot"),
    "AssignRouteAction": (BATCH, "a route precomputed per slot on the world's map"),
    "AcquirePositionAction": (BATCH, "a route precomputed per slot on the world's map"),
    "RoadCondition": (BATCH, "friction as a per-slot material"),
    # conditions
    "DistanceCondition": (BATCH, PER_SLOT),
    "RelativeDistanceCondition": (BATCH, PER_SLOT),
    "RelativeClearanceCondition": (BATCH, PER_SLOT),
    "ReachPositionCondition": (BATCH, PER_SLOT),
    "SimulationTimeCondition": (BATCH, PER_SLOT),
    "TimeHeadwayCondition": (BATCH, PER_SLOT),
    "SpeedCondition": (BATCH, PER_SLOT),
    "RelativeSpeedCondition": (BATCH, PER_SLOT),
    "AccelerationCondition": (BATCH, PER_SLOT),
    "StandStillCondition": (BATCH, PER_SLOT),
    "CollisionCondition": (BATCH, "contact per slot"),
    "StoryboardElementStateCondition": (BATCH, "the storyboard's state machine per slot"),
    "ParameterCondition": (BATCH, "a parameter per slot (an integer a story sets: read each "
                                  "evaluation)"),
    "TimeToCollisionCondition": (DERIVED, "SSv2 implements it only partly",
                                 "write it as a DistanceCondition on a parameter the sampler "
                                 "derives (speed x time to collision; scenario-description.md CS1)"),
    # signals
    "TrafficSignalStateAction": (BATCH, "a per-slot signal state"),
    "TrafficSignalControllerAction": (BATCH, "a per-slot signal phase"),
    # the environment: what the slot's sensors see
    "TimeOfDay": (CONDITIONAL, "a slot camera (illumination), and its render time"),
    "Fog": (CONDITIONAL, "a slot camera, and a renderer with fog per slot"),
    "Precipitation": (CONDITIONAL, "a slot camera or lidar model with precipitation per slot"),
    "Sun": (CONDITIONAL, "a slot camera (sun position), and its render time"),
    "Wind": (CONDITIONAL, "a wind force model per slot"),
    "DomeFile": (CONDITIONAL, "a slot camera (a sky dome), and its render time"),
    "DomeImage": (CONDITIONAL, "a slot camera (a sky dome), and its render time"),
    # entities that come and go (092 section 13)
    "AddEntityAction": (BATCH, "a per-slot presence mask: absent until added, at a World or "
                               "Lane position"),
    "DeleteEntityAction": (BATCH, "a per-slot presence mask: absent once deleted"),
    # seats only
    "ParameterAction": (BATCH, "sets an integer parameter per slot mid-run (SetAction only)"),
    "SetAction": (BATCH, "sets an integer parameter per slot mid-run"),
    "ModifyAction": (SEATS, "modifies a parameter mid-run"),
    "AddValue": (SEATS, "modifies a parameter mid-run"),
    "Rule": (SEATS, "modifies a parameter mid-run"),
    "ParameterSetAction": (BATCH, "sets an integer parameter per slot mid-run"),
    "ParameterModifyAction": (SEATS, "modifies a parameter mid-run"),
    "ControllerAction": (SEATS, "swaps or overrides a pilot mid-run"),
    "AssignControllerAction": (SEATS, "assigns a pilot mid-run"),
    "OverrideControllerValueAction": (SEATS, "overrides an external pilot's pedals or steering"),
    "ActivateControllerAction": (SEATS, "switches a pilot's lateral or longitudinal control"),
    "VisibilityAction": (SEATS, "changes what an external pilot's sensors see"),
}
for _t in ("Brake", "Throttle", "Clutch", "Gear", "ParkingBrake", "SteeringWheel"):
    TABLE[_t] = (SEATS, "overrides an external pilot's controls")

# What SSv2's support table lists as unimplemented: no seats run can execute it, so none can check
# a batch run of it either (K2's acceptance). Refused by name, for both.
NOT_IN_SSV2 = ("SSv2 does not implement it (its OpenSCENARIO support table), so no seats run "
               "executes it and no batch run of it can be checked against one")
for _t in ("LaneOffsetAction", "LaneOffsetActionDynamics", "LaneOffsetTarget",
           "AbsoluteTargetLaneOffset", "RelativeTargetLaneOffset", "RelativeLanePosition",
           "TraveledDistanceCondition"):
    TABLE[_t] = (UNIMPLEMENTED, NOT_IN_SSV2)

# "batch" constructs the batch executor (scensim_batch, roadmap 092 K2) does not run yet: a
# scenario using one compiles only if the executor provides it, which it does not, so
# scensim_batch's compile refuses it by name rather than the checker passing what the executor
# refuses. scensim_batch's tests hold this set and the executor's implemented set (storyboard.py
# IMPLEMENTED) to every "batch" row and command, with none in both.
EXECUTOR_PENDING_REASON = "batch executor pending (scensim_batch does not run it yet)"
EXECUTOR_PENDING = frozenset("""
RoadCondition
""".split())

# The ego's routing under --ego policy is the policy's task, not an action the batch executes:
# scensim_batch compiles it into the slot's route goal (the route, the goal pose, progress and
# goal reached in the observation), so it is not pending for the ego (133). Another entity's
# routing executes, and is pending. The ego's FollowTrajectoryAction would drive the ego,
# overriding the policy: refused.
EGO_GOAL = frozenset(("AcquirePositionAction", "AssignRouteAction"))
EGO_GOAL_REASON = "the policy's task: the slot's route goal (route, goal pose, progress)"
EGO_TRAJECTORY_REASON = ("it drives the ego along a trajectory, overriding the batch's policy; "
                         "run it on seats, or give the policy the route instead")
# actions that drive the ego themselves, overriding the policy: refused under --ego policy
EGO_OVERRIDES = {"FollowTrajectoryAction": EGO_TRAJECTORY_REASON,
                 "LaneChangeAction": ("it steers the ego into another lane, overriding the "
                                      "batch's policy; run it on seats")}

# CustomCommandAction types
COMMANDS = {
    "exitSuccess": (BATCH, "the slot's end, success"),
    "exitFailure": (BATCH, "the slot's end, failure"),
    "scensim.fault": (BATCH, "a fault as a per-slot tensor mask (scenario-description.md CS4)"),
    "scensim.door": (SEATS, "a car's door, opened through the world server (scensim #387); the "
                            "batch has no doors: run it on seats"),
    ":": (BATCH, "does nothing"),
    "test": (BATCH, "logs its parameters and ends (SSv2's TestCommand); the batch logs them per "
                    "slot"),
}

# world knobs (ParameterDeclarations named world.<knob>, bound by the world interface)
WORLD_KNOBS = {
    "surface": (BATCH, "friction as a per-slot material"),
    "zone_layout": (BATCH, "a prop set, instanced per slot"),
    "illumination": (CONDITIONAL, "a slot camera (illumination), and its render time"),
    "weather": (CONDITIONAL, "a slot camera, and a renderer that supports it per slot"),
    "fog": (CONDITIONAL, "a slot camera, and a renderer with fog per slot"),
}
UNKNOWN_KNOB = (CONDITIONAL, "the world supports this knob per slot")
# issue 245: a knob whose testbench values are prop layouts (`{layout: <name>}`, or nothing),
# placed per slot by the batch at seats' own placements (scensim.layouts), when the ego is
# played back from truth; a batched policy's car would meet boxes with no rigid body, and its
# sensors nothing
LAYOUT_KNOB = (BATCH, "a prop layout: seats' placements, as props per slot (issue 245)")
LAYOUT_KNOB_POLICY = (SEATS, "a prop layout under a batched policy: its props are boxes the "
                             "verdict reads, with no physical contact for the policy's car and "
                             "nothing a sensor sees (issue 245); run it on seats")


# issue 301: a knob whose testbench values set zones of the surface map (`{zones: {...}}`, or
# nothing), carried per slot in its Init road condition as seats writes them (scensim.zones)
ZONE_KNOB = (BATCH, "zones of the surface map, per slot in the Init road condition (issue 301)")


def is_zone_knob(decl) -> bool:
    """Whether a testbench knob declaration (world.knobs.<knob>) sets zones: not a profile, and
    every value nothing or exactly `{zones: {...}}`, one at least zones."""
    if not isinstance(decl, dict) or decl.get("profile") is True:
        return False
    values = decl.get("values")
    if not isinstance(values, dict) or not values:
        return False
    named = 0
    for m in values.values():
        if m is None:
            continue
        if not (isinstance(m, dict) and set(m) == {"zones"} and isinstance(m["zones"], dict)
                and m["zones"]):
            return False
        named += 1
    return named > 0


def is_layout_knob(decl) -> bool:
    """Whether a testbench knob declaration (world.knobs.<knob>) is a prop layout: not a
    profile, and every value nothing or exactly `{layout: <name>}`, one at least a layout."""
    if not isinstance(decl, dict) or decl.get("profile") is True:
        return False
    values = decl.get("values")
    if not isinstance(values, dict) or not values:
        return False
    named = 0
    for m in values.values():
        if m is None:
            continue
        if not (isinstance(m, dict) and set(m) == {"layout"} and isinstance(m["layout"], str)
                and m["layout"]):
            return False
        named += 1
    return named > 0
PILOT_PARAM = "pilot.* parameters go to the batch's policy as observation inputs"

# issue 244: the bindings that reach only the ego's inputs: its pilot's map, what its cameras
# see, its pilot's own parameters. With the ego played back from the seats truth (ego="truth",
# agreement_run --ego-from-truth only) they cannot change what the batch simulates, so they
# are played back, listed by name, not refused. name -> (a regex a reader of it would contain,
# why it is the ego's alone); scensim_batch's test_ego_truth_inputs checks that no batch model
# or NPC reads one, so a future reader sends it back to refused.
EGO_INPUTS = {
    "scensim.pilot_map": (r"pilot_map", "the pilot's map variant: only the ego's stack loads it"),
    "knob illumination": (r"illumination", "the light: what the ego's cameras see"),
    "TimeOfDay": (r"TimeOfDay", "the time of day: what the ego's cameras see"),
    "pilot.*": (r"[\"']pilot\.", "the ego pilot's own parameters"),
}
EGO_MODES = ("policy", "seats", "truth")
# scensim #53: of EGO_INPUTS, those only a camera reads. A batch ego with no camera
# (check(camera=False): the batch's point mass) cannot see them, so they are played back for it
# as for the ego from the truth, named in the verdict, instead of needing a slot camera.
CAMERA_INPUTS = ("knob illumination", "TimeOfDay")
NO_CAMERA = "the ego has no camera"

EGO_POLICY = ("compiles with the ego replaced by the batch's policy; the scenario's own "
              "autopilot does not run in a batch")


class SubsetError(ValueError):
    pass


# --- reading --------------------------------------------------------------------------------

def _element(tag, value):
    """SSv2's YAML scenario format as the XML tree: mappings are elements, scalars attributes,
    lists repeated elements."""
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


def read(path):
    """`(root, scenario path)`: the scenario's OpenSCENARIO tree, a distribution read through."""
    path = Path(path)
    try:
        if path.suffix in (".yaml", ".yml"):
            data = yaml.safe_load(path.read_text())
            if not isinstance(data, dict) or "OpenSCENARIO" not in data:
                raise SubsetError(f"{path}: no OpenSCENARIO: at the top")
            root = _element("OpenSCENARIO", data["OpenSCENARIO"])
        else:
            root = ET.parse(path).getroot()
    except (OSError, yaml.YAMLError, ET.ParseError) as e:
        raise SubsetError(f"{path}: {e}") from None
    pvd = root.find("ParameterValueDistribution")
    if pvd is not None:
        sf = pvd.find("ScenarioFile")
        if sf is None or not sf.get("filepath"):
            raise SubsetError(f"{path}: a distribution without a ScenarioFile")
        return read(path.parent / sf.get("filepath"))
    return root, path


# an entity's class and model: a parameter there changes the entity's asset per sample (093 D7
# gap 6), which a batch can vary only with an asset for each value in every slot
CLASS_ATTRIBUTES = {
    "Vehicle": ("vehicleCategory", "name", "model3d"),
    "Pedestrian": ("pedestrianCategory", "model", "name", "model3d"),
    "MiscObject": ("miscObjectCategory", "name", "model3d"),
    "CatalogReference": ("catalogName", "entryName"),
}
PER_SLOT_ASSETS = ("per-slot assets: the entity's class and model for each value, in every slot "
                   "(on seats, the simulator's model for the value, chosen per run)")


def _parameter(value):
    """The parameter a `$name` (or `${name}`) attribute names, else None."""
    v = str(value or "").strip()
    if not v.startswith("$") or len(v) < 2:
        return None
    return v[2:-1] if v.startswith("${") and v.endswith("}") else v[1:]


def distribution_values(path):
    """{parameter: [values]} that a distribution file gives each parameter it can list: a
    DistributionSet's or a ProbabilityDistributionSet's elements, or a joint model's categorical
    values and constants. {} for a
    scenario file, or a parameter the distribution draws from a continuous base."""
    path = Path(path)
    try:
        root = ET.parse(path).getroot() if path.suffix not in (".yaml", ".yml") else None
    except (OSError, ET.ParseError):
        return {}
    pvd = None if root is None else root.find("ParameterValueDistribution")
    if pvd is None:
        return {}
    out = {}
    for tag, holder in (("DeterministicSingleParameterDistribution", "DistributionSet"),
                        ("StochasticDistribution", "ProbabilityDistributionSet")):
        for d in pvd.iter(tag):
            vals = [e.get("value") for h in d.findall(holder) for e in h.findall("Element")]
            if d.get("parameterName") and vals:
                out[d.get("parameterName")] = vals
    for u in pvd.iter("UserDefinedDistribution"):
        if u.get("type") != "scensim.sampler:joint" or not (u.text or "").strip():
            continue
        try:
            model = yaml.safe_load((path.parent / u.text.strip()).read_text()) or {}
        except (OSError, yaml.YAMLError):
            continue
        for var in model.get("variables") or []:
            if not isinstance(var, dict) or not var.get("name"):
                continue
            if isinstance(var.get("categorical"), dict):
                out[var["name"]] = [str(k) for k in var["categorical"]]
            elif "constant" in var:
                out[var["name"]] = [str(var["constant"])]
    return out


def _entity_class(obj, where, v, declared, values):
    """A parameter in the entity's class or model attributes: conditional on per-slot assets,
    naming the parameter and its values (093 D7 gap 6)."""
    for tag, attrs in CLASS_ATTRIBUTES.items():
        for el in obj.iter(tag):
            for attr in attrs:
                name = _parameter(el.get(attr))
                if name is None:
                    continue
                if name in values:
                    vals = "values " + ", ".join(values[name])
                elif name in declared:
                    vals = f"drawn per sample, declared {declared[name]!r}"
                else:
                    vals = "not declared"
                v.add(CONDITIONAL, f"{where}/{tag}/@{attr}",
                      f"{tag} {attr} ${name} ({vals})", PER_SLOT_ASSETS)


# a vehicle that never moves (scenario-description.md 2a, gap 4): its controller says
# scensim.static = true and SSv2's own maxSpeed = 0, so SSv2 keeps it at rest on seats and a batch
# makes it a prop; no motion action may name it
STATIC = "scensim.static"
MOTION = {"SpeedAction", "SpeedProfileAction", "LaneChangeAction", "LaneOffsetAction",
          "FollowTrajectoryAction", "AssignRouteAction", "AcquirePositionAction",
          "LateralDistanceAction", "LongitudinalDistanceAction"}
# SSv2's isBlind (the interpreter sends see_around = not isBlind): FollowLane then skips every
# check that reads another entity (right of way, the front entity, traffic-light and stop lines,
# conflicting entities), so a blind vehicle needs lane following alone (093 gap 5)
BLIND = "isBlind"
DEFAULT_REASON = ("a batched model of SSv2's default traffic behaviour (lane following, "
                  "stopping for obstacles)")
BLIND_REASON = ("a batched model of SSv2's lane following alone (isBlind: see_around off, "
                "nothing that reads other entities)")
STATIC_REASON = ("SSv2's default vehicle at its controller's maxSpeed 0, as seats runs it "
                 "(velocity limit and behaviour max_speed 0): it never moves, and other "
                 "vehicles and conditions read it as any vehicle (092 K2.3)")


def _true(value):
    return str(value).strip().lower() == "true"


# 092 K8 gap 3 (scenario-description.md section 2a, item 3): an optional entity, absent where
# its boolean parameter is false: SSv2 never adds it (seats: its Init Privates dropped), the
# batch masks it (section 13's presence masks)
PRESENT = "scensim.present"
PRESENT_REASON = "a per-slot presence mask (section 13's): absent where the parameter is false"
PRESENT_KINDS = ("Vehicle", "Pedestrian", "MiscObject")


def present_property(obj):
    """The `scensim.present` Property of a ScenarioObject's own Vehicle, Pedestrian or
    MiscObject, or None."""
    for kind in PRESENT_KINDS:
        for p in obj.findall(f"{kind}/Properties/Property"):
            if p.get("name") == PRESENT:
                return p
    return None


def _present(root, obj, where, v, types):
    """The checker's rules on an optional entity (roadmap 092, "K8 gap 3")."""
    p = present_property(obj)
    if p is None:
        return
    name = obj.get("name")
    here = f"{where}/.../Property[@name='{PRESENT}']"
    value = (p.get("value") or "").strip()

    def refuse(at, what, reason):
        v.add(UNIMPLEMENTED, at, what, f"{PRESENT}: {reason}")

    if name in v.egos:
        refuse(here, f"{PRESENT} on {name!r}", "not on the ego (the batch's policy is in every "
                                                "slot; seats' autopilot is always spawned)")
        return
    if not value.startswith("$"):
        refuse(here, f"{PRESENT} = {value!r}", "its value is a $<parameter> declared boolean")
        return
    if types.get(value[1:]) != "boolean":
        refuse(here, f"{PRESENT} = {value!r}", f"the parameter {value[1:]!r} must be declared "
                                                "boolean")
        return
    init = [pr for pr in root.findall("Storyboard/Init/Actions/Private")
            if pr.get("entityRef") == name]
    if not any(pr.find("PrivateAction/TeleportAction") is not None for pr in init):
        refuse(here, f"{PRESENT} on {name!r}", f"{name!r} has no Init TeleportAction, so there "
                                                "is nothing to leave out")
    for ea in root.iterfind("Storyboard/Story//EntityAction"):
        if ea.get("entityRef") != name:
            continue
        for tag in ("AddEntityAction", "DeleteEntityAction"):
            if ea.find(tag) is not None:
                refuse(f"/OpenSCENARIO/Storyboard/.../EntityAction[@entityRef='{name}']",
                       f"{tag} on {name!r}", "an Add or Delete on an optional entity (two "
                                             "presence sources are not modelled)")
    for el in root.iterfind("Storyboard/Init//*"):
        if el.get("entityRef") == name and el.tag.startswith("Relative") and \
                el.tag.endswith("Position"):
            refuse(f"/OpenSCENARIO/Storyboard/Init/.../{el.tag}[@entityRef='{name}']",
                   f"{el.tag} relative to {name!r}",
                   "an Init position relative to an optional entity (SSv2 fails on it where "
                   "the entity is never added; the batch would place it silently)")
    v.add(BATCH, here, PRESENT, PRESENT_REASON)


# --- checking -------------------------------------------------------------------------------

class Verdict:
    def __init__(self, path):
        self.path = str(path)
        self.refusals, self.conditions, self.notes, self.counts = [], [], [], {}
        self.static = set()
        self.ego_truth = False       # the ego played back from the seats truth (issue 244)
        self.no_camera = False       # a batch ego with no camera (scensim #53)
        self.played_back = []        # the ego's inputs, played back: [{binding, construct, at, why}]

    def add(self, cls, where, what, reason, fix=None, ego_input=None):
        blind = self.no_camera and ego_input in CAMERA_INPUTS
        if ego_input is not None and (self.ego_truth or blind):
            why = EGO_INPUTS[ego_input][1]
            self.counts["played_back"] = self.counts.get("played_back", 0) + 1
            self.played_back.append({"binding": ego_input, "construct": what, "at": where,
                                     "why": f"{NO_CAMERA}: {why}" if blind and not self.ego_truth
                                     else why})
            return
        self.counts[cls] = self.counts.get(cls, 0) + 1
        if cls in (SEATS, DERIVED, UNIMPLEMENTED, "unlisted"):
            self.refusals.append({"class": cls, "construct": what, "at": where,
                                  "reason": reason, "fix": fix})
        elif cls == CONDITIONAL:
            c = f"{what}: {reason}"
            if c not in self.conditions:
                self.conditions.append(c)

    @property
    def compiles(self):
        return not self.refusals

    def line(self):
        if self.refusals:
            r = self.refusals[0]
            fix = f"; fix: {r['fix']}" if r["fix"] else ""
            more = (f" (and {len(self.refusals) - 1} more)" if len(self.refusals) > 1 else "")
            return f"refused: {r['construct']} at {r['at']} ({r['reason']}{fix}){more}"
        ego = EGO_POLICY in self.notes
        s = EGO_POLICY if ego else "compiles"
        rest = [n for n in self.notes if n != EGO_POLICY]
        if rest:
            s += "; " + "; ".join(rest)
        if self.conditions:
            s += "; compiles only if: " + "; ".join(self.conditions)
        return s

    def to_dict(self):
        return {"scenario": self.path, "compiles": self.compiles, "verdict": self.line(),
                "refusals": self.refusals, "conditions": self.conditions, "notes": self.notes,
                "counts": self.counts}


def _step(el):
    name = el.get("name")
    return f"{el.tag}[@name='{name}']" if name else el.tag


def _is_ego(obj):
    for c in obj.iter("Controller"):
        if (c.get("name") or "").lower() == "autoware":
            return True
        for p in c.iter("Property"):
            if p.get("name") == "isEgo" and str(p.get("value")).lower() == "true":
                return True
    return False


def _knob_input(knob):
    """The EGO_INPUTS name of a world knob that reaches only the ego's inputs, else None."""
    name = f"knob {knob}"
    return name if name in EGO_INPUTS else None


def _knob_class(knob, world_knobs, ego_truth):
    """(class, reason) of world knob `knob`: a prop layout (issue 245) or zones (issue 301) by
    the testbench's declaration, else by its name."""
    if is_layout_knob((world_knobs or {}).get(knob)):
        return LAYOUT_KNOB if ego_truth else LAYOUT_KNOB_POLICY
    if is_zone_knob((world_knobs or {}).get(knob)):
        return ZONE_KNOB
    return WORLD_KNOBS.get(knob, UNKNOWN_KNOB)


def check(path, ego="policy", world_knobs=None, camera=True):
    """The Verdict for one scenario file. `ego`: "policy" (the ego is the batch's policy),
    "seats" (an ego driven by an autopilot is refused) or "truth" (issue 244: the ego played
    back from a seats run's truth, agreement_run --ego-from-truth only; checked as "policy",
    except that the bindings reaching only the ego's inputs, EGO_INPUTS, are played back).
    `world_knobs`: the testbench's world.knobs, which says which knobs are prop layouts (issue
    245); without it a knob is classed by its name alone. `camera`: False for a batch ego that
    has no camera (the point mass, scensim #53): the bindings only a camera reads
    (CAMERA_INPUTS) are then played back, named in the verdict, not conditional on a slot
    camera; nothing else changes."""
    if ego not in EGO_MODES:
        raise SubsetError(f"ego is policy, seats or truth, not {ego!r}")
    if not camera and ego == "seats":
        raise SubsetError("camera=False is for a batch ego (policy or truth); a seats ego is an "
                          "autopilot with its own sensors")
    root, spath = read(path)
    v = Verdict(spath)
    v.ego_truth = ego == "truth"
    v.no_camera = not camera
    ego = "policy" if ego == "truth" else ego
    egos = {o.get("name") for o in root.findall("Entities/ScenarioObject") if _is_ego(o)}
    # an Init controller assignment (Autoware to an entity) makes it an ego too
    for pr in root.findall("Storyboard/Init/Actions/Private"):
        for c in pr.iter("Controller"):
            if (c.get("name") or "").lower() == "autoware" or any(
                    q.get("name") == "isEgo" and str(q.get("value")).lower() == "true"
                    for q in c.iter("Property")):
                egos.add(pr.get("entityRef"))
    v.egos, v.ego_mode = egos, ego
    # scensim #194: a storyboardElementRef SSv2's interpreter cannot resolve from the referring
    # element's scopes is refused by SSv2 itself, so the scenario runs nowhere
    sb_el = root.find("Storyboard")
    if sb_el is not None:
        from . import scope   # noqa: PLC0415
        for where, ref, why in scope.check(sb_el):
            if str(ref).startswith("$"):
                continue        # a parameter: resolved when its value is known
            v.add(UNIMPLEMENTED, f"/OpenSCENARIO{where}", f"storyboardElementRef {ref!r}",
                  f"SSv2 refuses it: {why} (resolved from the referring element's scopes)")
    declared = {pd.get("name"): pd.get("value")
                for pd in root.findall("ParameterDeclarations/ParameterDeclaration")}
    values = distribution_values(path)
    if len(egos) > 1 and ego == "policy":
        v.add(SEATS, "/OpenSCENARIO/Entities", f"{len(egos)} egos ({', '.join(sorted(egos))})",
              "a batch has one policy per slot; a scenario with two autopilots runs on seats")
    for pd in (root.findall("ParameterDeclarations/ParameterDeclaration")):
        name = pd.get("name") or ""
        where = f"/OpenSCENARIO/ParameterDeclarations/ParameterDeclaration[@name='{name}']"
        if name.startswith("world."):
            cls, reason = _knob_class(name[6:], world_knobs, v.ego_truth)
            v.add(cls, where, f"world knob {name[6:]}={pd.get('value')}", reason,
                  ego_input=_knob_input(name[6:]))
        elif name.startswith("pilot.") and v.ego_truth:
            v.add(BATCH, where, name, "", ego_input="pilot.*")
            v.played_back[-1]["binding"] = name
        elif name.startswith("pilot.") and PILOT_PARAM not in v.notes:
            v.notes.append(PILOT_PARAM)
    # a knob bound by property (scensim.knob.<knob> = param:<parameter>, scenario-description.md
    # section 3) is a world knob like world.<knob>
    for prop in root.findall("FileHeader/Properties/Property"):
        name = prop.get("name") or ""
        if name.startswith("scensim.knob."):
            knob = name[len("scensim.knob."):]
            where = f"/OpenSCENARIO/FileHeader/Properties/Property[@name='{name}']"
            from .profiles import is_profile
            if is_profile(prop.get("value")):
                # 092 K9: the bridge applies a profile each frame; a batch has no per-slot
                # renderer to apply one to
                v.add(SEATS, where, f"world knob {knob} as a profile",
                      "a knob profile is applied by the bridge each frame, and a batch has no "
                      "per-slot renderer for it yet")
                continue
            cls, reason = _knob_class(knob, world_knobs, v.ego_truth)
            v.add(cls, where, f"world knob {knob} (bound to {prop.get('value')})", reason,
                  ego_input=_knob_input(knob))
        elif name == "scensim.pilot_map":
            # 092 K9 (CS3): the map a pilot loads, apart from the world's; a batched policy that
            # takes a map as an observation does not exist yet (played back with the ego from
            # the seats truth, issue 244)
            v.add(SEATS, f"/OpenSCENARIO/FileHeader/Properties/Property[@name='{name}']",
                  f"the pilot's map variant (bound to {prop.get('value')})",
                  "a pilot's map variant is loaded by a seats pilot; no batched policy takes a "
                  "map yet", ego_input="scensim.pilot_map")
    types = {pd.get("name"): pd.get("parameterType")
             for pd in root.findall("ParameterDeclarations/ParameterDeclaration")}
    for obj in root.findall("Entities/ScenarioObject"):
        where = f"/OpenSCENARIO/Entities/{_step(obj)}"
        _entity_class(obj, where, v, declared, values)
        _present(root, obj, where, v, types)
        if obj.get("name") in egos:
            if ego == "seats":
                v.add(SEATS, where + "/ObjectController", "the ego's autopilot",
                      "the scenario's own autopilot (Autoware) does not run in a batch")
            elif EGO_POLICY not in v.notes:
                v.notes.append(EGO_POLICY)
            continue
        static = [c for c in obj.iter("Controller")
                  if any(p.get("name") == STATIC and _true(p.get("value"))
                         for p in c.iter("Property"))]
        if static:
            props = {p.get("name"): p.get("value") for p in static[0].iter("Property")}
            try:
                still = float(props.get("maxSpeed")) == 0.0
            except (TypeError, ValueError):
                still = False
            if not still:
                raise SubsetError(
                    f"{spath}: {obj.get('name')} is {STATIC} but its controller's maxSpeed is "
                    f"{props.get('maxSpeed')!r}: SSv2 holds an entity at rest only by "
                    f"<Property name=\"maxSpeed\" value=\"0\"/>, so add it beside {STATIC}")
            v.static.add(obj.get("name"))
            v.add(BATCH, where + "/ObjectController", f"a static entity ({STATIC})",
                  STATIC_REASON)
            continue
        for c in obj.iter("Controller"):
            props = {p.get("name"): p.get("value") for p in c.iter("Property")}
            name = (c.get("name") or "")
            if props.get("model", "").startswith("scensim.behaviour:"):
                v.add(CONDITIONAL, where, f"behaviour model {props['model']}",
                      "a batched form of the model")
            elif name == SIMULATOR_AUTOPILOT:
                v.add(SEATS, where + "/ObjectController", f"controller {SIMULATOR_AUTOPILOT}",
                      SIMULATOR_AUTOPILOT_REASON)
            elif name.lower() in ("autoware", "agent") or props.get("pilot"):
                v.add(SEATS, where + "/ObjectController", f"controller {name or 'agent'}",
                      "an external pilot on a non-ego entity does not run in a batch")
            else:
                _default_controller(v, where, props)
        if not list(obj.iter("Controller")):
            if obj.find("MiscObject") is not None:
                v.add(BATCH, where, "MiscObject", "a static prop, instanced per slot")
            else:   # a vehicle or pedestrian with no controller named: SSv2's default
                _default_controller(v, where, {})
    sb = root.find("Storyboard")
    if sb is not None:
        _walk(sb, "/OpenSCENARIO/Storyboard", v, in_init=False, entity=None)
    return v



# the controller the SSv2 fork hands to the simulator (SimulatorDrivenVehicleEntity, matched
# by this exact name): its traffic drives the entity, and a batch has none (issue 229)
SIMULATOR_AUTOPILOT = "simulator_autopilot"
SIMULATOR_AUTOPILOT_REASON = ("the simulator's own traffic (CARLA's Traffic Manager) drives it; "
                              "a batch has no simulator traffic")


def _init_controller(el, here, v, entity):
    """A ControllerAction in Init: the entity's pilot, set before the run (static)."""
    if entity in v.egos:
        if v.ego_mode == "seats":
            v.add(SEATS, here, "the ego's autopilot", "the scenario's own autopilot "
                                                       "(Autoware) does not run in a batch")
        elif EGO_POLICY not in v.notes:
            v.notes.append(EGO_POLICY)
        return
    if any(c.get("name") == SIMULATOR_AUTOPILOT for c in el.iter("Controller")):
        v.add(SEATS, here, f"controller {SIMULATOR_AUTOPILOT}", SIMULATOR_AUTOPILOT_REASON)
        return
    names = {(c.get("name") or "").lower() for c in el.iter("Controller")}
    if names & {"autoware", "agent"}:
        v.add(SEATS, here, "ControllerAction", "an external pilot on a non-ego entity does not "
                                               "run in a batch")
    else:
        props = {p.get("name"): p.get("value") for p in el.iter("Property")}
        _default_controller(v, here, props)


def _default_controller(v, where, props):
    """SSv2's default controller: its whole traffic behaviour, or with isBlind lane following
    alone (scensim_batch's npc, see_around off)."""
    if _true(props.get(BLIND)):
        v.add(CONDITIONAL, where, "SSv2's default controller, blind", BLIND_REASON)
    else:
        v.add(CONDITIONAL, where, "SSv2's default controller", DEFAULT_REASON)


def _walk(el, where, v, in_init, entity):
    here = where if el.tag == "Storyboard" else f"{where}/{_step(el)}"
    init = in_init or el.tag == "Init"
    entity = el.get("entityRef") if el.tag == "Private" else entity
    if el.tag == "ManeuverGroup":     # its actions' actors
        entity = tuple(r.get("entityRef") for r in el.findall("Actors/EntityRef"))
    on_ego = (bool(entity) and v.ego_mode == "policy"
              and all(e in v.egos for e in ((entity,) if isinstance(entity, str) else entity)))
    tag = el.tag
    if tag in MOTION and entity:
        names = (entity,) if isinstance(entity, str) else entity
        moved = sorted(n for n in names if n in v.static)
        if moved:
            raise SubsetError(f"{v.path}: {tag} at {here} moves {', '.join(moved)}, which is "
                              f"{STATIC}: a static entity has no motion action (drop the action, "
                              f"or {STATIC})")
    if tag == "LanePosition":
        lane = (el.get("laneId") or "").strip()
        if lane and not lane.startswith("$") and not re.fullmatch(r"[-+]?\d+", lane):
            v.add(UNIMPLEMENTED, here, f"LanePosition laneId {lane!r}",
                  "SSv2 reads a laneId as a lanelet's id, so a name runs nowhere",
                  fix=f"bind it to the world's anchor: FileHeader Property "
                      f"scensim.anchor.<parameter> = {lane}.lanelet_at(<s>) (or {lane}.lanelet, "
                      f"a stated anchor's), and laneId=\"$<parameter>\" (092 K9b)")
    if init and tag == "ControllerAction":
        _init_controller(el, here, v, entity)
        return
    if tag == "CustomCommandAction":
        t = (el.get("type") or "").strip()
        key = t.split("(")[0].strip()
        cls, reason = COMMANDS.get(key, (SEATS, f"command {key!r}: SSv2 runs it as a command "
                                                f"or a process; the batch never runs one "
                                                f"(exitSuccess, exitFailure, scensim.fault, : "
                                                f"and test(...) compile)"))
        v.add(cls, here, f"CustomCommandAction {t or '(empty)'}", reason)
        if cls == BATCH and key in EXECUTOR_PENDING:
            v.add(CONDITIONAL, here, f"CustomCommandAction {key}", EXECUTOR_PENDING_REASON)
        return
    if tag == "UserDefinedValueCondition":
        name = (el.get("name") or "").strip()
        if re.match(r"^RelativeHeadingCondition\s*\(", name):
            v.add(BATCH, here, f"UserDefinedValueCondition {name}",
                  "SSv2 computes it from the entity's pose against its lane: per slot")
        elif name.startswith("/"):
            v.add(SEATS, here, f"UserDefinedValueCondition {name}",
                  "reads a ROS topic, outside the scenario")
        else:
            v.add(SEATS, here, f"UserDefinedValueCondition {name or '(empty)'}",
                  "reads an autopilot's state (e.g. <entity>.currentState), outside the scenario")
        return
    if tag in STRUCTURE:
        pass
    elif tag in TABLE:
        entry = TABLE[tag]
        cls, reason = entry[0], entry[1]
        fix = entry[2] if len(entry) > 2 else None
        if init and tag in ("ParameterAction", "SetAction", "ParameterSetAction"):
            cls, reason = BATCH, "set before the run: fixed for the slot"
        if on_ego and tag in EGO_GOAL:
            v.add(BATCH, here, f"{tag} (the ego)", EGO_GOAL_REASON)
            for child in el:
                _walk(child, here, v, init, entity)
            return
        if on_ego and tag in EGO_OVERRIDES:
            v.add(SEATS, here, f"{tag} on the ego", EGO_OVERRIDES[tag])
            return
        v.add(cls, here, tag, reason, fix,
              ego_input=tag if tag in EGO_INPUTS else None)
        if cls == BATCH and tag in EXECUTOR_PENDING:
            v.add(CONDITIONAL, here, tag, EXECUTOR_PENDING_REASON)
        if cls in (SEATS, DERIVED, UNIMPLEMENTED):
            return   # its contents are its own
    else:
        v.add("unlisted", here, tag, "not in the compilable subset (docs/design/"
                                     "compilable-subset.md lists what is)")
        return
    for child in el:
        _walk(child, here, v, init, entity)


def summary(verdicts):
    """`{scenarios, compile, compile_unconditionally, conditional, refused, first_refusals}`."""
    first = {}
    for x in verdicts:
        if x.refusals:
            k = x.refusals[0]["construct"]
            first[k] = first.get(k, 0) + 1
    return {"scenarios": len(verdicts),
            "compile": sum(x.compiles for x in verdicts),
            "compile_unconditionally": sum(x.compiles and not x.conditions for x in verdicts),
            "conditional": sum(x.compiles and bool(x.conditions) for x in verdicts),
            "refused": sum(not x.compiles for x in verdicts),
            "first_refusals": dict(sorted(first.items(), key=lambda kv: -kv[1]))}
