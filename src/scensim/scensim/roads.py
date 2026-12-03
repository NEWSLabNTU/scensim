"""The road knob (scensim #53, the user's ruling of 2026-12-04): a knob value ``road: {wetness,
friction_scale}`` is the run's Init RoadCondition, OpenSCENARIO's own::

    world:
      knobs:
        surface:
          values:
            dry: {road: {wetness: dry}}
            wet: {road: {wetness: moist}}        # CS1's "wet": a damp film, no standing water
          default: dry

The run writes it into its own copy of the scenario (``scensim.layouts.write_copy``), as the
Init's RoadCondition, in an Environment named ``scensim_road``; seats run that copy, and the batch
compiles the same condition per slot (``scensim_batch.compile``), so both read one definition.
``friction_scale`` (the RoadCondition's frictionScaleFactor, above 0) defaults to 1.0. A value
sets no water depth and no zone: those are the zones knob's (``scensim.zones``).

What the condition does is the world's: the Isaac world server and the batch take the class
table's wet factor for the wetness, times the scale (``surface_classes.yaml``); CARLA 0.9.16's
wetness is visual only, so a road value is refused there unless it says ``physics: none``
(``scensim.knobs``). A wetness OpenSCENARIO does not name is refused by name: no aliases.

One knob writes the road: a scenario that sets its own RoadCondition, or two bound road knobs,
are two writers, refused."""
import xml.etree.ElementTree as ET
from pathlib import Path

from scensim.zones import INIT_ROAD, WETNESS

KEYS = ("wetness", "friction_scale")
ENVIRONMENT = "scensim_road"   # the Environment a run's copy holds the knob's condition in


class RoadError(ValueError):
    pass


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def value_problems(road, where) -> list:
    """(where, message) for a knob value's ``road:``."""
    if not isinstance(road, dict):
        return [(where, "is {wetness: <OpenSCENARIO wetness>, friction_scale?: number}")]
    out = [(f"{where}.{k}", f"{k}: a road value has {', '.join(KEYS)} (water depth and zones "
                            "are the zones knob's)") for k in sorted(set(road) - set(KEYS))]
    w = road.get("wetness")
    if w not in WETNESS:
        out.append((f"{where}.wetness", f"{w!r} is not an OpenSCENARIO wetness: one of "
                                        f"{', '.join(WETNESS)} (no aliases)"))
    if "friction_scale" in road and not (_num(road["friction_scale"])
                                         and road["friction_scale"] > 0):
        out.append((f"{where}.friction_scale", "a number above 0 (the RoadCondition's "
                                               "frictionScaleFactor)"))
    return out


def resolved(road: dict) -> dict:
    """A road value with its default: {wetness, friction_scale}."""
    return {"wetness": road["wetness"], "friction_scale": float(road.get("friction_scale", 1.0))}


def bound(scenario: Path, parameters: dict, world_knobs: dict) -> dict:
    """{knob: {value, road}} for the scenario's bound knobs whose value sets a road."""
    from scensim import knobs as knobsmod  # noqa: PLC0415
    out = {}
    for knob, value in knobsmod.bound(scenario, parameters).items():
        decl = (world_knobs or {}).get(knob)
        if not isinstance(decl, dict) or knobsmod.is_profile_knob(decl):
            continue
        m = {str(k): v for k, v in (decl.get("values") or {}).items()}.get(str(value))
        if isinstance(m, dict) and m.get("road") is not None and m.get("physics") != "none":
            out[knob] = {"value": str(value), "road": resolved(m["road"])}
    return out


def init_road(scenario: Path):
    """The Init RoadCondition a run's copy holds from a road knob, (wetness, friction_scale), or
    None when the scenario has none of the knob's."""
    root = ET.parse(scenario).getroot()
    env = root.find(INIT_ROAD.rsplit("/", 1)[0])
    rc = root.find(INIT_ROAD)
    if env is None or rc is None or env.get("name") != ENVIRONMENT:
        return None
    return (rc.get("wetness"), float(rc.get("frictionScaleFactor")))


def for_run(scenario: Path, parameters: dict, world_knobs: dict) -> list:
    """The road a run's knobs set: [{knob, value, road}] (at most one), or [] when no bound
    knob sets one, or when the scenario is a run's copy that already holds it. RoadError, by
    name, for two writers."""
    named = bound(scenario, parameters, world_knobs)
    if not named:
        return []
    if len(named) > 1:
        raise RoadError(f"knobs {', '.join(sorted(named))} each set the road condition: two "
                        "writers, bind one")
    knob = next(iter(named))
    road = named[knob]["road"]
    have = init_road(scenario)
    if have is not None:
        if have == (road["wetness"], road["friction_scale"]):
            return []   # a run's copy: the knob's condition is written already
        raise RoadError(f"knob {knob}={named[knob]['value']}: the scenario's copy holds another "
                        f"road condition {have}: compile the source scenario")
    root = ET.parse(scenario).getroot()
    if any(True for _ in root.iter("RoadCondition")):
        raise RoadError(f"knob {knob}={named[knob]['value']} sets the road condition, and the "
                        f"scenario sets its own RoadCondition: two writers, drop one")
    return [{"knob": knob, "value": named[knob]["value"], "road": road}]


def write(root, road_runs: list):
    """Write for_run's road into the scenario element tree `root`: a new Init EnvironmentAction
    whose Environment (``scensim_road``) holds only that RoadCondition."""
    if not road_runs:
        return
    road = road_runs[0]["road"]
    actions = root.find("Storyboard/Init/Actions")
    if actions is None:
        raise RoadError("the scenario has no Storyboard/Init/Actions to set the road in")
    ga = ET.Element("GlobalAction")
    env = ET.SubElement(ET.SubElement(ga, "EnvironmentAction"), "Environment",
                        {"name": ENVIRONMENT})
    ET.SubElement(env, "RoadCondition", {"frictionScaleFactor": repr(road["friction_scale"]),
                                         "wetness": road["wetness"]})
    actions.insert(0, ga)   # GlobalActions come before Private ones
