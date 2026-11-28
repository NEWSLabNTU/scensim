"""`scensim run --replay --pre-roll` (092 E1b row 2): a record whose ego starts at speed,
replayed on a seat whose cars all spawn at rest (issue 175; the spawn velocity across the
world protocol, SSv2, the bridge and both servers is an open item).

The run's scenario is the record's with two changes, both recorded in the run's `replay`
block and its fidelity row:
- the ego's Init TeleportAction LanePosition moves back along its lanes by
  `aeb_ttc.pre_roll_distance(ego_speed)`, so that a pilot holding the record's speed (aeb_ttc's
  law) is at that speed when it reaches the record's pose;
- every SimulationTimeCondition's value grows by `aeb_ttc.pre_roll_time(ego_speed)`, the
  hold's time over that distance, so the story starts and the scenario stops as late after the
  ego reaches the record's pose as the record's did after t = 0.

Anything a moved start would change is refused (`PreRollRefused`, named):
- a SimulationTimeCondition that triggers anything other than a Story or Act start or the
  Storyboard's stop;
- an Init action on the ego other than its TeleportAction, SpeedAction and a RoutingAction
  (the pilot's goal, kept where it is) not placed relative to the ego;
- an ego start that is not a LanePosition;
- another entity placed in the Init relative to the ego (any `entityRef` to the ego in its
  Private), since that one would move with it;
- a TraveledDistanceCondition on the ego, which counts from its start;
- lanes behind the start that are too short, or that branch with no single straight lane
  (SSv2's followingLanelets prefers the straight one; the path taken is recorded).

Conditions on the ego's approach (its distance or time to another entity or a position) keep
their meaning, since they hold where they held, now with the ego at speed. The record itself
and its hash are unchanged: the run names what it changed.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

from scensim_agent.adapters import aeb_ttc


class PreRollRefused(Exception):
    pass


STARTS = {"Act", "Story"}   # a SimulationTimeCondition may start these, or stop the Storyboard


def lanes_of(doc) -> dict:
    """{lanelet id: {"length", "previous"}} from a map export (scensim_batch.map_export's
    format): each lanelet's SSv2 spline length over its centre points."""
    from scensim_batch.catmull import Spline   # noqa: PLC0415 - torch-free
    out = {}
    for k, v in doc["lanelets"].items():
        pts = v["centerline"]
        if len(pts) >= 3:
            length = Spline(pts).length
        else:
            (x0, y0, *_), (x1, y1, *_) = pts[0], pts[-1]
            length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
        out[int(k)] = {"length": float(length), "previous": [int(p) for p in v["previous"]],
                       "turn_direction": v.get("turn_direction", "else")}
    return out


def lanes_of_map(map_dir: Path) -> dict:
    from scensim_batch import map_export   # noqa: PLC0415
    return lanes_of(map_export.export(str(map_dir)))


def _declared(root) -> dict:
    return {d.get("name"): d.get("value") for d in root.iter("ParameterDeclaration")}


def _value(text, values, declared, what):
    if text is None:
        raise PreRollRefused(f"{what}: no value")
    if text.startswith("${"):
        raise PreRollRefused(f"{what}: an expression ({text}) is not resolved by --pre-roll")
    if text.startswith("$"):
        name = text[1:]
        if name in values:
            return float(values[name])
        if name in declared:
            return float(declared[name])
        raise PreRollRefused(f"{what}: parameter {name} has no value")
    return float(text)


def _parents(root):
    return {c: p for p in root.iter() for c in p}


def _ancestors(el, parents):
    while el in parents:
        el = parents[el]
        yield el


def _time_condition_ok(cond, parents) -> bool:
    """Whether a SimulationTimeCondition starts a Story or an Act, or stops the Storyboard."""
    for a in _ancestors(cond, parents):
        if a.tag == "StopTrigger":
            return parents.get(a) is not None and parents[a].tag == "Storyboard"
        if a.tag == "StartTrigger":
            return parents.get(a) is not None and parents[a].tag in STARTS
    return False


def _refusals(root, ego, parents) -> list:
    out = []
    for c in root.iter("SimulationTimeCondition"):
        if not _time_condition_ok(c, parents):
            owner = next((a.get("name") for a in _ancestors(c, parents)
                          if a.tag in ("Event", "Maneuver", "Action") and a.get("name")), "?")
            out.append(f"a SimulationTimeCondition (value {c.get('value')}) triggers {owner!r}, "
                       f"not a Story or Act start or the scenario's stop: moving the ego's start "
                       f"would change when it fires against the ego")
    for c in root.iter("TraveledDistanceCondition"):
        trig = next((a for a in _ancestors(c, parents) if a.tag == "ByEntityCondition"), None)
        refs = [] if trig is None else [e.get("entityRef") for e in trig.iter("EntityRef")]
        if ego in refs:
            out.append(f"a TraveledDistanceCondition on {ego} counts from its start, which "
                       f"--pre-roll moves")
    init = root.find("Storyboard/Init/Actions")
    for pr in (init.findall("Private") if init is not None else []):
        name = pr.get("entityRef")
        if name == ego:
            for pa in pr.findall("PrivateAction"):
                kids = [k.tag for k in pa]
                if kids == ["RoutingAction"]:
                    if any(e.get("entityRef") == ego for e in pa.iter()):
                        out.append(f"{ego}'s Init RoutingAction is placed relative to {ego}: "
                                   f"its goal would move with the start")
                    continue
                ok = kids == ["TeleportAction"] or (
                    kids == ["LongitudinalAction"] and pa.find("LongitudinalAction/SpeedAction")
                    is not None)
                if not ok:
                    out.append(f"{ego}'s Init has a {'/'.join(kids) or 'empty'} action: only its "
                               f"TeleportAction, SpeedAction and RoutingAction are known to survive a "
                               f"moved start")
        elif any(e.get("entityRef") == ego for e in pr.iter() if e is not pr):
            out.append(f"{name} is placed in the Init relative to {ego}: it would move with "
                       f"{ego}'s start")
    return out


def _walk_back(lanes, lane, s, d):
    """(lane, s, path) d metres behind (lane, s) along the lanes before it. Where two or more
    lead into a lane, the one tagged straight is taken (SSv2's followingLanelets prefers the
    straight follower); with no single straight one the start would be a guess."""
    path = [lane]
    while s < d:
        d -= s
        prev = lanes.get(lane, {}).get("previous", [])
        if not prev:
            raise PreRollRefused(f"lane {lane} has no lane before it: the pre-roll needs "
                                 f"{d:.1f} m more behind the start")
        if len(prev) > 1:
            straight = [p for p in prev if lanes.get(p, {}).get("turn_direction") == "straight"]
            if len(straight) != 1:
                raise PreRollRefused(
                    f"{len(prev)} lanes before lane {lane} ({', '.join(map(str, prev))}), "
                    f"{len(straight)} of them straight: the pre-roll's start would be a guess")
            prev = straight
        lane = prev[0]
        if lane not in lanes:
            raise PreRollRefused(f"lane {lane} is not in the map")
        s = lanes[lane]["length"]
        path.append(lane)
    return lane, s - d, path


def pre_roll(scenario: Path, values: dict, lanes: dict, out: Path, ego: str = "ego") -> dict:
    """Write `scenario` with the ego's start moved back and its times shifted to `out`;
    return what changed (the run's `replay.pre_roll`)."""
    tree = ET.parse(scenario)
    root = tree.getroot()
    declared = _declared(root)
    parents = _parents(root)
    init = root.find("Storyboard/Init/Actions")
    pr = next((p for p in (init.findall("Private") if init is not None else [])
               if p.get("entityRef") == ego), None)
    if pr is None:
        raise PreRollRefused(f"the scenario's Init does not place {ego}")
    pos = pr.find("PrivateAction/TeleportAction/Position")
    lp = pos.find("LanePosition") if pos is not None else None
    if lp is None:
        kind = pos[0].tag if pos is not None and len(pos) else "none"
        raise PreRollRefused(f"{ego}'s start is a {kind}, not a LanePosition: --pre-roll moves "
                             f"it along its lanes")
    problems = _refusals(root, ego, parents)
    if problems:
        raise PreRollRefused("; ".join(problems))
    sp = pr.find("PrivateAction/LongitudinalAction/SpeedAction/SpeedActionTarget/"
                 "AbsoluteTargetSpeed")
    v = _value(sp.get("value"), values, declared, f"{ego}'s Init speed") if sp is not None else 0.0
    lane0 = int(_value(lp.get("laneId"), values, declared, f"{ego}'s lane"))
    s0 = _value(lp.get("s"), values, declared, f"{ego}'s s")
    d = aeb_ttc.pre_roll_distance(v)
    t = aeb_ttc.pre_roll_time(v) if d > 0 else 0.0
    lane1, s1, path = _walk_back(lanes, lane0, s0, d) if d > 0 else (lane0, s0, [lane0])
    lp.set("laneId", str(lane1))
    lp.set("s", repr(round(s1, 6)))
    shifted = 0
    for c in root.iter("SimulationTimeCondition"):
        c.set("value", repr(round(_value(c.get("value"), values, declared,
                                         "a SimulationTimeCondition") + t, 6)))
        shifted += 1
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    tree.write(out, encoding="utf-8", xml_declaration=True)
    return {"ego": ego, "ego_speed": v, "distance_m": round(d, 6), "time_s": round(t, 6),
            "from": {"lane": lane0, "s": s0}, "to": {"lane": lane1, "s": round(s1, 6)},
            "path": path,
            "shifted_time_conditions": shifted,
            "law": {"accel_max": aeb_ttc.ACCEL_MAX, "kp": aeb_ttc.KP,
                    "margin_m": aeb_ttc.PRE_ROLL_MARGIN}}
