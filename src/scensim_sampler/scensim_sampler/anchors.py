"""A world's anchors as the sampler reads them (roadmap 092 K9a; scenario-description.md 2a gap 7
and section 3), with nothing but the standard library: no lanelet2, no torch.

Two sources, merged by name (a name in both is refused):

- the project's own, `testbench.yaml`'s `world.anchors`: stated numbers, {name: {kind, <attr>:
  number}} (gap 7);
- the map's, `<map dir>/anchors.resolved.json`, which the map's author makes once with
  `python3 -m scensim_batch.anchors resolve` (it needs torch) from the map's `anchors.yaml`.
  Its `map_sha256` must be the map's in use (`map_digest`, as scensim_batch.map_export's).

An expression reads `anchor.<name>.<attribute>`; a resolved lane's heading is read at an arc
position, `anchor.<name>.heading(s)`, interpolated from the file's table (its error at most the
file's `heading_max_error`; refused inside one of the lane's `reversed` stretches, issue 166); a bare `heading` is only a stated anchor's number. A lane position
s along a resolved lane is a LanePosition through `anchor.<name>.lanelet_at(s)` (the lanelet
holding it, the later one at a join) and `anchor.<name>.local_s(s)` (s in that lanelet). A
resolved conflict's numbers are `s_<lane>` (where it lies along each of its two lanes), `x`,
`y`, `angle` and `position_error`; a curve's `from_s`, `to_s`, `length`, `turn`, `min_radius` and its apex (`apex_s`, `apex_x`, `apex_y`,
`apex_heading`; 093 D2);
a region's `area`, `x`, `y`, and `from_<lane>`, `to_<lane>` for each lane entering it once.

An occluder (093 D2) is a box beside a lane, from a scenario entity (`scensim.occluder.<name> =
<lane>:<entity>`, xosc.Scenario.occluders): its `near_s`, `far_s`, `edge_offset`, `reveal_s`,
`reveal_offset`, `reveal_x`, `reveal_y` are functions of the entity's s along the lane,
`anchor.<name>.<field>(s)` (OCCLUDER_FIELDS, occluder_fields).
"""
import hashlib
import json
import math
import re
from pathlib import Path

FORMAT = "scensim-anchors"
VERSION = 2       # 2: resolved on SSv2's own centreline (issue 194)
LINE = "ssv2-fine-2.0"   # scensim_batch.map_export.LINE
RESOLVED = "anchors.resolved.json"
DIGEST_FILES = ("lanelet2_map.osm", "map_projector_info.yaml")   # scensim_batch.map_export's
RESOLVED_KINDS = ("conflict", "curve", "region")
LANE_NUMBERS = ("length", "speed_limit", "start_x", "start_y", "end_x", "end_y")


class AnchorError(ValueError):
    pass


def map_digest(map_dir):
    """scensim_batch.map_export.map_digest, without importing scensim_batch (torch)."""
    d = Path(map_dir)
    if not (d / "lanelet2_map.osm").is_file():
        raise AnchorError(f"{d}: no lanelet2_map.osm")
    h = hashlib.sha256()
    for name in DIGEST_FILES:
        p = d / name
        if p.is_file():
            h.update(name.encode() + b"\0" + p.read_bytes())
    return h.hexdigest()


def load_resolved(path, map_dir=None):
    """{name: anchor} from a resolved file; with `map_dir`, refused unless it was resolved on
    that map (its digest)."""
    path = Path(path)
    doc = json.loads(path.read_text())
    if doc.get("format") != FORMAT:
        raise AnchorError(f"{path}: not a {FORMAT} file")
    if doc.get("version") == 1:
        raise AnchorError(f"{path}: resolved on lanelet2's centreline (v1); SSv2 uses its own "
                          "2 m line (issue 194): carla-town-autoware-maps has them resolved "
                          "again from tag v2026.11h on (move the project's scensim.lock to "
                          "it: scensim assets fetch --update), or its author resolves them "
                          "(python3 -m scensim_batch.anchors resolve)")
    if doc.get("version") != VERSION or doc.get("centerline") != LINE:
        raise AnchorError(f"{path}: a v{doc.get('version')} file on centre line "
                          f"{doc.get('centerline')!r}, not v{VERSION} {LINE!r}: resolve it "
                          "again (python3 -m scensim_batch.anchors resolve)")
    if map_dir is not None:
        want = map_digest(map_dir)
        if doc.get("map_sha256") != want:
            raise AnchorError(f"{path}: resolved on map {doc.get('map')} "
                              f"{str(doc.get('map_sha256'))[:12]}, not the map in use "
                              f"({want[:12]}): its author resolves it again "
                              "(python3 -m scensim_batch.anchors resolve)")
    out = {}
    for name, a in (doc.get("anchors") or {}).items():
        out[name] = dict(a, source={"map": doc.get("map"), "map_sha256": doc.get("map_sha256"),
                                    "file_sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    return out


def merge(stated=None, resolved=None):
    """The project's stated anchors and the map's resolved ones, by name; one name in both is
    refused rather than either silently winning."""
    stated, resolved = dict(stated or {}), dict(resolved or {})
    both = sorted(set(stated) & set(resolved))
    if both:
        raise AnchorError(f"anchor(s) {', '.join(both)}: declared by the map's anchors file and "
                          "by testbench.yaml world.anchors; keep one")
    return {**resolved, **stated}


class Heading:
    """A resolved lane's heading table, called with an arc position."""

    def __init__(self, name, s, h, length, reversed_=None):
        self.name, self.s, self.h, self.length = name, list(s), list(h), float(length)
        # SSv2's spline runs against the lane there (issue 166); a file resolved before it
        # lists none, unchecked
        self.reversed = [(float(r["from_s"]), float(r["to_s"])) for r in reversed_ or []]

    def __call__(self, s):
        s = float(s)
        if not (-1e-9 <= s <= self.length + 1e-9):
            raise AnchorError(f"anchor.{self.name}.heading({s}): s outside the lane's "
                              f"[0, {self.length:.3f}] m")
        for a, b in self.reversed:
            if a <= s <= b:
                raise AnchorError(f"anchor.{self.name}.heading({s}): s in a reversed stretch "
                                  f"[{a:.3f}, {b:.3f}] m of SSv2's spline, where its heading is "
                                  f"about 180 degrees off (issue 166): choose another s")
        ss = self.s
        lo, hi = 0, len(ss) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if ss[mid] <= s:
                lo = mid
            else:
                hi = mid
        if hi == lo or ss[hi] == ss[lo]:
            return self.h[lo]
        f = (s - ss[lo]) / (ss[hi] - ss[lo])
        d = math.atan2(math.sin(self.h[hi] - self.h[lo]), math.cos(self.h[hi] - self.h[lo]))
        return math.atan2(math.sin(self.h[lo] + f * d), math.cos(self.h[lo] + f * d))


class Spans:
    """A resolved lane's lanelets along it: which lanelet holds a lane position, and the
    position in that lanelet's own frame (SSv2's LanePosition: s along one lanelet)."""

    def __init__(self, name, spans, length):
        self.name, self.spans, self.length = name, list(spans), float(length)

    def _at(self, s):
        s = float(s)
        if not (-1e-9 <= s <= self.length + 1e-9):
            raise AnchorError(f"anchor.{self.name}: s {s} outside the lane's "
                              f"[0, {self.length:.3f}] m")
        for sp in reversed(self.spans):      # the later lanelet at a join
            if s >= sp["from_s"] - 1e-12:
                return sp, s
        return self.spans[0], s

    def lanelet_at(self, s):
        return int(self._at(s)[0]["id"])

    def local_s(self, s):
        sp, s = self._at(s)
        return max(0.0, min(s - sp["from_s"], sp["to_s"] - sp["from_s"]))


def env(anchors):
    """({"anchor.<name>.<attr>": number}, {"anchor.<name>.<attr>": callable}) for expressions:
    a stated anchor's numbers; a resolved lane's numbers, its start heading, and heading(s)."""
    numbers, functions = {}, {}
    for name, a in (anchors or {}).items():
        if not isinstance(a, dict):
            raise AnchorError(f"anchor {name}: {{attribute: value}}, not {a!r}")
        if a.get("kind") == "occluder":       # 093 D2: its fields, per entity s
            functions.update(_occluder_functions(name, a, anchors))
            continue
        if a.get("kind") in RESOLVED_KINDS:   # only a map's file has these: its numbers
            for k, v in a.items():
                if isinstance(v, (int, float)) and not isinstance(v, bool):
                    numbers[f"anchor.{name}.{k}"] = float(v)
            continue
        if "heading_s" in a:        # resolved
            for k in LANE_NUMBERS:
                numbers[f"anchor.{name}.{k}"] = float(a[k])
            functions[f"anchor.{name}.heading"] = Heading(name, a["heading_s"], a["heading"],
                                                          a["length"], a.get("reversed"))
            spans = Spans(name, a["lanelets"], a["length"])
            functions[f"anchor.{name}.lanelet_at"] = spans.lanelet_at
            functions[f"anchor.{name}.local_s"] = spans.local_s
            continue
        for k, v in a.items():
            if k == "kind":
                continue
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise AnchorError(f"anchor {name}.{k}: a number, not {v!r}")
            numbers[f"anchor.{name}.{k}"] = float(v)
    return numbers, functions


def sources(anchors, read):
    """{map, map_sha256, file_sha256} of each resolved file the names in `read` came from."""
    out = []
    for dotted in read:
        name = dotted.split(".")[1]
        src = (anchors.get(name) or {}).get("source")
        if src and src not in out:
            out.append(src)
    return out


# --- binding a scenario parameter to an anchor (092 K9b) ------------------------------------
#
#   <Property name="scensim.anchor.<parameter>" value="<ref>.<attribute>"/>
#   <Property name="scensim.anchor.<parameter>" value="<ref>.<function>(<arg>)"/>
#
# <ref> is an anchor's name, or param:<parameter> naming one (a string parameter, so the sampler
# can draw which); <arg> is a number or param:<parameter> ($<parameter> once read: issue 131). Before SSv2 starts the parameter takes the
# anchor's value: a LanePosition's laneId (`<lane>.lanelet_at(s)`), its s (`<lane>.local_s(s)`),
# a heading, a length.

BIND = "scensim.anchor."
_NUMBER = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"
_BINDING = re.compile(r"^(\$?[A-Za-z_]\w*)\.([A-Za-z_]\w*)"
                      r"(?:\(\s*(\$?[A-Za-z_]\w*|" + _NUMBER + r")\s*\))?$")


def parse_binding(text, where="binding"):
    """(ref, attribute, arg or None) of a binding's value; `ref` and `arg` keep their `$`."""
    m = _BINDING.match((text or "").strip())
    if not m:
        raise AnchorError(f"{where}: {text!r}: an anchor binding is <anchor>.<attribute>, or "
                          f"<anchor>.<function>(<number or param:<parameter>>); <anchor> may "
                          f"be param:<parameter> naming one")
    return m.group(1), m.group(2), m.group(3)


def bind(text, values, numbers, functions, where="binding"):
    """A binding's value, from a sample's (or a run's) parameter `values` and the world's
    anchors (`env`'s two mappings). An s outside the lane raises AnchorError."""
    ref, attr, arg = parse_binding(text, where)
    name = ref
    if ref.startswith("$"):
        name = values.get(ref[1:])
        if not isinstance(name, str) or not name:
            raise AnchorError(f"{where}: {ref} names no anchor (its value is {name!r})")
    dotted = f"anchor.{name}.{attr}"
    if arg is None:
        if dotted in numbers:
            return numbers[dotted]
        if dotted in functions:
            raise AnchorError(f"{where}: {dotted} is read at a lane position, {dotted}(s)")
        raise AnchorError(f"{where}: {dotted}: the world declares no such anchor attribute")
    fn = functions.get(dotted)
    if fn is None:
        raise AnchorError(f"{where}: {dotted}(...): no such function of the world's anchors "
                          f"(a resolved lane's heading, lanelet_at, local_s)")
    if arg.startswith("$"):
        v = values.get(arg[1:])
        try:
            v = float(v)
        except (TypeError, ValueError):
            raise AnchorError(f"{where}: {arg} is not a number ({v!r})") from None
    else:
        v = float(arg)
    try:
        return fn(v)
    except AnchorError as e:
        raise AnchorError(f"{where}: {e}") from None


# --- the occluder anchor (093 D2; the field names agreed with K9f-b's layout props) ----------
#
# A box beside a lane: its footprint corners projected onto the lane's centreline (a resolved
# lane's x, y at heading_s, SSv2's arc length, K9a). near_s and far_s are the least and greatest
# s of the corners that project onto the lane, along its direction; edge_offset is the signed
# offset (+ left, OpenSCENARIO's) of the one nearest the centreline, the box's lane-side edge;
# the reveal point is exactly (far_s, edge_offset): a clearance belongs in a binding's arithmetic.

OCCLUDER_FIELDS = ("near_s", "far_s", "edge_offset", "reveal_s", "reveal_offset", "reveal_x",
                   "reveal_y")


def _centreline(lane, what="lane"):
    xs, ys, ss = lane.get("x"), lane.get("y"), lane.get("heading_s")
    if not (xs and ys and ss and len(xs) == len(ys) == len(ss) >= 2):
        raise AnchorError(f"{what}: a resolved lane with its centreline (x, y at heading_s) is "
                          "needed; re-resolve the map's anchors")
    return xs, ys, ss


def lane_point(lane, s, offset=0.0):
    """(x, y, heading) of lane position (s, offset): the centreline at arc position s, offset
    to the left, the heading its segment's there. scensim.layouts places a prop by the same rule
    (its `_lane_xy`)."""
    xs, ys, ss = _centreline(lane)
    i = max(0, min(len(ss) - 2, next((k for k in range(len(ss) - 1) if ss[k + 1] >= s),
                                     len(ss) - 2)))
    f = 0.0 if ss[i + 1] == ss[i] else (s - ss[i]) / (ss[i + 1] - ss[i])
    x = xs[i] + f * (xs[i + 1] - xs[i])
    y = ys[i] + f * (ys[i + 1] - ys[i])
    h = math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i])
    return x - offset * math.sin(h), y + offset * math.cos(h), h


def box_on_lane(lane, s, offset, center, dimensions, h=0.0):
    """The footprint {x, y, yaw, length, width} of a box whose frame stands at lane position
    (s, offset), turned `h` from the lane's heading, its centre at `center` (x, y[, z]) in its
    own frame (an OpenSCENARIO BoundingBox's Center: not the entity's origin)."""
    px, py, lh = lane_point(lane, float(s), float(offset))
    yaw = lh + float(h)
    c, sn = math.cos(yaw), math.sin(yaw)
    cx, cy = float(center[0]), float(center[1])
    return {"x": px + c * cx - sn * cy, "y": py + sn * cx + c * cy, "yaw": yaw,
            "length": float(dimensions[0]), "width": float(dimensions[1])}


def _project(xs, ys, ss, px, py):
    """(s, offset, on): the nearest point of the centreline to (px, py), and whether it lies
    on the lane (not beyond either end)."""
    best = None
    last = len(ss) - 2
    for k in range(len(ss) - 1):
        ax, ay, dx, dy = xs[k], ys[k], xs[k + 1] - xs[k], ys[k + 1] - ys[k]
        L2 = dx * dx + dy * dy
        if L2 == 0:
            continue
        t = ((px - ax) * dx + (py - ay) * dy) / L2
        beyond = (t < 0 and k == 0) or (t > 1 and k == last)
        tc = min(1.0, max(0.0, t))
        qx, qy = ax + tc * dx, ay + tc * dy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if best is None or d2 < best[0]:
            L = math.sqrt(L2)
            off = (dx * (py - ay) - dy * (px - ax)) / L
            best = (d2, ss[k] + tc * (ss[k + 1] - ss[k]), off, not beyond)
    return best[1], best[2], best[3]


def occluder_fields(lane, box, name="occluder"):
    """The occluder's fields (OCCLUDER_FIELDS) of footprint `box` {x, y, yaw, length, width}
    beside `lane` (a resolved lane). AnchorError when no corner projects onto the lane, or when
    the box crosses its centreline (corners on both sides)."""
    xs, ys, ss = _centreline(lane, f"occluder {name}")
    c, sn = math.cos(box["yaw"]), math.sin(box["yaw"])
    hl, hw = box["length"] / 2, box["width"] / 2
    corners = [(box["x"] + c * u - sn * v, box["y"] + sn * u + c * v)
               for u, v in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw))]
    on = [p for p in (_project(xs, ys, ss, x, y) for x, y in corners) if p[2]]
    if not on:
        raise AnchorError(f"occluder {name}: no corner of the box projects onto its lane")
    offs = [p[1] for p in on]
    if min(offs) < 0 < max(offs) or 0 in offs:
        raise AnchorError(f"occluder {name}: the box crosses the lane's centreline (corners at "
                          f"offsets {min(offs):.3f} to {max(offs):.3f} m), so it has no "
                          "lane-side edge")
    near_s, far_s = min(p[0] for p in on), max(p[0] for p in on)
    edge = min(offs, key=abs)
    rx, ry, _ = lane_point(lane, far_s, edge)
    return {"near_s": near_s, "far_s": far_s, "edge_offset": edge, "reveal_s": far_s,
            "reveal_offset": edge, "reveal_x": rx, "reveal_y": ry}


def _occluder_functions(name, a, anchors):
    """{"anchor.<name>.<field>": f(s)} of an occluder anchor {kind: occluder, lane, center,
    dimensions, offset, h}: the fields of its box with the box's frame at lane position
    (s, offset), turned h from the lane."""
    lane_name = a.get("lane")
    lane = (anchors or {}).get(lane_name)
    if not isinstance(lane, dict) or lane.get("kind", "lane") != "lane":
        raise AnchorError(f"occluder {name}: lane {lane_name!r} is not a lane anchor of this "
                          f"world (its anchors: {', '.join(sorted(anchors or {}))})")
    _centreline(lane, f"occluder {name}: lane {lane_name}")
    try:
        center = [float(v) for v in a["center"]]
        dims = [float(v) for v in a["dimensions"]]
        offset, h = float(a.get("offset", 0.0)), float(a.get("h", 0.0))
    except (KeyError, TypeError, ValueError):
        raise AnchorError(f"occluder {name}: {{lane, center, dimensions, offset, h}}, with "
                          "center and dimensions lists of numbers") from None

    def field(f):
        def at(s):
            return occluder_fields(lane, box_on_lane(lane, s, offset, center, dims, h), name)[f]
        return at
    return {f"anchor.{name}.{f}": field(f) for f in OCCLUDER_FIELDS}
