#!/usr/bin/env python3
"""Repairs to an SVL map's Lanelet2 export that Autoware cannot drive as drawn, applied after
svl_to_autoware.py (issue #375).

    svl_map_fixes.py IN_OSM OUT_OSM --map shalun

IN_OSM is svl_to_autoware.py's `lanelet2_map.osm` (map_version svl-1); OUT_OSM gets the repaired
map, map_version svl-2. The input is checked against the geometry the repairs expect, and any
difference stops the script before it writes anything.

Shalun (SVL asset fce86ba3), two defects of SVL's own export:

- Curbstones 2312, 2339 and 2387 are the right bounds of straight junction lanelets (2313, 2340,
  2388), drawn from one corner kerb across a road mouth to the next. Ten other junction lanelets
  cross them, and Autoware's lane departure checker (boundary_types_to_detect: curbstone) then
  reports a departure there and the MRM handler stops the car. They become `virtual`, as the
  junction's other lanelet bounds are.
- Lanelet 1198, the right turn from 681 into 56 round an island's nose, is 3.4 m wide and its
  right bound runs 44 -> 1196 -> 44, a spike. The turn is 100 degrees round the nose, and a car
  has to swing out past 56's left line to make it, so Autoware's path optimizer stops the car
  short of the turn (enable_outside_drivable_area_stop). 1198 is redrawn: its right bound is
  the kerb from 44 to 45, its left bound an arc over the start of lane 71 from 675 to 41, and
  56 starts at 41 and 45. 56's left bound becomes a copy of 43 without node 42, so 56 and 71
  no longer share that bound (no lane change between them on that curve); 71 keeps 43. The
  spike's way 1197 and node 1196 are removed; 1195 stays, as lanelet 1248's bound.
"""
import argparse
import math
import sys
import xml.etree.ElementTree as ET

SHALUN_UTM_ZONE = 51
SHALUN_UTM_ORIGIN = (215743.6, 2546179.0)  # the SVL x/y frame's origin, UTM zone 51
SHALUN_CURBS_ACROSS_JUNCTIONS = (2312, 2339, 2387)
# 1198's new left bound: an arc about the turn's centre (MGRS-local), radius 6.5 m, which the
# front outer corner of a car turning round the nose at its smallest radius stays inside.
SHALUN_ARC_CENTER = (15794.06, 46125.16)
SHALUN_ARC_RADIUS = 6.5
SHALUN_ARC_DEG = (70.0, 50.0, 30.0, 10.0, -6.0)


def _fail(msg):
    raise SystemExit(f"svl_map_fixes: {msg}")


class Osm:
    def __init__(self, root):
        self.root = root
        self.nodes = {int(e.get("id")): e for e in root.iter("node")}
        self.ways = {int(e.get("id")): e for e in root.iter("way")}
        self.rels = {int(e.get("id")): e for e in root.iter("relation")}
        self.next_id = max([*self.nodes, *self.ways, *self.rels]) + 1
        # MGRS-local = SVL x/y + offset: read it off any node
        t = self.tags(next(iter(self.nodes.values())))
        self.offset = (float(t["local_x"]) - float(t["x"]), float(t["local_y"]) - float(t["y"]))

    @staticmethod
    def tags(el):
        return {t.get("k"): t.get("v") for t in el.findall("tag")}

    def way(self, wid):
        if wid not in self.ways:
            _fail(f"way {wid} is missing")
        return self.ways[wid]

    def refs(self, wid):
        return [int(n.get("ref")) for n in self.way(wid).findall("nd")]

    def bound(self, lanelet, role):
        if lanelet not in self.rels:
            _fail(f"lanelet {lanelet} is missing")
        for m in self.rels[lanelet].findall("member"):
            if m.get("role") == role:
                return int(m.get("ref"))
        _fail(f"lanelet {lanelet} has no {role} bound")

    def users(self, wid):
        """The lanelets that have way wid as a bound."""
        def bounds(rel):
            return [int(m.get("ref")) for m in rel.findall("member") if m.get("role") in ("left", "right")]
        return sorted(rid for rid, r in self.rels.items() if wid in bounds(r))

    def expect(self, cond, msg):
        if not cond:
            _fail(f"not the expected svl-1 geometry: {msg}")

    def _new_id(self):
        self.next_id += 1
        return self.next_id - 1

    def _insert(self, el, before):
        # keep the osm's order: nodes, then ways, then relations
        kids = list(self.root)
        at = next((i for i, k in enumerate(kids) if k.tag in before), len(kids))
        self.root.insert(at, el)

    def add_node(self, lx, ly, inv):
        x, y = lx - self.offset[0], ly - self.offset[1]
        lon, lat = inv.transform(SHALUN_UTM_ORIGIN[0] + x, SHALUN_UTM_ORIGIN[1] + y)
        nid = self._new_id()
        n = ET.Element("node", {"id": str(nid), "lat": f"{lat:.11f}", "lon": f"{lon:.11f}",
                                "visible": "true", "version": "1"})
        tags = (("x", f"{x:.4f}"), ("y", f"{y:.4f}"), ("ele", "0"), ("local_x", f"{lx:.4f}"), ("local_y", f"{ly:.4f}"))
        for k, v in tags:
            ET.SubElement(n, "tag", {"k": k, "v": v})
        self._insert(n, ("way", "relation"))
        self.nodes[nid] = n
        return nid

    def add_way(self, refs, tags):
        wid = self._new_id()
        w = ET.Element("way", {"id": str(wid), "visible": "true", "version": "1"})
        for r in refs:
            ET.SubElement(w, "nd", {"ref": str(r)})
        for k, v in tags.items():
            ET.SubElement(w, "tag", {"k": k, "v": v})
        self._insert(w, ("relation",))
        self.ways[wid] = w
        return wid

    def set_bound(self, lanelet, role, wid):
        for m in self.rels[lanelet].findall("member"):
            if m.get("role") == role:
                m.set("ref", str(wid))

    def remove_way(self, wid):
        self.root.remove(self.ways.pop(wid))

    def remove_node_if_unused(self, nid):
        if not any(nid in self.refs(w) for w in self.ways):
            self.root.remove(self.nodes.pop(nid))


def fix_shalun(osm, inv):
    # the input: checked before anything changes. The ways edited in place must have no other
    # lanelet, so that an edit cannot reach one.
    for cid, owner in zip(SHALUN_CURBS_ACROSS_JUNCTIONS, (2313, 2340, 2388)):
        osm.expect(osm.tags(osm.way(cid)).get("type") == "curbstone", f"way {cid} is not a curbstone")
        osm.expect(osm.users(cid) == [owner], f"way {cid} bounds {osm.users(cid)}, not only {owner}")
    osm.expect(osm.users(55) == [56], f"way 55 bounds {osm.users(55)}, not only 56")
    osm.expect(osm.users(1197) == [1198], f"way 1197 bounds {osm.users(1197)}, not only 1198")
    osm.expect(osm.bound(1198, "right") == 1197 and osm.refs(1197) == [44, 1196, 44],
               "1198's right bound is not 1197 = 44, 1196, 44")
    osm.expect(osm.bound(1198, "left") == 1195 and osm.refs(1195)[0] == 675 and osm.refs(1195)[-1] == 42,
               "1198's left bound is not 1195 from 675 to 42")
    osm.expect(osm.bound(56, "right") == 55 and osm.refs(55)[:2] == [44, 45], "56's right bound is not 55 from 44, 45")
    osm.expect(osm.bound(56, "left") == 43 and osm.refs(43)[-2:] == [41, 42], "56's left bound is not 43 ending 41, 42")
    osm.expect(osm.bound(71, "right") == 43, "71's right bound is not 43")

    for cid in SHALUN_CURBS_ACROSS_JUNCTIONS:
        w = osm.way(cid)
        for t in list(w.findall("tag")):
            if t.get("k") == "subtype":
                w.remove(t)
            elif t.get("k") == "type":
                t.set("v", "virtual")

    kerb = osm.tags(osm.way(55))
    osm.set_bound(1198, "right", osm.add_way([44, 45], kerb))
    osm.way(55).remove(osm.way(55).find("nd"))  # 55 starts at 45

    cx, cy = SHALUN_ARC_CENTER
    r = SHALUN_ARC_RADIUS
    arc = [osm.add_node(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)), inv)
           for a in SHALUN_ARC_DEG]
    osm.set_bound(1198, "left", osm.add_way([675, *arc, 41], {"type": "virtual"}))
    osm.set_bound(56, "left", osm.add_way(osm.refs(43)[:-1], osm.tags(osm.way(43))))

    osm.remove_way(1197)
    osm.remove_node_if_unused(1196)


FIXES = {"shalun": (fix_shalun, SHALUN_UTM_ZONE)}


def repair(in_osm, out_osm, map_name, inv=None):
    """Repair in_osm into out_osm. inv is the UTM inverse (pyproj's by default): anything with
    transform(easting, northing) -> (lon, lat). Nothing is written unless every check passes."""
    fix, zone = FIXES[map_name]
    if inv is None:
        from pyproj import Transformer

        inv = Transformer.from_crs(f"EPSG:{32600 + zone}", "EPSG:4326", always_xy=True)
    tree = ET.parse(in_osm)
    root = tree.getroot()
    meta = root.find("MetaInfo")
    if meta is None or meta.get("map_version") != "svl-1":
        _fail(f"{in_osm}: map_version is {None if meta is None else meta.get('map_version')}, not svl-1")
    fix(Osm(root), inv)
    meta.set("map_version", "svl-2")
    tree.write(out_osm, encoding="UTF-8", xml_declaration=True)
    print(f"{out_osm}: {map_name} repairs applied, map_version svl-2")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("in_osm")
    ap.add_argument("out_osm")
    ap.add_argument("--map", required=True, choices=sorted(FIXES))
    a = ap.parse_args(argv)
    repair(a.in_osm, a.out_osm, a.map)


if __name__ == "__main__":
    sys.exit(main())
