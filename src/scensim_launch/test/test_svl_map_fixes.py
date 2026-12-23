"""Unit tests for scripts/svl_import/svl_map_fixes.py (issue #375): the Shalun Lanelet2 repairs, on a
synthetic osm that holds only the elements the repairs touch, with SVL's ids and made-up
coordinates. The map itself is private and is not in the repository. The UTM inverse is a stub, so
the tests need no pyproj."""

import importlib.machinery
import importlib.util
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

_DIR = Path(__file__).resolve().parents[3] / "scripts" / "svl_import"
sys.path.insert(0, str(_DIR))
_loader = importlib.machinery.SourceFileLoader("svl_map_fixes", str(_DIR / "svl_map_fixes.py"))
_spec = importlib.util.spec_from_loader("svl_map_fixes", _loader)
smf = importlib.util.module_from_spec(_spec)
_loader.exec_module(smf)


class StubInverse:
    """Stands in for pyproj's UTM inverse: a fixed linear map, and the calls it was given."""

    def __init__(self):
        self.calls = []

    def transform(self, e, n):
        self.calls.append((e, n))
        return 120.0 + e * 1e-5, 23.0 + n * 1e-6


OX, OY = 15743.6, 46179.0  # Shalun's MGRS-local origin: local = SVL x/y + this

# node id: MGRS-local (x, y)
NODES = {
    31: (15700.0, 46100.0), 40: (15710.0, 46110.0), 41: (15712.0, 46115.0), 42: (15712.0, 46120.0),
    44: (15705.0, 46120.0), 45: (15706.0, 46115.0), 46: (15705.0, 46110.0),
    675: (15704.0, 46124.0), 1194: (15710.0, 46123.0), 1196: (15704.0, 46121.0),
    700: (15720.0, 46110.0), 2310: (15650.0, 46130.0), 2311: (15655.0, 46125.0), 2314: (15648.0, 46127.0),
    2330: (15680.0, 46130.0), 2331: (15682.0, 46140.0), 2332: (15677.0, 46131.0),
    2380: (15670.0, 46150.0), 2381: (15660.0, 46145.0), 2382: (15668.0, 46153.0),
}
WAYS = {
    43: ([31, 40, 41, 42], {"type": "line_thin", "subtype": "dashed", "color": "white"}),
    55: ([44, 45, 46], {"type": "curbstone", "subtype": "high"}),
    70: ([700, 31], {"type": "line_thin", "subtype": "solid"}),
    1195: ([675, 1194, 42], {"type": "virtual"}),
    1197: ([44, 1196, 44], {"type": "virtual"}),
    2312: ([2310, 2311], {"type": "curbstone", "subtype": "high"}),
    2339: ([2330, 2331], {"type": "curbstone", "subtype": "high"}),
    2387: ([2380, 2381], {"type": "curbstone", "subtype": "high"}),
    2315: ([2314, 2310], {"type": "line_thin", "subtype": "dashed"}),
    2333: ([2332, 2330], {"type": "line_thin", "subtype": "dashed"}),
    2383: ([2382, 2380], {"type": "line_thin", "subtype": "dashed"}),
}
RELS = {  # lanelet: (left, right)
    56: (43, 55), 71: (70, 43), 1198: (1195, 1197), 1248: (70, 1195),
    2313: (2315, 2312), 2340: (2333, 2339), 2388: (2383, 2387),
}


def _write_osm(path, map_version="svl-1"):
    root = ET.Element("osm", {"version": "0.6", "generator": "LGSVL Simulator"})
    ET.SubElement(root, "MetaInfo", {"format_version": "1.2.0", "map_version": map_version})
    for nid, (lx, ly) in NODES.items():
        n = ET.SubElement(root, "node", {"id": str(nid), "lat": "23.0", "lon": "120.2",
                                         "visible": "true", "version": "1"})
        for k, v in (("x", lx - OX), ("y", ly - OY), ("ele", 0.0), ("local_x", lx), ("local_y", ly)):
            ET.SubElement(n, "tag", {"k": k, "v": f"{v:.4f}"})
    for wid, (refs, tags) in WAYS.items():
        w = ET.SubElement(root, "way", {"id": str(wid), "visible": "true", "version": "1"})
        for r in refs:
            ET.SubElement(w, "nd", {"ref": str(r)})
        for k, v in tags.items():
            ET.SubElement(w, "tag", {"k": k, "v": v})
    for rid, (left, right) in RELS.items():
        r = ET.SubElement(root, "relation", {"id": str(rid), "visible": "true", "version": "1"})
        ET.SubElement(r, "member", {"type": "way", "role": "left", "ref": str(left)})
        ET.SubElement(r, "member", {"type": "way", "role": "right", "ref": str(right)})
        for k, v in (("type", "lanelet"), ("subtype", "road")):
            ET.SubElement(r, "tag", {"k": k, "v": v})
    ET.ElementTree(root).write(path, encoding="UTF-8", xml_declaration=True)


def _run(src, dst, inv=None):
    smf.repair(str(src), str(dst), "shalun", inv or StubInverse())


@pytest.fixture
def fixed(tmp_path):
    src, dst = tmp_path / "in.osm", tmp_path / "out.osm"
    _write_osm(src)
    _run(src, dst)
    return ET.parse(dst).getroot()


def _way(root, wid):
    return root.find(f"way[@id='{wid}']")


def _tags(el):
    return {t.get("k"): t.get("v") for t in el.findall("tag")}


def _refs(way):
    return [int(n.get("ref")) for n in way.findall("nd")]


def _bound(root, lanelet, role):
    rel = root.find(f"relation[@id='{lanelet}']")
    return int(next(m.get("ref") for m in rel.findall("member") if m.get("role") == role))


def _xy(root, nid):
    t = _tags(root.find(f"node[@id='{nid}']"))
    return float(t["local_x"]), float(t["local_y"])


def test_the_junction_curbs_become_virtual(fixed):
    for wid in (2312, 2339, 2387):
        assert _tags(_way(fixed, wid)) == {"type": "virtual"}


def test_1198_inner_edge_is_the_kerb_and_56_starts_at_45(fixed):
    right = _way(fixed, _bound(fixed, 1198, "right"))
    assert _refs(right) == [44, 45]
    assert _tags(right) == {"type": "curbstone", "subtype": "high"}
    assert _bound(fixed, 56, "right") == 55
    assert _refs(_way(fixed, 55)) == [45, 46]


def test_1198_outer_edge_is_an_arc_from_675_to_41(fixed):
    left = _way(fixed, _bound(fixed, 1198, "left"))
    refs = _refs(left)
    assert refs[0] == 675 and refs[-1] == 41 and len(refs) == 2 + len(smf.SHALUN_ARC_DEG)
    assert _tags(left) == {"type": "virtual"}
    cx, cy = smf.SHALUN_ARC_CENTER
    for nid, deg in zip(refs[1:-1], smf.SHALUN_ARC_DEG):
        x, y = _xy(fixed, nid)
        assert math.hypot(x - cx, y - cy) == pytest.approx(smf.SHALUN_ARC_RADIUS, abs=1e-3)
        assert math.degrees(math.atan2(y - cy, x - cx)) == pytest.approx(deg, abs=1e-3)


def test_new_nodes_carry_svl_xy_and_a_utm_lat_lon(tmp_path):
    src, dst = tmp_path / "in.osm", tmp_path / "out.osm"
    _write_osm(src)
    inv = StubInverse()
    _run(src, dst, inv)
    root = ET.parse(dst).getroot()
    arc = _refs(_way(root, _bound(root, 1198, "left")))[1:-1]
    assert len(inv.calls) == len(arc)
    for nid, (e, n) in zip(arc, inv.calls):
        node = root.find(f"node[@id='{nid}']")
        t = _tags(node)
        x, y = float(t["x"]), float(t["y"])
        assert float(t["local_x"]) == pytest.approx(x + OX, abs=1e-3)
        assert float(t["local_y"]) == pytest.approx(y + OY, abs=1e-3)
        # the inverse gets UTM: the SVL frame's origin plus x/y
        assert (e, n) == pytest.approx((215743.6 + x, 2546179.0 + y), abs=1e-3)
        lon, lat = inv.transform(e, n)
        assert float(node.get("lat")) == pytest.approx(lat, abs=1e-9)
        assert float(node.get("lon")) == pytest.approx(lon, abs=1e-9)


def test_56_left_bound_starts_at_41_and_71_keeps_43(fixed):
    left = _way(fixed, _bound(fixed, 56, "left"))
    assert _refs(left) == [31, 40, 41]
    assert _tags(left) == _tags(_way(fixed, 43))
    assert _bound(fixed, 71, "right") == 43
    assert _refs(_way(fixed, 43)) == [31, 40, 41, 42]


def test_the_spike_is_removed_and_1248_keeps_1195(fixed):
    assert _way(fixed, 1197) is None
    assert fixed.find("node[@id='1196']") is None
    assert _bound(fixed, 1248, "right") == 1195
    assert _refs(_way(fixed, 1195)) == [675, 1194, 42]


def test_new_ids_are_unique_and_above_the_old_ones(fixed):
    ids = [int(e.get("id")) for e in fixed if e.tag in ("node", "way", "relation")]
    assert len(ids) == len(set(ids))
    old = set(NODES) | set(WAYS) | set(RELS)
    assert all(i > max(old) for i in set(ids) - old)


def test_the_map_version_becomes_svl_2(fixed):
    assert fixed.find("MetaInfo").get("map_version") == "svl-2"


def test_nodes_come_before_ways_before_relations(fixed):
    order = [e.tag for e in fixed if e.tag in ("node", "way", "relation")]
    assert order == sorted(order, key=["node", "way", "relation"].index)


def _refused(tmp_path, edit=None, map_version="svl-1", match=""):
    src, dst = tmp_path / "in.osm", tmp_path / "out.osm"
    _write_osm(src, map_version=map_version)
    if edit:
        tree = ET.parse(src)
        edit(tree.getroot())
        tree.write(src, encoding="UTF-8", xml_declaration=True)
    with pytest.raises(SystemExit, match=match):
        _run(src, dst)
    assert not dst.exists()


def test_a_map_already_fixed_is_refused(tmp_path):
    _refused(tmp_path, map_version="svl-2", match="svl-1")


def test_a_map_whose_55_starts_elsewhere_is_refused(tmp_path):
    _refused(tmp_path, lambda r: _way(r, 55).find("nd").set("ref", "45"), match="55")


def test_a_map_whose_2312_is_no_curbstone_is_refused(tmp_path):
    def edit(r):
        next(t for t in _way(r, 2312).findall("tag") if t.get("k") == "type").set("v", "virtual")
    _refused(tmp_path, edit, match="2312")


def test_a_map_whose_1197_changed_is_refused(tmp_path):
    _refused(tmp_path, lambda r: _way(r, 1197).findall("nd")[1].set("ref", "45"), match="1197")


def test_a_bound_with_a_second_lanelet_is_refused(tmp_path):
    def edit(r):  # 1248 takes 55 as its right bound: an in-place edit of 55 would reach it
        rel = r.find("relation[@id='1248']")
        next(m for m in rel.findall("member") if m.get("role") == "right").set("ref", "55")
    _refused(tmp_path, edit, match="55")
