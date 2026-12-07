"""The occluder anchor (roadmap 093 D2, 092 K9; the user's ruling 2026-12-07: from a scenario
entity first, K9f-b's layout props reusing the rule): a box beside a lane gives the lane's
`near_s`, `far_s`, `edge_offset`, `reveal_s`, `reveal_offset`, `reveal_x`, `reveal_y` (names
agreed with 243):

- s is the lane anchor's arc length (SSv2's centreline, K9a), increasing along the lane's
  direction; near and far are the least and greatest s of the box's footprint corners;
- `edge_offset` is the signed lateral offset (+ left, OpenSCENARIO's) of the corner nearest the
  centreline: the box's lane-side edge;
- the reveal point is exactly (far_s, edge_offset), no margin (a clearance is the binding's
  arithmetic);
- refused by name: a box no corner of which projects onto the lane, and one that crosses the
  centreline (no single side).

A box placed on the lane (`box_on_lane`: lane s, offset, h relative to the lane, the box's
centre offset in its own frame) is placed by the rule K9f-b's props use (scensim.layouts)."""
import math
import unittest

from scensim_sampler import anchors as A


def straight(length=100.0, step=0.5):
    n = int(round(length / step))
    ss = [i * step for i in range(n + 1)]
    return {"kind": "lane", "length": length, "heading_s": ss, "heading": [0.0] * len(ss),
            "x": list(ss), "y": [0.0] * len(ss), "lanelets": [{"id": 7, "from_s": 0.0,
                                                               "to_s": length}],
            "speed_limit": 13.9, "start_x": 0.0, "start_y": 0.0, "end_x": length, "end_y": 0.0}


R = 30.0


def arc(length=60.0, step=0.05):
    """A left turn of radius R from the origin heading +x: its centre at (0, R)."""
    n = int(round(length / step))
    ss = [i * step for i in range(n + 1)]
    return {"kind": "lane", "length": length, "heading_s": ss, "heading": [s / R for s in ss],
            "x": [R * math.sin(s / R) for s in ss], "y": [R - R * math.cos(s / R) for s in ss],
            "lanelets": [{"id": 9, "from_s": 0.0, "to_s": length}]}


VAN = {"center": [0.0, 0.0, 1.1], "dimensions": [5.2, 2.0, 2.2]}


class Straight(unittest.TestCase):
    def test_a_box_left_of_the_lane(self):
        box = A.box_on_lane(straight(), 40.0, 3.0, VAN["center"], VAN["dimensions"])
        f = A.occluder_fields(straight(), box)
        self.assertAlmostEqual(f["near_s"], 37.4, places=9)
        self.assertAlmostEqual(f["far_s"], 42.6, places=9)
        self.assertAlmostEqual(f["edge_offset"], 2.0, places=9)
        self.assertEqual((f["reveal_s"], f["reveal_offset"]), (f["far_s"], f["edge_offset"]))
        self.assertAlmostEqual(f["reveal_x"], 42.6, places=9)
        self.assertAlmostEqual(f["reveal_y"], 2.0, places=9)

    def test_a_box_right_of_the_lane_has_a_negative_edge(self):
        box = A.box_on_lane(straight(), 40.0, -3.0, VAN["center"], VAN["dimensions"])
        self.assertAlmostEqual(A.occluder_fields(straight(), box)["edge_offset"], -2.0, places=9)

    def test_the_boxs_centre_is_its_bounding_box_centre_not_the_origin(self):
        # a Model 3: its body 1.4 m ahead of its origin (doc-240)
        car = A.box_on_lane(straight(), 40.0, 3.0, [1.4, 0.0, 0.7], [4.79, 2.06, 1.44])
        f = A.occluder_fields(straight(), car)
        self.assertAlmostEqual(f["near_s"], 40.0 + 1.4 - 4.79 / 2, places=9)
        self.assertAlmostEqual(f["far_s"], 40.0 + 1.4 + 4.79 / 2, places=9)

    def test_a_box_turned_on_the_lane(self):
        box = A.box_on_lane(straight(), 40.0, 4.0, [0.0, 0.0, 0.5], [2.0, 1.0, 1.0],
                            h=math.pi / 2)
        f = A.occluder_fields(straight(), box)
        self.assertAlmostEqual(f["near_s"], 39.5, places=9)
        self.assertAlmostEqual(f["far_s"], 40.5, places=9)
        self.assertAlmostEqual(f["edge_offset"], 3.0, places=9)

    def test_a_box_across_the_centreline_is_refused(self):
        box = A.box_on_lane(straight(), 40.0, 0.5, VAN["center"], VAN["dimensions"])
        with self.assertRaisesRegex(A.AnchorError, "crosses the lane's centreline"):
            A.occluder_fields(straight(), box)

    def test_a_box_off_the_lane_is_refused(self):
        box = A.box_on_lane(straight(), 100.0, 3.0, VAN["center"], VAN["dimensions"])
        box["x"] += 20.0
        with self.assertRaisesRegex(A.AnchorError, "no corner of the box projects onto"):
            A.occluder_fields(straight(), box)


class Curved(unittest.TestCase):
    def corners(self, box):
        c, s = math.cos(box["yaw"]), math.sin(box["yaw"])
        hl, hw = box["length"] / 2, box["width"] / 2
        return [(box["x"] + c * u - s * v, box["y"] + s * u + c * v)
                for u, v in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw))]

    def test_s_and_offset_follow_the_centreline(self):
        lane = arc()
        box = A.box_on_lane(lane, 20.0, -3.0, VAN["center"], VAN["dimensions"])
        f = A.occluder_fields(lane, box)
        # on the arc, a point's s is R times its angle about the centre, its offset R less its
        # distance from the centre (+ left: toward the centre of a left turn)
        polar = [(R * math.atan2(x, R - y), R - math.hypot(x, y - R))
                 for x, y in self.corners(box)]
        self.assertAlmostEqual(f["near_s"], min(p[0] for p in polar), delta=2e-3)
        self.assertAlmostEqual(f["far_s"], max(p[0] for p in polar), delta=2e-3)
        self.assertAlmostEqual(f["edge_offset"], max(p[1] for p in polar), delta=2e-3)

    def test_the_reveal_point_is_on_the_lane_at_far_s_and_edge_offset(self):
        lane = arc()
        f = A.occluder_fields(lane, A.box_on_lane(lane, 20.0, -3.0, VAN["center"],
                                                  VAN["dimensions"]))
        a = f["reveal_s"] / R
        self.assertAlmostEqual(f["reveal_x"], (R - f["reveal_offset"]) * math.sin(a), delta=2e-3)
        self.assertAlmostEqual(f["reveal_y"], R - (R - f["reveal_offset"]) * math.cos(a),
                               delta=2e-3)


class InExpressions(unittest.TestCase):
    """An occluder anchor {kind: occluder, lane, center, dimensions, offset, h} (its box from a
    scenario entity: its BoundingBox and its Init LanePosition's offset and heading) gives each
    field as a function of the entity's s along the lane, `anchor.<name>.<field>(s)`, so a
    drawn position is read per sample, as a lane's heading(s) is."""

    def anchors(self, **kw):
        occ = {"kind": "occluder", "lane": "road", "center": VAN["center"],
               "dimensions": VAN["dimensions"], "offset": 3.0, "h": 0.0, **kw}
        return {"road": straight(), "van_occl": occ}

    def test_each_field_is_a_function_of_the_entitys_s(self):
        numbers, functions = A.env(self.anchors())
        for field in A.OCCLUDER_FIELDS:
            self.assertIn(f"anchor.van_occl.{field}", functions)
        self.assertAlmostEqual(functions["anchor.van_occl.far_s"](40.0), 42.6, places=9)
        self.assertAlmostEqual(functions["anchor.van_occl.reveal_offset"](25.0), 2.0, places=9)
        self.assertFalse([k for k in numbers if k.startswith("anchor.van_occl.")])

    def test_an_occluder_on_an_undeclared_or_unresolved_lane_is_refused(self):
        with self.assertRaisesRegex(A.AnchorError, "occluder van_occl: lane 'nowhere'"):
            A.env(self.anchors(lane="nowhere"))
        a = self.anchors()
        a["road"] = {"kind": "lane", "lanelet": 7}
        with self.assertRaisesRegex(A.AnchorError, "centreline"):
            A.env(a)

    def test_a_box_across_the_centreline_is_refused_when_read(self):
        _, functions = A.env(self.anchors(offset=0.5))
        with self.assertRaisesRegex(A.AnchorError, "crosses the lane's centreline"):
            functions["anchor.van_occl.far_s"](40.0)


class TheLayoutsRule(unittest.TestCase):
    def test_box_on_lane_places_as_a_layout_prop_does(self):
        try:
            from scensim import layouts
        except ImportError as e:
            self.skipTest(f"scensim is not importable here ({e})")
        lane = arc()
        box = A.box_on_lane(lane, 20.0, -3.0, [0.0, 0.0, 1.1], VAN["dimensions"])
        self.assertEqual([box["x"], box["y"]], layouts._lane_xy(lane, 20.0, -3.0))


if __name__ == "__main__":
    unittest.main()
