"""Issue 245: a knob's prop layout, per slot.

The batch compiles a bound layout's props as it compiles any MiscObject: role `prop`, a box at
its Init pose. The placements are seats' own (`scensim.layouts.for_run`: the same lanelet,
lanelet-local s, offset and heading), present only in the slots whose knob value adds them
(`Compiled.present0`); each slot records the layouts it holds and their sha256. A prop that
two layouts or a layout and the scenario both write is refused by name, as on seats; a seats
run's own copy, which already holds its layout's props at those placements, compiles as is.
The ego here is played back from truth (issue 244), the only way cs3_layout runs."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(SRC / "sim_vehicle_ecu"))

try:
    import torch
except ImportError:
    torch = None
DT = 0.05

BARRIER = {"category": "obstacle", "model": "static.prop.streetbarrier", "mass": 50,
           "box": {"center": [0, 0, 0.55], "dimensions": [0.4, 1.2, 1.1]}, "h": 1.5708}
LAYOUT = {"layout": 1, "props": {
    f"barrier_{k}": dict(BARRIER, at={"lane": "west_street", "s": 20, "offset": off})
    for k, off in (("a", -1.3), ("b", 0.0), ("c", 1.3))}}
WORLD_KNOBS = {"works": {"values": {"none": None, "closed": {"layout": "west_street_closed"}},
                         "default": "none"}}
# west_street: lanelet 6583, 224.22 m, heading pi (anchors as test_layouts.py's)
X0, Y0 = 325.64, -129.52
XOSC = """<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="2" date="2026-12-02T00:00:00" author="t" description="t">
    <Properties><Property name="scensim.knob.works" value="param:closure"/></Properties>
  </FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="closure" parameterType="string" value="closed"/>
  </ParameterDeclarations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01"/></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego"><Vehicle name="c"><BoundingBox><Center x="0" y="0" z="0"/>
      <Dimensions length="4" width="2" height="1.5"/></BoundingBox></Vehicle>
      <ObjectController><Controller name="e"><Properties><Property name="isEgo" value="true"/>
      </Properties></Controller></ObjectController></ScenarioObject>
  </Entities>
  <Storyboard><Init><Actions>
    <Private entityRef="ego"><PrivateAction><TeleportAction><Position>
      <WorldPosition x="{ex}" y="{ey}" h="3.141592653589793"/></Position></TeleportAction>
    </PrivateAction></Private>
  </Actions></Init><StopTrigger/></Storyboard></OpenSCENARIO>"""


class WestStreet:
    """Lane 6583 as a straight line along -x from (X0, Y0); offset to the left (-y)."""

    def lane_pose(self, lanes, s, offset):
        s = torch.as_tensor(s, dtype=torch.float64)
        off = torch.as_tensor(offset, dtype=torch.float64)
        return X0 - s, Y0 - off, torch.full_like(s, math.pi)

    def route(self, x, y, yaw, length, points):
        k = torch.linspace(0, length, points, dtype=torch.float64)
        px = x[..., None] + k * torch.cos(yaw)[..., None]
        py = y[..., None] + k * torch.sin(yaw)[..., None]
        return torch.stack([px, py], -1)

    def speed_limit(self, x, y):
        return 11.17


def project(d, layout=LAYOUT, ego_at=(X0 - 60.0, Y0), xosc=None):
    """A testbench on Town01 whose west_street is resolved, layout west_street_closed, and
    scenarios/cs3.xosc (the knob works bound to closure)."""
    from scensim_sampler import anchors as A
    d = Path(d)
    (d / "scenarios").mkdir(parents=True)
    (d / "testbench.yaml").write_text(yaml.safe_dump(
        {"simulator": "carla", "maps": ["Town01"], "world": {"knobs": WORLD_KNOBS}}))
    md = d / "assets" / "maps" / "Town01"
    md.mkdir(parents=True)
    (md / "lanelet2_map.osm").write_text("<osm town01/>")
    lane = {"kind": "lane", "lanelets": [{"id": 6583, "from_s": 0.0, "to_s": 224.22}],
            "length": 224.22, "speed_limit": 11.17, "start_x": X0, "start_y": Y0,
            "end_x": 101.42, "end_y": Y0, "heading_s": [0.0, 224.22],
            "heading": [math.pi, math.pi], "heading_max_error": 0.0,
            "x": [X0, 101.42], "y": [Y0, Y0]}
    (md / A.RESOLVED).write_text(json.dumps({"format": A.FORMAT, "version": A.VERSION,
                                             "centerline": A.LINE, "map": "Town01",
                                             "map_sha256": A.map_digest(md),
                                             "anchors": {"west_street": lane}}))
    ld = d / "layouts" / "Town01"
    ld.mkdir(parents=True)
    (ld / "west_street_closed.yaml").write_text(yaml.safe_dump(layout))
    p = d / "scenarios" / "cs3.xosc"
    p.write_text(xosc or XOSC.format(ex=ego_at[0], ey=ego_at[1]))
    return d, p


def rec(closure):
    return {"values": {"closure": closure}, "seeds": {"scenario": 7}}


@unittest.skipIf(torch is None, "torch is not importable here")
class LayoutProps(unittest.TestCase):
    def setUp(self):
        from scensim_batch import compile as C
        from scensim import layouts as L
        self.C, self.L = C, L
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def compile(self, closures, **kw):
        d, p = project(self.tmp.name, **kw)
        return d, p, self.C.compile_scenario(p, [rec(c) for c in closures], WestStreet(),
                                             ego="truth", project=d)

    def test_the_props_stand_where_seats_places_them_in_the_slots_that_bind_them(self):
        d, p, c = self.compile(["none", "closed"])
        lay = self.L.for_run(d, p, {"closure": "closed"}, WORLD_KNOBS, "Town01")
        (only,) = lay
        names = [q["name"] for q in only["props"]]
        self.assertEqual(names, ["barrier_a", "barrier_b", "barrier_c"])
        self.assertIsNotNone(c.present0)
        w = WestStreet()
        for q in only["props"]:
            i = c.index(q["name"])
            e = c.entities[i]
            self.assertEqual((e.role, e.kind), ("prop", "misc"))
            self.assertEqual((e.length, e.width, e.height), (0.4, 1.2, 1.1))
            self.assertEqual(c.present0[:, i].tolist(), [False, True])
            px, py, pyaw = w.lane_pose([q["lanelet"]], [q["s"]], [q["offset"]])
            self.assertAlmostEqual(c.x[1, i].item(), px.item(), delta=1e-9)
            self.assertAlmostEqual(c.y[1, i].item(), py.item(), delta=1e-9)
            self.assertAlmostEqual(c.yaw[1, i].item(), pyaw.item() + q["h"], delta=1e-9)
        self.assertTrue(bool(c.present0[:, c.index("ego")].all()))
        self.assertEqual(c.layouts[0], [])
        self.assertEqual(c.layouts[1], [{"knob": "works", "layout": "west_street_closed",
                                         "sha256": only["sha256"]}])

    def test_no_slot_binds_a_layout_no_prop_is_added(self):
        _d, _p, c = self.compile(["none", "none"])
        self.assertEqual([e.name for e in c.entities], ["ego"])
        self.assertIsNone(c.present0)
        self.assertEqual(c.layouts, [[], []])

    def test_without_the_project_the_knob_is_refused_as_before(self):
        d, p = project(self.tmp.name)
        with self.assertRaisesRegex(self.C.CompileError, "world knob works"):
            self.C.compile_scenario(p, [rec("closed")], WestStreet(), ego="truth")

    def test_a_batched_policy_is_refused_by_name(self):
        d, p = project(self.tmp.name)
        with self.assertRaisesRegex(self.C.CompileError, "physical contact"):
            self.C.compile_scenario(p, [rec("closed")], WestStreet(), project=d)

    def test_a_prop_the_scenario_already_names_elsewhere_is_two_writers(self):
        """An entity named barrier_b that is not the layout's (another pose): refused, as
        seats' inject refuses it."""
        clash = XOSC.format(ex=X0 - 60.0, ey=Y0).replace(
            "</Entities>", '<ScenarioObject name="barrier_b"><MiscObject name="cone" '
            'miscObjectCategory="obstacle" mass="1"><BoundingBox><Center x="0" y="0" z="0"/>'
            '<Dimensions length="0.4" width="0.4" height="0.7"/></BoundingBox></MiscObject>'
            '</ScenarioObject></Entities>').replace(
            "</Actions></Init>", '<Private entityRef="barrier_b"><PrivateAction><TeleportAction>'
            '<Position><WorldPosition x="200" y="-129.52" h="0"/></Position></TeleportAction>'
            '</PrivateAction></Private></Actions></Init>')
        with self.assertRaisesRegex(self.C.CompileError, "barrier_b.*two writers"):
            self.compile(["closed"], xosc=clash)

    def test_a_seats_runs_copy_compiles_as_it_is(self):
        """The run's copy (layouts.write_copy) holds the props already, at seats' placements:
        compiled once each, present where the copy's value binds them, recorded as the
        copy's."""
        d, p = project(self.tmp.name)
        lay = self.L.for_run(d, p, {"closure": "closed"}, WORLD_KNOBS, "Town01")
        run = Path(self.tmp.name) / "run"
        run.mkdir()
        copy = Path(self.L.write_copy(p, lay, run)["path"])
        c = self.C.compile_scenario(copy, [rec("closed")], WestStreet(), ego="truth", project=d)
        names = [e.name for e in c.entities]
        self.assertEqual(names, ["ego", "barrier_a", "barrier_b", "barrier_c"])
        self.assertEqual(c.layouts, [[{"knob": "works", "layout": "west_street_closed",
                                       "sha256": lay[0]["sha256"]}]])
        # the copy holds them in every slot: a slot whose value adds none cannot run on it
        with self.assertRaisesRegex(self.C.CompileError, "the scenario's copy"):
            self.C.compile_scenario(copy, [rec("closed"), rec("none")], WestStreet(),
                                    ego="truth", project=d)

    def test_an_ego_overlaps_a_barrier_only_where_it_stands(self):
        """The ego held at west_street s 20 (TruthPlayback): it overlaps barrier_b in the
        closed slot and nothing in the other."""
        try:
            from scensim_batch import core, playback, storyboard as sb
            from sim_vehicle_ecu import batch as ecu_batch
        except ImportError as e:
            self.skipTest(f"BatchRun does not import here: {e}")
        _d, _p, c = self.compile(["none", "closed"], ego_at=(X0 - 20.0, Y0))
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1, 1])
        ego = {"x": X0 - 20.0, "y": Y0, "yaw": math.pi, "vx_map": 0.0, "vy_map": 0.0}
        run = core.BatchRun(c, WestStreet(), playback.TruthPlayback([ego], n=2), comp,
                            start_frames=0, step_time=DT)
        run.reset()
        b = c.index("barrier_b")
        self.assertEqual(sb.overlap(run.ctx, c.index("ego"), b).tolist(), [False, True])


@unittest.skipIf(torch is None, "torch is not importable here")
class LayoutAnchorSources(unittest.TestCase):
    """Issue 353: a layout's lanes come from the project's fetched map. A project whose map is
    not fetched is refused by name (as the seats runner refuses it, issue 159), not as a lane
    the world lacks; and a replay given the map's anchors twice (agreement_run's --map and the
    project's map) is refused when the two files differ."""

    def setUp(self):
        from scensim_batch import compile as C
        from scensim_sampler import anchors as A
        self.C, self.A = C, A
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.d, self.p = project(Path(self.tmp.name) / "p")
        self.mine = self.d / "assets" / "maps" / "Town01" / A.RESOLVED

    def compile(self, closures=("closed",), **kw):
        return self.C.compile_scenario(self.p, [rec(c) for c in closures], WestStreet(),
                                       ego="truth", project=self.d, **kw)

    def other(self, data):
        f = Path(self.tmp.name) / "map" / self.A.RESOLVED
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_bytes(data)
        return f

    def test_a_map_not_fetched_is_refused_by_name(self):
        import shutil
        shutil.rmtree(self.d / "assets")
        with self.assertRaisesRegex(self.C.CompileError,
                                    r"map Town01 is not fetched \(assets/maps/Town01\)"):
            self.compile()

    def test_the_same_anchors_twice_compile(self):
        c = self.compile(anchors_file=self.other(self.mine.read_bytes()))
        self.assertIn("barrier_a", [e.name for e in c.entities])

    def test_two_different_anchor_files_are_refused_naming_both(self):
        f = self.other(self.mine.read_bytes() + b"\n")
        with self.assertRaisesRegex(self.C.CompileError, "two sources") as cm:
            self.compile(anchors_file=f)
        for path in (f, self.mine):
            self.assertIn(str(path), str(cm.exception))

    def test_a_missing_project_file_against_a_given_one_is_two_sources(self):
        f = self.other(self.mine.read_bytes())
        self.mine.unlink()
        with self.assertRaisesRegex(self.C.CompileError, "two sources"):
            self.compile(anchors_file=f)

    def test_no_layout_bound_checks_neither(self):
        import shutil
        shutil.rmtree(self.d / "assets")
        f = self.other(b"{}")
        c = self.compile(closures=("none",), anchors_file=f)
        self.assertNotIn("barrier_a", [e.name for e in c.entities])

    def test_agreement_run_hands_its_map_anchors_to_the_compile(self):
        import importlib.util
        import types
        from unittest import mock
        spec = importlib.util.spec_from_file_location(
            "agreement_run", SRC / "scensim_batch" / "scripts" / "agreement_run.py")
        ar = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(ar)
            from scensim_batch import world_lanelet
        except ImportError as e:   # aib or lanelet2 absent: the compile tests above stand
            self.skipTest(f"agreement_run does not import here: {e}")
        self.assertIsNone(ar.anchors_file(types.SimpleNamespace(map="")))
        md = Path(self.tmp.name) / "map"
        self.assertEqual(ar.anchors_file(types.SimpleNamespace(map=str(md))),
                         md / self.A.RESOLVED)
        trace = types.SimpleNamespace(episode=types.SimpleNamespace(step_time=0.05),
                                      frames=[types.SimpleNamespace(frame=f) for f in range(5)])
        a = types.SimpleNamespace(world="w.json", map=str(md), record=None, scenario=str(self.p),
                                  route_points=121, project=str(self.d))
        seen = {}

        def compile_scenario(*args, **kw):
            seen.update(kw)
            raise self.C.CompileError("stop here")
        with mock.patch.object(world_lanelet.LaneletWorld, "load", return_value=object()), \
                mock.patch.object(self.C, "compile_scenario", compile_scenario), \
                mock.patch.object(ar, "resolved_anchors", return_value={}):
            with self.assertRaisesRegex(self.C.CompileError, "stop here"):
                ar.from_truth(a, Path(self.tmp.name), trace, 0,
                              types.SimpleNamespace(run_record=lambda d: {}))
        self.assertEqual(seen.get("anchors_file"), md / self.A.RESOLVED)


if __name__ == "__main__":
    unittest.main()
