"""A project's ground in the batch (issue 300): the surface maps a batch compiled with a
project runs on are the ones a seats run of that project runs on.

Seats links the testbench's ground.<map>.surfaces and ground.<map>.surface_maps into the
stack's state directory (scensim.ground.apply). The Isaac world server loads the base map at
world start, over the map directory's surfaces.yaml, and its wheels run on it whether or not
the scenario sets a RoadCondition. A scenario's scensim.surface_map names a map there, else in
the map directory's surfaces/ (surfaces.named_maps). scensim.zones.find_map resolves both the
same way from the project, and the batch now takes its maps from it."""
import re
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_road_condition import CATALOGS, SOIL, SURFACE_MAPS, WET, START_FRAMES, DT  # noqa: E402
from test_speed_profile_executor import torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402

ROUTE = SOIL / "ground" / "town01_route.yaml"     # gravel_patch, ice_at_goal, ...
MUD = SOIL / "ground" / "town01_mud.yaml"         # a soil zone, mud_road
ZONE = '<Property name="scensim.zone.gravel_patch.class" value="dirt" />'


def scenario(dest: Path, init_properties=None, no_road=False) -> Path:
    """town01_wet, its Init RoadCondition given `init_properties` (Property elements), or every
    RoadCondition removed (`no_road`: time of day and weather alone)."""
    text = WET.read_text()
    if no_road:
        text = re.sub(r"\s*<RoadCondition [^>]*/>", "", text)
    elif init_properties:
        text = text.replace(
            '<RoadCondition frictionScaleFactor="$friction_scale" wetness="moist" />',
            '<RoadCondition frictionScaleFactor="$friction_scale" wetness="moist">'
            f'<Properties>{init_properties}</Properties></RoadCondition>', 1)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(text)
    return dest


def project(root: Path, ground=None, map_dir=None) -> Path:
    """A testbench at `root` whose ground.Town01 is `ground` ({key: source file}; surface_maps
    {name: source file}), the files copied into the project; `map_dir` {relative path: source
    file}: files in its assets/maps/Town01/ (the map directory's own)."""
    import yaml
    g = {}
    for k, f in (ground or {}).items():
        if k == "surface_maps":
            g[k] = {}
            for n, src in f.items():
                rel = f"ground/{n}.yaml"
                (root / "ground").mkdir(parents=True, exist_ok=True)
                shutil.copy(src, root / rel)
                g[k][n] = rel
        else:
            rel = f"ground/{k}_{Path(f).name}"
            (root / "ground").mkdir(parents=True, exist_ok=True)
            shutil.copy(f, root / rel)
            g[k] = rel
    for rel, src in (map_dir or {}).items():
        p = root / "assets" / "maps" / "Town01" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(src, p)
    doc = {"simulator": "isaac", "maps": ["Town01"]}
    if g:
        doc["ground"] = {"Town01": g}
    root.mkdir(parents=True, exist_ok=True)
    (root / "testbench.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
    return root


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheProjectsGroundReachesTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)
        self.tmp = Path(tempfile.mkdtemp(prefix="batch_ground_"))
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def compile_(self, xosc, proj, params=None, **kw):
        from scensim_batch import compile as C
        return C.compile_scenario(xosc, params or [{}], self.world, catalogs=CATALOGS,
                                  project=proj, **kw)

    def zone(self, smap, zid):
        return next(z for z in smap.zones if z.id == zid)

    def test_the_base_map_holds_the_zone_a_condition_sets(self):
        """after_rain's case: the Init sets gravel_patch, a zone of the project's
        ground.Town01.surfaces; the scenario names no map. Seats runs it on that map."""
        p = project(self.tmp / "p", {"surfaces": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc", ZONE)
        c = self.compile_(x, p, [{"values": {"friction_scale": 0.8}}] * 2)
        for k in range(2):
            cond, smap = c.road_init[k]
            self.assertEqual(Path(smap.path).name, f"surfaces_{ROUTE.name}")
            self.assertEqual(self.zone(smap, "gravel_patch").cls, "dirt")
            self.assertEqual(cond.friction_scale, 0.8)

    def test_without_a_project_the_zone_is_refused_as_before(self):
        """No project, no base map: the world's own, none on Town01."""
        from scensim_batch.compile import CompileError
        x = scenario(self.tmp / "s.xosc", ZONE)
        with self.assertRaises(CompileError) as e:
            self.compile_(x, None)
        self.assertIn("gravel_patch", str(e.exception))

    def test_the_base_map_is_in_force_without_a_road_condition(self):
        """The world server's wheels run on its map from world start: a scenario that sets no
        RoadCondition still runs on the project's map, every slot."""
        from scensim_isaac_world import surfaces
        p = project(self.tmp / "p", {"surfaces": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc", no_road=True)
        c = self.compile_(x, p, [{}, {}])
        self.assertTrue(c.road_used)
        for cond, smap in c.road_init:
            self.assertEqual(cond, surfaces.RoadCondition())
            self.assertEqual(self.zone(smap, "ice_at_goal").cls, "ice")

    def test_no_ground_no_road(self):
        """A project without ground and without a map file of its own: as before, no road."""
        p = project(self.tmp / "p")
        x = scenario(p / "scenarios" / "s.xosc", no_road=True)
        c = self.compile_(x, p)
        self.assertFalse(c.road_used)

    def test_the_map_directorys_own_surfaces_yaml(self):
        """No ground.Town01.surfaces: the map directory's surfaces.yaml, as find_map."""
        p = project(self.tmp / "p", map_dir={"surfaces.yaml": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc", ZONE)
        c = self.compile_(x, p)
        self.assertEqual(self.zone(c.road_init[0][1], "gravel_patch").cls, "dirt")

    def test_an_engine_without_the_road_refuses_the_base_map(self):
        """R1's rule on the base map: an engine that does not apply the road refuses the run
        rather than run it on the bare road unsaid."""
        from scensim_batch import core, playback
        from sim_vehicle_ecu import batch as ecu_batch
        p = project(self.tmp / "p", {"surfaces": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc", no_road=True)
        c = self.compile_(x, p)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])

        class Engine:
            pass

        with self.assertRaises(ValueError) as e:
            core.BatchRun(c, self.world, Engine(), comp, start_frames=START_FRAMES,
                          step_time=DT)
        self.assertIn("road condition", str(e.exception))

    def test_a_soil_zone_in_the_base_map_is_refused(self):
        """A base map with a soil zone is the soil layer, batch pending (R4), with or without a
        RoadCondition."""
        from scensim_batch.compile import CompileError
        p = project(self.tmp / "p", {"surfaces": MUD})
        x = scenario(p / "scenarios" / "s.xosc", no_road=True)
        with self.assertRaises(CompileError) as e:
            self.compile_(x, p)
        self.assertIn("soil", str(e.exception))
        self.assertIn("batch pending", str(e.exception))

    def test_a_named_map_from_the_testbench(self):
        """scensim.surface_map names ground.Town01.surface_maps' map."""
        p = project(self.tmp / "p", {"surface_maps": {"town01_route": ROUTE}})
        x = scenario(p / "scenarios" / "s.xosc",
                     '<Property name="scensim.surface_map" value="town01_route" />')
        c = self.compile_(x, p)
        self.assertEqual(Path(c.road_init[0][1].path).name, "town01_route.yaml")

    def test_a_named_map_from_the_map_directory(self):
        """No such testbench entry: the map directory's surfaces/<name>.yaml."""
        p = project(self.tmp / "p", map_dir={"surfaces/town01_route.yaml": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc",
                     '<Property name="scensim.surface_map" value="town01_route" />')
        c = self.compile_(x, p)
        self.assertEqual(self.zone(c.road_init[0][1], "ice_at_goal").cls, "ice")

    def test_a_project_and_surface_maps_are_two_writers(self):
        """The maps come from the project or from surface_maps, never both."""
        from scensim_batch.compile import CompileError
        p = project(self.tmp / "p", {"surfaces": ROUTE})
        x = scenario(p / "scenarios" / "s.xosc", ZONE)
        with self.assertRaises(CompileError) as e:
            self.compile_(x, p, surface_maps=SURFACE_MAPS)
        self.assertIn("surface_maps", str(e.exception))
        self.assertIn("project", str(e.exception))


if __name__ == "__main__":
    unittest.main()
