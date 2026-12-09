"""The label raster (092 K2.3 R2, batch-executor.md section 11; issue 265 part 3): the SimReady
ground label a seats wheel finds, exported once from the Isaac world on a 0.25 m grid, so the
batch's wheels (which drive on a plane) give `SurfaceMap.at` the same label.

The file: the label under a downward ray at each cell's centre, the ray from 1 m above that
cell's ground (the map's nearest centre point's height: a wheel's suspension ray starts at the
wheel, so it hits the road, never a roof or a tree above it), the first collider hit, its
Q-code's label or unlabelled. It names the world file and its sha256; a run whose world differs
is refused. These tests need no Isaac: the export takes a raycast and a label lookup."""
import hashlib
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
ISAAC_WORLD = REPO / "src" / "scensim_isaac_world"
for p in (ISAAC_WORLD / "deps" / "scensim_world_protocol" / "scensim_world_server", ISAAC_WORLD):
    if p.is_dir() and str(p) not in sys.path:
        sys.path.append(str(p))

try:
    from scensim_isaac_world import surface_layer, surfaces
    surface_layer.peak_span()  # needs aib (the tyre's filter gain)
    WHY = None
except ImportError as e:  # no scensim_isaac_world or no aib in this Python
    surface_layer = surfaces = None
    WHY = str(e)

from test_road_wheels import ORIGINS, StubCar, four, shifted  # noqa: E402

QCODE = {"Road": "Q34442", "Terrain": "Q186131"}


def doc(points):
    """A map export with one lanelet whose centre line is `points` [(x, y, z)]."""
    return {"lanelets": {"1": {"centerline": [list(p) for p in points]}}}


def labelled_grid():
    """A 4 x 3 raster at 1 m from (10, 20): row 0 Road, row 1 Terrain, row 2 unlabelled."""
    from scensim_batch import ground_labels as gl
    grid = np.array([[1, 1, 1, 1], [2, 2, 2, 2], [0, 0, 0, 0]], dtype=np.uint8)
    return gl.Raster(grid=grid, names=["", "Road", "Terrain"], origin=(10.0, 20.0), cell=1.0,
                     world="${SCENSIM_CARLA_USD}/Town01/Town01_physics.usda",
                     world_sha256="ab" * 32)


class TheFile(unittest.TestCase):
    def test_a_point_reads_its_cells_label(self):
        r = labelled_grid()
        self.assertEqual(r.at(10.5, 20.5), "Road")
        self.assertEqual(r.at(13.99, 20.01), "Road")
        self.assertEqual(r.at(12.0, 21.5), "Terrain")
        self.assertIsNone(r.at(12.0, 22.5))          # unlabelled
        for x, y in ((9.99, 20.5), (14.0, 20.5), (12.0, 19.99), (12.0, 23.0)):
            self.assertIsNone(r.at(x, y), (x, y))    # off the raster: unlabelled

    def test_it_round_trips(self):
        import tempfile
        from scensim_batch import ground_labels as gl
        r = labelled_grid()
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "town01_labels.npz"
            gl.save(r, f)
            back = gl.load(f)
        self.assertTrue(np.array_equal(back.grid, r.grid))
        self.assertEqual((back.names, back.origin, back.cell, back.world, back.world_sha256),
                         (r.names, r.origin, r.cell, r.world, r.world_sha256))

    def test_another_version_is_refused(self):
        import tempfile
        from scensim_batch import ground_labels as gl
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "old.npz"
            gl.save(labelled_grid(), f)
            with np.load(f) as z:
                data = dict(z)
            data["version"] = np.array(gl.VERSION + 1)
            np.savez_compressed(f, **data)
            with self.assertRaises(gl.LabelsError) as e:
                gl.load(f)
        self.assertIn("version", str(e.exception))


class TheWorldMustBeTheRastersOwn(unittest.TestCase):
    def test_the_same_world_passes(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            usd = Path(d) / "Town01_physics.usda"
            usd.write_text("#usda 1.0\n")
            r = labelled_grid()
            r.world_sha256 = hashlib.sha256(usd.read_bytes()).hexdigest()
            r.check_world(usd)

    def test_another_world_is_refused_naming_both(self):
        import tempfile
        from scensim_batch import ground_labels as gl
        with tempfile.TemporaryDirectory() as d:
            usd = Path(d) / "Town01_physics.usda"
            usd.write_text("#usda 1.0\n# edited\n")
            r = labelled_grid()
            with self.assertRaises(gl.LabelsError) as e:
                r.check_world(usd)
        got = hashlib.sha256(b"#usda 1.0\n# edited\n").hexdigest()
        self.assertIn(r.world_sha256, str(e.exception))
        self.assertIn(got, str(e.exception))

    def test_the_world_is_read_from_the_maps_world_yaml(self):
        """`<map dir>/isaac/world.yaml`'s `usd:`, with `${SCENSIM_CARLA_USD}` expanded (as the
        Isaac world server reads it) and its `map_origin`."""
        import tempfile
        from scensim_batch import ground_labels as gl
        with tempfile.TemporaryDirectory() as d:
            md = Path(d) / "Town01"
            (md / "isaac").mkdir(parents=True)
            (md / "isaac" / "world.yaml").write_text(
                "usd: ${SCENSIM_CARLA_USD}/Town01/Town01_physics.usda\n"
                "map_origin: [1.0, -2.0, 0.0]\n")
            usd, origin = gl.map_world(md, env={"SCENSIM_CARLA_USD": "/data/carla-usd"})
        self.assertEqual(usd, Path("/data/carla-usd/Town01/Town01_physics.usda"))
        self.assertEqual(origin, (1.0, -2.0, 0.0))


class TheExport(unittest.TestCase):
    def test_the_grid_covers_the_map_and_a_margin_at_a_quarter_metre(self):
        from scensim_batch import ground_labels as gl
        x0, y0, nx, ny = gl.grid_of(doc([(0.0, 0.0, 0.0), (10.0, 5.0, 0.0)]), margin=2.0)
        self.assertEqual((x0, y0), (-2.0, -2.0))
        self.assertEqual(gl.CELL, 0.25)
        self.assertEqual((nx, ny), (56, 36))   # 14 m and 9 m

    def test_each_ray_starts_a_metre_above_the_nearest_centre_point(self):
        from scensim_batch import ground_labels as gl
        rays = []

        def raycast(origin, down, distance):
            rays.append((origin, down, distance))
            return None

        d = doc([(0.0, 0.0, 0.0), (10.0, 0.0, 3.0)])
        gl.export(d, raycast, label_of=lambda path: None, world=("w.usda", "00" * 32),
                  margin=0.0, cell=5.0)
        self.assertEqual(len(rays), 2)          # two cells: centres (2.5, 2.5), (7.5, 2.5)
        (o1, down, dist), (o2, _, _) = sorted(rays)
        self.assertEqual(down, (0.0, 0.0, -1.0))
        self.assertEqual(o1, (2.5, 2.5, 1.0))   # nearest (0, 0, 0)
        self.assertEqual(o2, (7.5, 2.5, 4.0))   # nearest (10, 0, 3)
        self.assertEqual(dist, gl.RAY_ABOVE + gl.RAY_BELOW)

    def test_the_first_hits_label_or_unlabelled(self):
        from scensim_batch import ground_labels as gl
        hits = {2.5: "/World/env/Road_3", 7.5: "/World/env/Tree_1", 12.5: None}
        labels = {"/World/env/Road_3": "Road", "/World/env/Tree_1": None}

        def raycast(origin, down, distance):
            return hits[origin[0]]

        r = gl.export(doc([(0.0, 0.0, 0.0), (15.0, 0.0, 0.0)]), raycast,
                      label_of=labels.get, world=("w.usda", "cd" * 32), margin=0.0, cell=5.0)
        self.assertEqual([r.at(x, 2.5) for x in (2.5, 7.5, 12.5)], ["Road", None, None])
        self.assertEqual((r.world, r.world_sha256), ("w.usda", "cd" * 32))

    def test_the_rays_are_in_the_worlds_frame(self):
        """The raster is in the map frame (as `SurfaceMap.at` reads); the world is the map less
        its `map_origin` (the seats layer adds it to a contact's world point)."""
        from scensim_batch import ground_labels as gl
        rays = []
        gl.export(doc([(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)]),
                  lambda o, d, n: rays.append(o), label_of=lambda p: None,
                  world=("w.usda", "00" * 32), margin=0.0, cell=5.0, map_origin=(100.0, 50.0, 2.0))
        self.assertEqual(rays, [(2.5 - 100.0, 2.5 - 50.0, 1.0 - 2.0)])


class Prim:
    def __init__(self, label):
        self.label = label

    def GetAttribute(self, name):
        q = QCODE.get(self.label)
        return SimpleNamespace(HasAuthoredValue=lambda: q is not None, Get=lambda: [q])

    def IsValid(self):
        return True

    def IsPseudoRoot(self):
        return False

    def GetParent(self):
        return None


class LabelledStage:
    def __init__(self, labels):
        self.labels = labels

    def GetPrimAtPath(self, path):
        return Prim(self.labels[path]) if path in self.labels else None


@unittest.skipIf(surface_layer is None, f"the Isaac surface layer is not importable: {WHY}")
class TheBatchsWheelsReadTheRaster(unittest.TestCase):
    """A slot's wheel on a raster cell gets what a seats wheel on a collider with that label
    gets, through `SlotWheels(..., labels=...)`."""

    def setUp(self):
        self.smap = surfaces.parse({"defaults": {"Road": "asphalt", "Terrain": "grass"}},
                                   "verge.yaml")
        self.dry = surfaces.RoadCondition()

    def raster(self, label):
        from scensim_batch import ground_labels as gl
        names = ["", "Road", "Terrain"]
        grid = np.full((40, 40), names.index(label) if label else 0, dtype=np.uint8)
        return gl.Raster(grid=grid, names=names, origin=(-10.0, -10.0), cell=0.5,
                         world="w.usda", world_sha256="00" * 32)

    def run_both(self, label):
        from scensim_batch import road, road_wheels
        wheels = road_wheels.SlotWheels(road.SlotRoad([(self.dry, self.smap)] * 2), ORIGINS,
                                        labels=self.raster(label))
        layer = surface_layer.SurfaceLayer(LabelledStage({"/ground": label}), self.smap)
        layer.condition = self.dry
        car, seats_car = StubCar(), StubCar()
        for _ in range(3):
            wheels.update(1, car.on(shifted(four(0.0, 0.0), ORIGINS[1])), 5.0, 1 / 120)
            seats_car.on(four(0.0, 0.0))
            seats_car.contacts = [c._replace(shape="/ground") if hasattr(c, "_replace") else
                                  SimpleNamespace(**{**vars(c), "shape": "/ground"})
                                  for c in seats_car.contacts]
            layer.update(seats_car, 5.0, 1 / 120)
        return car, seats_car

    def test_a_terrain_cell_is_grass_as_on_seats(self):
        car, seats_car = self.run_both("Terrain")
        self.assertEqual(car.written, seats_car.written)
        self.assertEqual(car.stiffness, seats_car.stiffness)
        road_car, _ = self.run_both("Road")
        self.assertNotEqual(car.written, road_car.written)   # the label decided it

    def test_an_unlabelled_cell_is_the_maps_unlabelled_default(self):
        car, seats_car = self.run_both(None)
        self.assertEqual(car.written, seats_car.written)

    def test_the_car_keeps_its_own_contacts(self):
        """The raster's label reaches the layer without changing the car's contacts (aib's,
        which its next sample replaces anyway, and the bars read)."""
        car, _ = self.run_both("Terrain")
        self.assertEqual({c.shape for c in car.contacts}, {""})


if __name__ == "__main__":
    unittest.main()
