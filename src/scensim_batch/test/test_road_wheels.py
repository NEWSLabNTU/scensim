"""Engine A's wheels on the road condition (092 K2.3 R2, batch-executor.md section 11), the CPU
part: per slot and car, after each substep, every wheel's friction and tyre stiffness for the
next one, by the Isaac world server's own surface layer (`scensim_isaac_world.surface_layer`):
the contact point in the map frame (the world's less the slot's origin), the class there
(`SurfaceMap.at`), `WheelSurfaces.update`, written with the car's own setters. One rule, two
callers: each test runs the same wheels through a seats layer at the map point and checks the
batch writes what it writes.

Engine A keeps `applies_road` off until the GPU part (the Isaac wiring, its smoke, the label
raster, the seats agreement on town01_wet): these tests drive a stub car, as the seats layer's
own tests do (scensim_isaac_world/test/test_surfaces.py's FakeVehicle)."""
import ast
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
# the rule's package and its dependency, as test_road_condition finds them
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

ROUTE = HERE / "data" / "isaac_soil" / "ground" / "town01_route.yaml"
VEHICLE_GRAPH = ((0.0, 1.0), (0.1, 1.0), (1.0, 0.8))  # aib's default
RIG = dict(mass=1760.0, lat_stiff_value=17.0, long_stiff_value=4612.5)
GRAVEL = (145.0, -130.0)  # town01_route's gravel_patch, map frame
WET = (165.0, -130.0)  # its wet_stretch
ORIGINS = [(0.0, 0.0), (1000.0, -500.0)]  # each slot's origin in the batch's world


class StubCar:
    """aib's Vehicle as the surface layer reads and writes it."""
    wheel_paths = ["fl", "fr", "rl", "rr"]

    def __init__(self, path="/World/envs/env_0/car"):
        self.path = path
        # aib's VehicleParams as the surface layer and its anti-roll bars read them (Model 3-like
        # axles, scensim_isaac_world/test/test_roll_bars.py's)
        self.p = SimpleNamespace(
            tire_friction=1.0, friction_vs_slip=VEHICLE_GRAPH, wheel_radius=0.33,
            suspension=lambda: (((430.0, 30000.0, 3000.0), (450.0, 32000.0, 3200.0)), 0.14),
            travels=lambda: (0.2, 0.2), wheel_mass=20.0, wheel_base=2.875, wheel_tread=1.58,
            **RIG)
        self.last = None  # ((x, y, z), (w, x, y, z), (vx, vy, vz)) after the last substep
        self.contacts = None
        self.wheel_states = None
        self.written = {}
        self.stiffness = {}

    def on(self, points, slip=0.05, slip_angle=0.0, on_ground=True, hits=None, loads=None):
        hits = hits or [0.0] * len(points)
        loads = loads or [4000.0] * len(points)
        self.contacts = [SimpleNamespace(on_ground=on_ground, position=(x, y, z), shape="",
                                         load=f)
                         for (x, y), z, f in zip(points, hits, loads)]
        self.wheel_states = [SimpleNamespace(slip=slip, slip_angle=slip_angle,
                                             rotation_speed=0.0)] * len(points)
        return self

    def set_wheel_friction(self, i, mu):
        self.written[i] = mu

    def set_wheel_stiffness(self, i, lateral, longitudinal):
        self.stiffness[i] = (lateral, longitudinal)


class NoLabels:
    def GetPrimAtPath(self, path):
        return None


def four(x, y):
    """Four wheels about (x, y), 1.4 m apart across, 2.9 m along: all on the same zone."""
    return [(x + 1.45, y + 0.7), (x + 1.45, y - 0.7), (x - 1.45, y + 0.7), (x - 1.45, y - 0.7)]


def shifted(points, origin):
    return [(x + origin[0], y + origin[1]) for x, y in points]


@unittest.skipIf(surface_layer is None, f"the Isaac surface layer is not importable: {WHY}")
class WheelsTakeTheIsaacLayers(unittest.TestCase):
    def setUp(self):
        from scensim_batch import road
        self.road = road
        self.route = surfaces.load(str(ROUTE))
        self.dry = surfaces.RoadCondition()

    def slots(self, states):
        from scensim_batch import road_wheels
        slot_road = self.road.SlotRoad(states)
        return slot_road, road_wheels.SlotWheels(slot_road, ORIGINS)

    def seats(self, smap, condition=None):
        layer = surface_layer.SurfaceLayer(NoLabels(), smap)
        layer.condition = condition or self.dry
        return layer

    def assert_same(self, batch_car, seats_car):
        self.assertEqual(sorted(batch_car.written), [0, 1, 2, 3])
        for i in range(4):
            self.assertEqual(batch_car.written[i], seats_car.written[i], i)
            self.assertEqual(batch_car.stiffness[i], seats_car.stiffness[i], i)

    def test_a_slots_wheels_get_the_seats_layers_friction_at_the_map_point(self):
        """Slot 1's car stands on gravel_patch in its own map frame (its world point less its
        origin): every wheel's friction and stiffness are the seats layer's at that point, and
        not asphalt's."""
        _, wheels = self.slots([(self.dry, self.route)] * 2)
        car = StubCar().on(shifted(four(*GRAVEL), ORIGINS[1]))
        wheels.update(1, car, speed=5.0, dt=1 / 120)
        seats_car = StubCar().on(four(*GRAVEL))
        self.seats(self.route).update(seats_car, 5.0, 1 / 120)
        self.assert_same(car, seats_car)
        asphalt = StubCar().on(four(120.0 - 50.0, -130.0))  # off every zone: the reference
        self.seats(self.route).update(asphalt, 5.0, 1 / 120)
        self.assertNotEqual(car.written[0], asphalt.written[0])

    def test_the_same_world_point_is_another_map_point_in_another_slot(self):
        """The world point that is slot 1's gravel is far off every zone in slot 0's frame."""
        _, wheels = self.slots([(self.dry, self.route)] * 2)
        points = shifted(four(*GRAVEL), ORIGINS[1])
        car = StubCar().on(points)
        wheels.update(0, car, speed=5.0, dt=1 / 120)
        seats_car = StubCar().on(points)  # slot 0's origin is the world's
        self.seats(self.route).update(seats_car, 5.0, 1 / 120)
        self.assert_same(car, seats_car)

    def test_each_slot_runs_its_condition_in_force(self):
        """A Story's condition in slot 1 (scale 0.6, lowFlooded) from its tick on; slot 0 stays
        dry. Each slot's wheels are the seats layer's under that slot's condition."""
        slot_road, wheels = self.slots([(self.dry, self.route)] * 2)
        wet, wet_map = surfaces.road_condition(self.route, 0.6, "lowFlooded", {}, None)
        slot_road.set([False, True], [None, (wet, wet_map)])
        cars = [StubCar().on(shifted(four(*WET), ORIGINS[k])) for k in range(2)]
        for k in range(2):
            wheels.update(k, cars[k], speed=8.0, dt=1 / 120)
        for k, (condition, smap) in enumerate([(self.dry, self.route), (wet, wet_map)]):
            seats_car = StubCar().on(four(*WET))
            self.seats(smap, condition).update(seats_car, 8.0, 1 / 120)
            self.assert_same(cars[k], seats_car)
        self.assertLess(cars[1].written[0], cars[0].written[0])

    def test_a_reset_snaps_the_wheels_to_the_ground(self):
        """The friction blends over the class's blend length as a wheel rolls onto other
        ground; a slot's reset (a teleport) forgets the blend, as the seats layer's reset does:
        the same sequence on both gives the same writes at every step."""
        _, wheels = self.slots([(self.dry, self.route)] * 2)
        layer = self.seats(self.route)
        car, seats_car = StubCar(), StubCar()
        steps = [("on", (120.0 - 50.0, -130.0)), ("on", GRAVEL), ("reset", None),
                 ("on", GRAVEL), ("on", (120.0 - 50.0, -130.0))]
        for what, xy in steps:
            if what == "reset":
                wheels.reset(1, car.path)
                layer.reset(seats_car.path)
                continue
            car.on(shifted(four(*xy), ORIGINS[1]))
            seats_car.on(four(*xy))
            wheels.update(1, car, speed=2.0, dt=1 / 120)
            layer.update(seats_car, 2.0, 1 / 120)
            self.assert_same(car, seats_car)

    def test_a_wheel_in_the_air_keeps_its_last_ground(self):
        _, wheels = self.slots([(self.dry, self.route)] * 2)
        layer = self.seats(self.route)
        car, seats_car = StubCar(), StubCar()
        for on_ground in (True, False):
            car.on(shifted(four(*GRAVEL), ORIGINS[1]), on_ground=on_ground)
            seats_car.on(four(*GRAVEL), on_ground=on_ground)
            wheels.update(1, car, speed=5.0, dt=1 / 120)
            layer.update(seats_car, 5.0, 1 / 120)
            self.assert_same(car, seats_car)

    def test_slots_keep_their_own_filters(self):
        """Two slots' cars may share a prim path pattern; a slot's wheels are its own."""
        _, wheels = self.slots([(self.dry, self.route)] * 2)
        a = StubCar("/car").on(shifted(four(*GRAVEL), ORIGINS[0]))
        b = StubCar("/car").on(shifted(four(120.0 - 50.0, -130.0), ORIGINS[1]))
        wheels.update(0, a, speed=5.0, dt=1 / 120)
        wheels.update(1, b, speed=5.0, dt=1 / 120)
        wheels.reset(1, "/car")
        a.on(shifted(four(*GRAVEL), ORIGINS[0]))
        wheels.update(0, a, speed=5.0, dt=1 / 120)
        seats_car = StubCar("/car")
        layer = self.seats(self.route)
        for _ in range(2):
            layer.update(seats_car.on(four(*GRAVEL)), 5.0, 1 / 120)
        self.assert_same(a, seats_car)

    def test_a_story_map_with_its_own_class_table(self):
        """Issue 267: a Story puts a map with its own class table in force in slot 1, whose
        car already drives; its wheels on a class only that table has get that table's
        friction, as a seats car's whose first update is on that map."""
        import tempfile

        import yaml

        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "ice_classes.yaml").write_text(yaml.safe_dump(
                {"reference": "tarmac",
                 "classes": {"tarmac": {"mu": 1.0}, "black_ice": {"mu": 0.15}}}))
            (Path(d) / "ice.yaml").write_text(yaml.safe_dump(
                {"classes": "ice_classes.yaml",
                 "defaults": {"Road": "tarmac", "Terrain": "tarmac"},
                 "zones": [{"id": "rink", "class": "black_ice",
                            "polygon": [[100, -150], [200, -150], [200, -110],
                                        [100, -110]]}]}))
            ice = surfaces.load(str(Path(d) / "ice.yaml"))
        slot_road, wheels = self.slots([(self.dry, self.route)] * 2)
        car = StubCar().on(shifted(four(*GRAVEL), ORIGINS[1]))
        wheels.update(1, car, speed=5.0, dt=1 / 120)
        slot_road.set([False, True], [None, (self.dry, ice)])
        wheels.update(1, car, speed=5.0, dt=1 / 120)
        seats_car = StubCar().on(four(*GRAVEL))
        self.seats(ice).update(seats_car, 5.0, 1 / 120)
        self.assert_same(car, seats_car)
        self.assertLess(car.written[0], 0.5)


@unittest.skipIf(surface_layer is None, f"the Isaac surface layer is not importable: {WHY}")
class TheAntiRollBarsAreTheSeatsLayers(unittest.TestCase):
    """Seats' Isaac car has anti-roll bars on every world (roadmap 066 R5,
    `scensim_isaac_world.roll_bars`): before each substep the layer's `place` puts each bar's
    force on the body and scales each wheel's friction by its load with the bar; `update`
    keeps that scale. PhysX's vehicle has none, so engine A takes them from the same layer
    (the user's ruling, 2026-12-09, on 243's review of #266)."""

    def setUp(self):
        self.route = surfaces.load(str(ROUTE))

    def rolled(self, car, xy, origin):
        """The car level at z 0 on four(xy) moved by `origin`, its left wheels' ground 2 cm
        higher (a roll: the left side compressed), the outer wheels loaded more."""
        x, y = xy
        car.last = ((x + origin[0], y + origin[1], 0.0), (1.0, 0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
        return car.on(shifted(four(x, y), origin), hits=[0.02, 0.0, 0.02, 0.0],
                      loads=[4800.0, 3200.0, 4600.0, 3400.0])

    def test_place_and_update_write_the_seats_layers_bars(self):
        from scensim_batch import road, road_wheels
        dry = surfaces.RoadCondition()
        forces, seats_forces = [], []
        wheels = road_wheels.SlotWheels(road.SlotRoad([(dry, self.route)] * 2), ORIGINS,
                                        apply_force=lambda *a: forces.append(a))
        layer = surface_layer.SurfaceLayer(NoLabels(), self.route,
                                           apply_force=lambda *a: seats_forces.append(a))
        car, seats_car = StubCar(), StubCar()
        for _ in range(3):
            self.rolled(car, GRAVEL, ORIGINS[1])
            self.rolled(seats_car, GRAVEL, (0.0, 0.0))
            wheels.place(1, [car], 1 / 120)
            layer.place([seats_car], 1 / 120)
            self.assertEqual(car.written, seats_car.written)
            wheels.update(1, car, speed=5.0, dt=1 / 120)
            layer.update(seats_car, 5.0, 1 / 120)
            self.assertEqual(car.written, seats_car.written)
            self.assertEqual(car.stiffness, seats_car.stiffness)
        # the bars act: a force on each wheel, the loaded side's friction up, the other's down
        self.assertEqual(len(forces), len(seats_forces))
        self.assertGreater(len(forces), 0)
        for (path, f, at), (_, sf, sat) in zip(forces, seats_forces):
            self.assertEqual(path, car.path)
            self.assertEqual(f, sf)
            # the slot's world point less its origin: equal to the seats point but for the
            # subtraction's rounding
            for got, want in zip((at[0] - ORIGINS[1][0], at[1] - ORIGINS[1][1], at[2]), sat):
                self.assertAlmostEqual(got, want, delta=1e-9)
        self.assertGreater(car.written[0], car.written[1])

    def test_without_a_force_hook_only_the_friction_moves(self):
        from scensim_batch import road, road_wheels
        dry = surfaces.RoadCondition()
        wheels = road_wheels.SlotWheels(road.SlotRoad([(dry, self.route)] * 2), ORIGINS)
        car = self.rolled(StubCar(), GRAVEL, ORIGINS[1])
        wheels.update(1, car, speed=5.0, dt=1 / 120)
        wheels.place(1, [car], 1 / 120)
        self.assertGreater(car.written[0], car.written[1])


def assigned_true(path, name):
    """Whether the module at `path` assigns `name = True` anywhere (a class or module
    attribute, an instance's), however it is written."""
    for n in ast.walk(ast.parse(Path(path).read_text())):
        targets = (n.targets if isinstance(n, ast.Assign)
                   else [n.target] if isinstance(n, (ast.AnnAssign, ast.AugAssign)) else [])
        value = getattr(n, "value", None)
        for t in targets:
            named = (t.id if isinstance(t, ast.Name)
                     else t.attr if isinstance(t, ast.Attribute) else None)
            if named == name and isinstance(value, ast.Constant) and value.value is True:
                return True
    return False


class EngineAStillRefusesARoad(unittest.TestCase):
    def test_engine_a_does_not_apply_the_road_yet(self):
        """Until the GPU part (its Isaac wiring and smoke, issue 265) engine A refuses a run
        with a road condition (`core.BatchRun`, `applies_road`)."""
        self.assertFalse(assigned_true(
            REPO / "src" / "scensim_batch" / "scensim_batch" / "physx_vehicle.py",
            "applies_road"))

    def test_the_guard_reads_code_not_spacing(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            for text in ("class A:\n    applies_road=True\n",
                         "class A:\n    applies_road: bool = True\n",
                         "def f(self):\n    self.applies_road = True\n"):
                f = Path(d) / "m.py"
                f.write_text(text)
                self.assertTrue(assigned_true(f, "applies_road"), text)
            f.write_text("# applies_road = True, once the GPU part lands\napplies_road = False\n")
            self.assertFalse(assigned_true(f, "applies_road"))


if __name__ == "__main__":
    unittest.main()
