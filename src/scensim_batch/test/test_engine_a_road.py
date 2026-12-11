"""Engine A's wiring to the road (092 K2.3 R2, issue 265 part 1): `PhysxVehicleBackend` runs
`road_wheels.SlotWheels` as the Isaac world server runs its surface layer around each physics
substep: before it, after every car's actuation, the layer's `place` (the anti-roll bars' forces
and friction scale); after it, after every car's sample, `update` (each wheel's friction and
stiffness for the next one, at the car's forward speed); and on a slot's reset, `reset`. Seats'
car has the bars on every world, so engine A runs them on every run, a road condition or not;
`core.BatchRun` hands it each slot's road (the default road without a condition).

No Isaac here: the backend is built bare (`__new__`, as test_map_velocity does) over stub cars."""
import types
import unittest
from pathlib import Path

import numpy as np

try:
    import torch
except ImportError:  # pragma: no cover
    torch = None

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DT = 1 / 120


class Car:
    def __init__(self, i, log):
        self.i, self.log, self.path = i, log, f"/World/envs/env_{i}/ego"
        self.last, self.wheel_paths = None, []

    def actuate(self, actuation, dt, state, velocity, gear):
        self.log.append(("actuate", self.i))

    def sample(self, physx, dt, state):
        self.log.append(("sample", self.i))

    def teleport(self, pose, physx):
        self.log.append(("teleport", self.i))


class Wheels:
    def __init__(self, log):
        self.log = log

    def place(self, k, vehicles, dt):
        self.log.append(("place", k, tuple(v.i for v in vehicles), dt))

    def update(self, k, vehicle, speed, dt):
        self.log.append(("update", k, vehicle.i, speed, dt))

    def reset(self, k, path):
        self.log.append(("reset", k, path))


def backend(n=2, wheels=True):
    from scensim_batch.physx_vehicle import PhysxVehicleBackend
    b = PhysxVehicleBackend.__new__(PhysxVehicleBackend)
    log = []
    b.n, b.origins, b.parent = n, np.zeros((n, 2)), np.zeros((n, 3))
    b.cars = [Car(i, log) for i in range(n)]
    b.states = [types.SimpleNamespace(position=(0.0, 0.0, 0.0), quat=(1.0, 0.0, 0.0, 0.0),
                                      velocity=(3.0 + i, 0.0, 0.0),
                                      angular_velocity=(0.0, 0.0, 0.0),
                                      acceleration=(0.0, 0.0, 0.0)) for i in range(n)]
    b.physx, b.z, b.velocity_set, b.rig = None, 0.0, False, None
    b._landing, b.landing_log, b.trace, b.trace_steps = {}, None, [], 0
    b._sep = {"samples": 0, "checks": 0, "min": float("inf"), "pair": None, "window": 0}
    b.separation_every, b.separation_window, b.landing_max = 1, 24, {}
    b.act = {"drive": np.zeros((n, 4)), "brake": np.zeros((n, 4)), "tire_angle": np.zeros(n)}
    b.velocity, b.gear = np.zeros(n), np.full(n, 1)
    b.wheels = Wheels(log) if wheels else None
    return b, log


@unittest.skipIf(torch is None, "no torch")
class TheBackendRunsTheLayerAroundEachSubstep(unittest.TestCase):
    def test_the_bars_go_on_after_every_cars_actuation(self):
        b, log = backend()
        b.actuate(DT)
        self.assertEqual(log, [("actuate", 0), ("actuate", 1),
                               ("place", 0, (0,), DT), ("place", 1, (1,), DT)])

    def test_each_wheel_is_updated_after_every_cars_sample(self):
        b, log = backend()
        b.sample(DT)
        self.assertEqual(log, [("sample", 0), ("sample", 1),
                               ("update", 0, 0, 3.0, DT), ("update", 1, 1, 4.0, DT)])

    def test_a_reset_slot_snaps_its_wheels(self):
        b, log = backend(n=3)
        b.reset(np.array([False, True, False]), *(np.zeros(3) for _ in range(4)))
        self.assertIn(("reset", 1, "/World/envs/env_1/ego"), log)
        self.assertFalse([e for e in log if e[0] == "reset" and e[1] != 1])

    def test_without_a_road_nothing_runs(self):
        """A backend not handed a road (a host that builds it bare) runs as before."""
        b, log = backend(wheels=False)
        b.actuate(DT)
        b.sample(DT)
        self.assertEqual([e[0] for e in log], ["actuate"] * 2 + ["sample"] * 2)


class TheBackendBuildsTheSlotWheels(unittest.TestCase):
    def test_use_road_builds_them_on_its_origins_with_its_force_hook(self):
        from scensim_batch import physx_vehicle, road_wheels
        b, _ = backend(wheels=False)
        b.origins = np.array([[0.0, 0.0], [60.0, 0.0]])
        b.labels = "the raster"
        made = {}

        class Fake:
            def __init__(self, road, origins, apply_force=None, labels=None):
                made.update(road=road, origins=[tuple(o) for o in origins],
                            apply_force=apply_force, labels=labels)

        real = road_wheels.SlotWheels
        road_wheels.SlotWheels = Fake
        try:
            b.use_road("the road")
        finally:
            road_wheels.SlotWheels = real
        self.assertEqual(made["road"], "the road")
        self.assertEqual(made["origins"], [(0.0, 0.0), (60.0, 0.0)])
        self.assertEqual(made["labels"], "the raster")
        self.assertEqual(made["apply_force"].__func__,
                         physx_vehicle.PhysxVehicleBackend._apply_force)

    def test_the_force_hook_is_physxs_force_at_a_point(self):
        """The bars' force on a body at a world point for the next substep, as the Isaac world
        server's `_apply_force` (`apply_force_at_pos` on the stage's id and the body's path)."""
        b, _ = backend(wheels=False)
        calls = []
        b._force_sink = lambda path, force, position: calls.append((path, force, position))
        b._apply_force("/World/envs/env_1/ego", (0.0, 0.0, 120.0), (60.0, 1.0, 0.3))
        self.assertEqual(calls, [("/World/envs/env_1/ego", (0.0, 0.0, 120.0), (60.0, 1.0, 0.3))])


class BatchRunHandsTheRoad(unittest.TestCase):
    def test_every_slot_has_a_road_for_the_wheels(self):
        """Without a condition each slot runs the default road (the bars run on every run);
        with one, the run's own `SlotRoad`."""
        from scensim_batch import core, road
        r = core.road_for_wheels(None, 3)
        self.assertIsInstance(r, road.SlotRoad)
        for k in range(3):
            self.assertEqual(r.condition(k), road.default()[0])
            self.assertEqual(list(r.map(k).zones), [])   # the world's own map: none
        own = road.SlotRoad([road.default()] * 3)
        self.assertIs(core.road_for_wheels(own, 3), own)

    def test_batchrun_calls_use_road(self):
        """The hand-over is in BatchRun's constructor (its `_init`), after its road is set."""
        import ast
        src = (REPO / "src" / "scensim_batch" / "scensim_batch" / "core.py").read_text()
        lines = src.splitlines()
        bodies = ["\n".join(lines[n.lineno - 1:n.end_lineno]) for n in ast.walk(ast.parse(src))
                  if isinstance(n, ast.FunctionDef) and n.name in ("__init__", "_init")]
        body = next(b for b in bodies if "self.road = None" in b)
        self.assertIn("use_road(road_for_wheels(self.road", body)
        self.assertLess(body.index("self.road = None"), body.index("use_road("))


class EngineAAppliesTheRoad(unittest.TestCase):
    def test_engine_a_declares_it(self):
        from test_road_wheels import assigned_true
        self.assertTrue(assigned_true(
            REPO / "src" / "scensim_batch" / "scensim_batch" / "physx_vehicle.py",
            "applies_road"))


class TheEnvPassesTheGround(unittest.TestCase):
    def test_the_cfg_carries_the_surface_maps_and_the_raster(self):
        """ScensimEnvCfg's `surface_maps` ({name: file}, compile's) and `ground_labels` (the
        raster's file, the testbench's ground.<map>.labels), with the map's directory for the
        raster's world check (`map_dir`); none of them by default."""
        import ast
        src = (REPO / "src" / "scensim_batch" / "scensim_batch" / "env.py").read_text()
        for name in ("surface_maps", "ground_labels", "map_dir"):
            self.assertRegex(src, rf"\n    {name}: [^\n]*= None")
        ast.parse(src)


if __name__ == "__main__":
    unittest.main()
