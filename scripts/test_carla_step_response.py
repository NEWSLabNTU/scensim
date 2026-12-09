"""scripts/carla_step_response.py (issue 171, restored from roadmap 051 K3): CARLA's step
responses on its own controls, for the bodies #171 measures. These tests need no CARLA: the
tool imports `carla` only where it talks to a server, and its reductions are plain arithmetic."""
import importlib.util
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("carla_step_response",
                                              HERE / "carla_step_response.py")


def tool():
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    return m


class Waypoint:
    """A lane as a list of yaws (deg), 5 m apart; `fork` at index i: two successors there."""

    def __init__(self, yaws, i=0, fork=None):
        self.yaws, self.i, self.fork = yaws, i, fork
        self.transform = SimpleNamespace(rotation=SimpleNamespace(yaw=yaws[i]))

    def next(self, d):
        if self.i + 1 >= len(self.yaws):
            return []
        n = Waypoint(self.yaws, self.i + 1, self.fork)
        return [n, n] if self.fork == self.i + 1 else [n]


class Map:
    def __init__(self, lanes):
        self.lanes = lanes

    def get_spawn_points(self):
        return [SimpleNamespace(location=k) for k in range(len(self.lanes))]

    def get_waypoint(self, location):
        return self.lanes[location]


def world(*lanes):
    return SimpleNamespace(get_map=lambda: Map(list(lanes)))


class Imports(unittest.TestCase):
    def test_it_imports_without_carla(self):
        saved = sys.modules.pop("carla", None)
        sys.modules["carla"] = None          # an import of carla now fails
        try:
            tool()
        finally:
            del sys.modules["carla"]
            if saved is not None:
                sys.modules["carla"] = saved


class StraightSpawn(unittest.TestCase):
    def test_it_takes_the_first_lane_straight_for_160_m(self):
        m = tool()
        n = int(m.STRAIGHT_M / 5) + 1
        curved = [0.0] * 10 + [5.0] * n
        forked = Waypoint([0.0] * (n + 1), fork=4)
        straight = [90.0] * (n + 1)
        sp = m.straight_spawn(world(Waypoint(curved), forked, Waypoint(straight)))
        self.assertEqual(sp.location, 2)

    def test_none_is_refused(self):
        m = tool()
        with self.assertRaises(SystemExit):
            m.straight_spawn(world(Waypoint([0.0, 10.0, 20.0])))

    def test_the_yaw_wraps(self):
        m = tool()
        n = int(m.STRAIGHT_M / 5) + 1
        sp = m.straight_spawn(world(Waypoint([179.5, -179.5] * n)))
        self.assertEqual(sp.location, 0)


def trace(v_of, seconds, dt=0.05, x_of=None):
    """[(t, v, yaw_rate, x, y)] at the tool's tick."""
    out, t = [], 0.0
    while t < seconds - 1e-9:
        t += dt
        out.append((round(t, 3), v_of(t), 0.0, x_of(t) if x_of else 0.0, 0.0))
    return out


class Reductions(unittest.TestCase):
    def test_at_and_peak_accel(self):
        m = tool()
        tr = trace(lambda t: 3.0 * t if t < 2.0 else 6.0, 4.0)
        self.assertAlmostEqual(m.at(tr, 1.0), 3.0)
        self.assertAlmostEqual(m.peak_accel(tr), 3.0, places=6)

    def test_a_brake_stop(self):
        """From v0 at p0, a constant deceleration a: the stop's time, distance and mean."""
        m = tool()
        v0, a = 10.0, 5.0
        tr = trace(lambda t: max(0.0, v0 - a * t), 4.0,
                   x_of=lambda t: v0 * min(t, 2.0) - a * min(t, 2.0) ** 2 / 2)
        s = m.stop_summary(tr, (0.0, 0.0), v0)
        self.assertAlmostEqual(s["stop_time"], 2.0, places=2)
        self.assertAlmostEqual(s["stop_distance"], 10.0, places=2)
        self.assertAlmostEqual(s["mean_decel"], 5.0, places=1)
        self.assertEqual(s["v0"], 10.0)

    def test_a_brake_that_never_stops(self):
        m = tool()
        tr = trace(lambda t: 8.0, 2.0, x_of=lambda t: 8.0 * t)
        s = m.stop_summary(tr, (0.0, 0.0), 8.0)
        self.assertFalse(s["stopped"])
        self.assertAlmostEqual(s["stop_time"], 2.0)

    def test_the_coast(self):
        m = tool()
        tr = trace(lambda t: 25.0 - 0.2 * t, 3.0)
        self.assertAlmostEqual(m.coast_decel(tr), 0.2, places=6)

    def test_a_steady_turn(self):
        """The second half's mean speed and yaw rate (deg/s, either sign) and the curvature."""
        m = tool()
        tr = [(0.05 * (i + 1), 5.0, -20.0 if i >= 10 else 0.0, 0.0, 0.0) for i in range(40)]
        s = m.steady_turn(tr)
        self.assertEqual(s["speed"], 5.0)
        self.assertEqual(s["yaw_rate_deg_s"], 20.0)
        self.assertAlmostEqual(s["curvature"], math.radians(20.0) / 5.0, places=4)


class PhysicsIsTheBodys(unittest.TestCase):
    def test_another_bodys_physics_is_refused(self):
        """carla_physics.yaml's `blueprint` names the body it is for (sim_vehicle_spec's
        spec-format.md): a run on another blueprint is refused, naming both."""
        m = tool()
        m.check_blueprint({"blueprint": "vehicle.tesla.model3"}, "vehicle.tesla.model3")
        with self.assertRaises(SystemExit) as e:
            m.check_blueprint({"blueprint": "vehicle.tesla.model3"}, "vehicle.nissan.micra")
        self.assertIn("vehicle.tesla.model3", str(e.exception))
        self.assertIn("vehicle.nissan.micra", str(e.exception))

    def test_the_default_port_is_carlas(self):
        m = tool()
        self.assertEqual(m.parser().parse_args(["--out", "x.json"]).port, 2000)


if __name__ == "__main__":
    unittest.main()
