"""092 K2.3 signals: the default vehicle's StopAtTrafficLight in npc.DefaultVehicles (red first).

SSv2 (behavior_tree_plugin at scensim's pin; vehicle_entity_behavior.xml's order FollowLane,
FollowFrontEntity, StopAtTrafficLight):
- FollowLane fails, with see_around, when the active stop line ahead is within its horizon
  clamp(5 v, 20, 50) m (follow_lane_action.cpp 101-135), after its front-entity test;
- FollowFrontEntity then runs when any front entity is on its trajectory
  (follow_front_entity_action.cpp 97-139), else StopAtTrafficLight runs
  (stop_at_traffic_light_action.cpp 95-139): its target is 0 once the rest distance
  d - (length / 2 + 1.0) is below the stop distance, else the current speed, the smaller of
  that and the input target;
- BT.CPP's Fallback is not reactive: a running StopAtTrafficLight is resumed alone while it
  finds the stop line within its horizon; when it fails the tree starts again at FollowLane.

The stop-line distance is held to the scalar traffic_signals.active_stop_line_distance on a
straight route, where the batch route and the scalar spline are the same line.
"""
import math
import unittest

from scensim_batch import traffic_signals as T

try:
    import torch
    from scensim_batch import npc, world_lanelet
except ImportError:
    torch = None

DT = 0.05
F64 = {"dtype": torch.float64} if torch is not None else {}


def export(bulbs=True, second_line=None):
    """Three straight 30 m lanelets along x (1, 2, 3). Element 100 on lanelet 2: light 10, stop
    line across x = 50. Element 101 on lanelet 3: light 11, stop line at x = 80.
    `second_line`: x of a stop line of a third element, 102, on lanelet 1, whose bulb names
    light 10 too (one light, two stop lines, in element order 100 then 102)."""
    tls = {"100": {"lights": [10], "stop_line": [[50.0, -2.0, 0.0], [50.0, 2.0, 0.0]],
                   "bulbs": [{"id": 20, "traffic_light_id": 10}] if bulbs else []},
           "101": {"lights": [11], "stop_line": [[80.0, -2.0, 0.0], [80.0, 2.0, 0.0]],
                   "bulbs": [{"id": 21, "traffic_light_id": 11}] if bulbs else []}}
    on = {1: [], 2: [100], 3: [101]}
    if second_line is not None:
        tls["102"] = {"lights": [10], "stop_line": [[second_line, -2.0, 0.0], [second_line, 2.0, 0.0]],
                      "bulbs": [{"id": 22, "traffic_light_id": 10}]}
        on[1] = [102]
    return {"light_ways": [10, 11], "traffic_lights": tls}, on


def world(bulbs=True, second_line=None):
    sig, on = export(bulbs, second_line)
    w = world_lanelet.LaneletWorld.from_polylines(
        {1: [[0.0, 0.0], [30.0, 0.0]], 2: [[30.0, 0.0], [60.0, 0.0]], 3: [[60.0, 0.0], [90.0, 0.0]]},
        following={1: [2], 2: [3]}, speed_limit=10.0, width=3.5)
    for k, ids in on.items():
        w.lanelets[k]["traffic_lights"] = ids
    w.signals = sig
    return w


def straight_routes(n, e, length=90.0, spacing=2.0):
    m = int(length / spacing) + 1
    x = torch.arange(m, **F64) * spacing
    pts = torch.stack([x, torch.zeros_like(x)], -1)
    return npc.Routes(pts.expand(n, e, m, 2).clone(), spacing=spacing)


def t(rows):
    return torch.tensor(rows, **F64)


def cars(w, s0, v0, see_around=None, length=4.0):
    n, e = len(s0), len(s0[0])
    car = npc.DefaultVehicles(straight_routes(n, e), t(s0), t(v0), t([[length] * e] * n),
                              t([[1.8] * e] * n), t([[10.0] * e] * n),
                              see_around=None if see_around is None else torch.tensor(see_around))
    car.world = w
    car.chains = [[[1, 2, 3] for _ in range(e)] for _ in range(n)]
    car.signals = T.BatchSignals([], w.signals, n)
    return car


@unittest.skipIf(torch is None, "no torch")
class Distance(unittest.TestCase):
    def scalar(self, w, state, s, h):
        exp = {"lanelets": {str(k): v for k, v in w.lanelets.items()}, **w.signals}
        from scensim_batch.catmull import Spline
        line = Spline([(i * 2.0, 0.0, 0.0) for i in range(46)])
        d = T.active_stop_line_distance(exp, state, [1, 2, 3], line, s, h)
        return math.inf if d is None else d

    def check(self, w, sets):
        ss = [0.0, 5.0, 10.0, 29.5, 30.0, 30.1, 48.6, 50.0, 50.5, 60.0, 79.0]
        car = cars(w, [[s] for s in ss], [[0.0] for _ in ss])
        state = T.SignalState(w.signals)
        for light, st in sets:
            car.signals.set(str(light), st, torch.ones(len(ss), dtype=torch.bool))
            state.set(light, st)
        # off the subspline's ends: the scalar's spline lengths are sums of 100 samples
        for h in (19.7, 31.0, 49.3):
            got = car.light_distance(torch.full((len(ss), 1), h, **F64))[:, 0].tolist()
            want = [self.scalar(w, state, s, h) for s in ss]
            for s, g, x in zip(ss, got, want):
                if math.isinf(x):
                    self.assertTrue(math.isinf(g), f"s {s} h {h}: {g}, scalar none")
                else:
                    self.assertAlmostEqual(g, x, places=6, msg=f"s {s} h {h}")

    def test_none_without_a_light_requiring_a_stop(self):
        self.check(world(), [])
        self.check(world(), [(10, "green"), (11, "red left")])

    def test_held_to_the_scalar(self):
        self.check(world(), [(10, "red")])
        self.check(world(), [(11, "amber")])
        self.check(world(), [(10, "red"), (11, "red")])

    def test_no_bulbs_no_stop(self):
        self.check(world(bulbs=False), [(10, "red"), (11, "red")])
        car = cars(world(bulbs=False), [[0.0]], [[0.0]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        self.assertTrue(math.isinf(float(car.light_distance(t([[50.0]]))[0, 0])))

    def test_a_light_takes_its_first_stop_line_in_element_order(self):
        # element 100's line (x 50) comes first; 102's (x 20) is used only where 100's is out of
        # the subspline (the scalar's break after the first line it crosses)
        self.check(world(second_line=20.0), [(10, "red")])

    def test_the_route_change_rebuilds_the_table(self):
        w = world()
        car = cars(w, [[10.0]], [[0.0]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        self.assertAlmostEqual(float(car.light_distance(t([[50.0]]))[0, 0]), 40.0, places=6)
        shifted = car.routes.points.clone()
        shifted[..., 0] += 20.0          # the same line, 20 m on: the stop line 20 m nearer
        car.routes = npc.Routes(shifted, spacing=car.routes.spacing)
        self.assertAlmostEqual(float(car.light_distance(t([[50.0]]))[0, 0]), 20.0, places=6)


@unittest.skipIf(torch is None, "no torch")
class Behaviour(unittest.TestCase):
    def run_car(self, car, steps, red_until=None):
        modes, vs, ss = [], [], []
        for i in range(steps):
            if red_until is not None and i == red_until:
                car.signals.set("10", "green", torch.ones(car.s.shape[0], dtype=torch.bool))
            car.step(DT)
            modes.append([int(m) for m in car.mode[:, 0]])
            vs.append([float(v) for v in car.v[:, 0]])
            ss.append([float(s) for s in car.s[:, 0]])
        return modes, vs, ss

    def test_a_red_light_stops_the_vehicle_before_its_stop_line(self):
        car = cars(world(), [[0.0]], [[10.0]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        modes, vs, ss = self.run_car(car, 400)
        self.assertEqual(modes[0], [3])                 # d 50 <= horizon 50: StopAtTrafficLight
        self.assertLess(vs[-1][0], 1e-6)
        front = ss[-1][0] + 2.0                         # half its length ahead of its pose
        self.assertLessEqual(front, 50.0)
        self.assertGreater(ss[-1][0], 50.0 - (2.0 + 1.0) - 3.0)
        # StopAtTrafficLight throughout, but for the frame the planner's stop leaves a speed
        # just below 0 at (MoveBackward's, as the batch's planner does at any stop)
        self.assertTrue(all(m in ([3], [2]) for m in modes))
        self.assertLessEqual(sum(m == [2] for m in modes), 2)

    def test_green_releases_it(self):
        car = cars(world(), [[0.0]], [[10.0]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        modes, vs, ss = self.run_car(car, 600, red_until=300)
        self.assertLess(vs[299][0], 1e-6)
        self.assertEqual(modes[300], [0])               # it fails, the tree starts again
        self.assertGreater(vs[-1][0], 5.0)
        self.assertGreater(max(x[0] for x in ss[300:400]), 50.0)    # through (a re-plan resets s)

    def test_a_blind_vehicle_drives_through(self):
        car = cars(world(), [[0.0]], [[10.0]], see_around=[[False]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        modes, vs, ss = self.run_car(car, 200)
        self.assertTrue(all(m == [0] for m in modes))
        self.assertGreater(ss[-1][0], 80.0)

    def test_no_bulbs_drives_through(self):
        car = cars(world(bulbs=False), [[0.0]], [[10.0]])
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        modes, vs, ss = self.run_car(car, 200)
        self.assertTrue(all(m == [0] for m in modes))

    def test_a_front_entity_on_the_trajectory_takes_it_over_follow_front_entity(self):
        # a slow blind leader 35 m ahead: too far for FollowLane's own front-entity test, so
        # without the light the follower lane-follows; with the light FollowLane fails and
        # FollowFrontEntity, before StopAtTrafficLight, finds the leader
        def pair(red):
            car = cars(world(), [[0.0, 35.0]], [[10.0, 2.0]], see_around=[[True, False]])
            if red:
                car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
            car.step(DT)
            return int(car.mode[0, 0])
        self.assertEqual(pair(red=False), 0)
        self.assertEqual(pair(red=True), 1)

    def test_a_speed_action_target_below_holds(self):
        car = cars(world(), [[0.0]], [[10.0]])
        car.set_target_speed(t([[6.0]]), torch.ones(1, 1, dtype=torch.bool))
        car.signals.set("10", "red", torch.ones(1, dtype=torch.bool))
        modes, vs, _ = self.run_car(car, 20)
        self.assertEqual(modes[0], [3])
        self.assertLess(vs[-1][0], 9.0)                 # min(6, current speed): slowing to 6


if __name__ == "__main__":
    unittest.main()
