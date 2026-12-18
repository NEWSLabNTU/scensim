"""The batch's lidar (scensim #225): the seats car's ray-cast lidar, cast in torch against the
entities' boxes, so the batch's aeb_ttc brakes on the evidence seats' pilot brakes on
(`scensim_agent.adapters.aeb_ttc.lidar_gap`) instead of the walker's true box.

The rays start at the car's true mount pose (physics, not a pilot input) and the points come
back in the sensor frame; a pilot moves them with the fixed mount into base_link, where
lidar_gap needs no pose at all, and combines them with its own sensed pose (#204) if it needs
the world, never the true one."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

try:
    import numpy as np
    import torch
except ImportError:          # the lane's rule: say so rather than fail to collect
    torch = None

MODEL3 = REPO / "src" / "sim_vehicle_spec" / "vehicles" / "tesla_model3.yaml"
# the Model 3's box in base_link (cx, length, width, height): compile.Entity's from the catalog
EGO_BOX = (1.4, 4.79, 2.06, 1.44)
WALKER = (0.0, 0.0, 0.5, 0.6, 1.8)     # cx, cy, length, width, height


def box(x, y, yaw, b):
    cx, cy, length, width, height = b
    return [x, y, yaw, cx, cy, length, width, height]


@unittest.skipIf(torch is None, "torch is not importable here")
class TheCarsLidar(unittest.TestCase):
    def test_the_spec_is_the_cars_top_lidar(self):
        from scensim_batch import lidar as L
        from sim_vehicle_spec import spec as S
        s = L.LidarSpec.from_vehicle(MODEL3, "top")
        self.assertEqual(len(s.elevations_deg), 128)
        self.assertEqual((s.elevations_deg[0], s.elevations_deg[-1]), (-25.0, 15.0))
        self.assertEqual(s.columns, 1024)     # CARLA's points_per_second / rate / channels
        self.assertEqual(s.range_m, 200.0)
        t, q = S.sensors(S.load(MODEL3))["top"]["base_link"]
        self.assertEqual(s.mount, (tuple(t), tuple(q)))


@unittest.skipIf(torch is None, "torch is not importable here")
class Sweep(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from scensim_batch import lidar as L
        cls.L = L
        cls.spec = L.LidarSpec.from_vehicle(MODEL3, "top")

    def sweep(self, ego, boxes, spec=None, **kw):
        """One slot: ego (x, y, yaw), boxes [[x, y, yaw, cx, cy, l, w, h], ...]."""
        lidar = self.L.Lidar(spec or self.spec, n=1, dtype=torch.float64, **kw)
        e = torch.tensor([ego], dtype=torch.float64)
        b = torch.tensor([boxes], dtype=torch.float64).reshape(1, len(boxes), 8)
        return lidar, lidar.sweep(e, b, torch.ones(1, len(boxes), dtype=torch.bool))

    def base_link(self, pts, hit):
        b = self.L.to_base_link(pts, self.spec.mount)
        return b[0][hit[0]].numpy()

    def gap(self, pts, hit):
        cx, length, width, height = EGO_BOX
        return float(self.L.corridor_gap(self.L.to_base_link(pts, self.spec.mount), hit,
                                         cx, length, width, height)[0])

    def test_a_walker_ahead_gives_seats_lidar_gap(self):
        from scensim_agent.adapters import aeb_ttc
        _, (pts, hit) = self.sweep((0.0, 0.0, 0.0), [box(15.0, 0.0, 0.0, WALKER)])
        cx, length, width, height = EGO_BOX
        seats = aeb_ttc.lidar_gap(self.base_link(pts, hit), cx, length, width, height)
        self.assertEqual(self.gap(pts, hit), seats)
        # the walker's near face is 15 - 0.25 m out; the bumper at cx + length / 2
        self.assertAlmostEqual(seats, 15.0 - 0.25 - (cx + length / 2), places=6)

    def test_every_hit_is_on_the_box_or_the_ground(self):
        _, (pts, hit) = self.sweep((3.0, -2.0, 0.4), [box(3.0 + 12 * math.cos(0.4),
                                                          -2.0 + 12 * math.sin(0.4), 1.0,
                                                          WALKER)])
        b = self.base_link(pts, hit)
        on_ground = np.abs(b[:, 2]) < 1e-6
        self.assertTrue(on_ground.any() and (~on_ground).any())
        # the walker's points in its own frame lie on a face of its box
        c, s = math.cos(1.0 - 0.4), math.sin(1.0 - 0.4)
        rel = b[~on_ground] - np.array([12.0, 0.0, 0.0])
        u, v = c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]
        face = ((np.abs(np.abs(u) - 0.25) < 1e-6) | (np.abs(np.abs(v) - 0.3) < 1e-6)
                | (np.abs(rel[:, 2] - 1.8) < 1e-6))
        self.assertTrue(face.all())

    def test_an_empty_corridor_on_flat_ground_is_inf(self):
        _, (pts, hit) = self.sweep((0.0, 0.0, 0.0), [box(15.0, 6.0, 0.0, WALKER)])
        self.assertEqual(self.gap(pts, hit), math.inf)

    def test_the_nearest_box_in_the_corridor_is_what_it_sees(self):
        truck = (0.0, 0.0, 6.0, 2.4, 3.2)
        _, (pts, hit) = self.sweep((0.0, 0.0, 0.0), [box(15.0, 0.0, 0.0, WALKER),
                                                     box(10.0, 0.0, 0.0, truck)])
        cx, length, *_ = EGO_BOX
        self.assertAlmostEqual(self.gap(pts, hit), 10.0 - 3.0 - (cx + length / 2), places=6)

    def test_past_its_range_it_sees_nothing(self):
        short = self.L.LidarSpec(self.spec.elevations_deg, self.spec.columns, 12.0,
                                 self.spec.mount)
        _, (pts, hit) = self.sweep((0.0, 0.0, 0.0), [box(15.0, 0.0, 0.0, WALKER)], spec=short)
        self.assertEqual(self.gap(pts, hit), math.inf)

    def test_a_narrow_walker_between_two_columns_is_missed(self):
        # 1024 columns: 0.35 deg apart, 0.92 m at 150 m; a 0.3 m walker centred between two
        thin = (0.0, 0.0, 0.3, 0.3, 1.8)
        step = 2 * math.pi / self.spec.columns
        t, _ = self.spec.mount
        a = step / 2 - 0.0364 + 1.575 - math.pi / 2   # half a column off the nearest one
        x, y = t[0] + 150 * math.cos(a), t[1] + 150 * math.sin(a)
        _, (pts, hit) = self.sweep((0.0, 0.0, 0.0), [box(x, y, 0.0, thin)])
        b = self.base_link(pts, hit)
        near = np.hypot(b[:, 0] - x, b[:, 1] - y) < 1.0
        self.assertFalse(near.any())

    def test_the_points_are_in_the_sensor_frame(self):
        # the same scene moved rigidly in the world: the same points in the sensor frame
        _, (p1, h1) = self.sweep((0.0, 0.0, 0.0), [box(15.0, 0.5, 0.2, WALKER)])
        x0, y0, yaw = 120.0, -40.0, 2.1
        c, s = math.cos(yaw), math.sin(yaw)
        _, (p2, h2) = self.sweep((x0, y0, yaw), [box(x0 + c * 15.0 - s * 0.5,
                                                     y0 + s * 15.0 + c * 0.5, yaw + 0.2,
                                                     WALKER)])
        self.assertTrue(torch.equal(h1, h2))
        self.assertTrue(torch.allclose(p1[h1], p2[h2], atol=1e-9))
        # the mount turns the sensor 1.575 rad: a point straight ahead of the car is at its -y
        ahead = p1[0][h1[0]]
        ahead = ahead[self.L.to_base_link(ahead, self.spec.mount)[:, 2] > 0.05]   # the walker's
        self.assertGreater(len(ahead), 0)
        self.assertLess(float(ahead[:, 1].mean()), -10.0)
        self.assertLess(float(ahead[:, 0].abs().max()), 2.0)

    def test_casting_only_the_corridors_rays_gives_the_whole_turns_gap(self):
        # random walkers and cars around the corridor, near and far: the same gap either way
        g = torch.Generator().manual_seed(225)
        n, e = 64, 4
        ego = torch.zeros(n, 3, dtype=torch.float64)
        u = lambda lo, hi, *shape: lo + (hi - lo) * torch.rand(*shape, generator=g,  # noqa
                                                                 dtype=torch.float64)
        boxes = torch.stack([u(2.0, 60.0, n, e), u(-4.0, 4.0, n, e), u(-math.pi, math.pi, n, e),
                             torch.zeros(n, e, dtype=torch.float64),
                             torch.zeros(n, e, dtype=torch.float64),
                             u(0.4, 5.0, n, e), u(0.4, 2.2, n, e), u(0.3, 2.5, n, e)], -1)
        valid = torch.ones(n, e, dtype=torch.bool)
        full = self.L.Lidar(self.spec, n=n, dtype=torch.float64)
        part = self.L.Lidar(self.spec, n=n, dtype=torch.float64, corridor=EGO_BOX)
        self.assertLess(part.d_sensor.shape[0], full.d_sensor.shape[0] // 8)
        gaps = []
        for lid in (full, part):
            pts, hit = lid.sweep(ego, boxes, valid)
            gaps.append(self.L.corridor_gap(self.L.to_base_link(pts, self.spec.mount), hit,
                                            *EGO_BOX))
        self.assertTrue(torch.isfinite(gaps[0]).sum() > n // 4)
        self.assertTrue(torch.equal(gaps[0], gaps[1]))


@unittest.skipIf(torch is None, "torch is not importable here")
class Noise(unittest.TestCase):
    def lidar(self, seeds, **kw):
        from scensim_batch import lidar as L
        spec = L.LidarSpec.from_vehicle(MODEL3, "top")
        return L.Lidar(spec, n=len(seeds), dtype=torch.float64, seeds=seeds, **kw)

    def scene(self, n):
        e = torch.zeros(n, 3, dtype=torch.float64)
        b = torch.tensor([box(15.0, 0.0, 0.0, WALKER)] * n, dtype=torch.float64).reshape(n, 1, 8)
        return e, b, torch.ones(n, 1, dtype=torch.bool)

    def test_by_default_it_draws_nothing(self):
        a, b = self.lidar([1, 2]), self.lidar([3, 4])
        pa, ha = a.sweep(*self.scene(2))
        pb, hb = b.sweep(*self.scene(2))
        self.assertTrue(torch.equal(pa, pb) and torch.equal(ha, hb))

    def test_a_slot_s_draws_follow_its_seed_and_a_reset_reseeds(self):
        kw = dict(range_sigma_m=0.02, dropout_p=0.1)
        a, b = self.lidar([7, 8], **kw), self.lidar([7, 9], **kw)
        pa, ha = a.sweep(*self.scene(2))
        pb, hb = b.sweep(*self.scene(2))
        self.assertTrue(torch.equal(pa[0], pb[0]) and torch.equal(ha[0], hb[0]))
        self.assertFalse(torch.equal(ha[1], hb[1]) and torch.equal(pa[1], pb[1]))
        a.reset(torch.tensor([True, False]))
        pa2, ha2 = a.sweep(*self.scene(2))
        self.assertTrue(torch.equal(pa2[0], pa[0]) and torch.equal(ha2[0], ha[0]))


def _run(entities, n=1):
    from types import SimpleNamespace as NS
    ents = [NS(cx=cx, cy=0.0, length=l, width=w, height=h) for cx, l, w, h in entities]
    return NS(ego=0, c=NS(n=n, entities=ents))


EGO_ENT = (1.4, 4.79, 2.06, 1.44)
WALKER_ENT = (0.0, 0.5, 0.6, 1.8)
CAR_ENT = (1.4, 4.79, 2.06, 1.44)


def _obs(xs, ys=None, yaws=None, vs=None):
    t = lambda q: torch.tensor([q], dtype=torch.float64)   # noqa: E731
    n = len(xs)
    return {"x": t(xs), "y": t(ys or [0.0] * n), "yaw": t(yaws or [0.0] * n),
            "v": t(vs or [0.0] * n)}


@unittest.skipIf(torch is None, "torch is not importable here")
class CorridorGapSensor(unittest.TestCase):
    """A policy's sensor (#225): the gap ahead in the ego's corridor from a lidar sweep cast
    from the ego's TRUE pose in the observation against every other entity's box."""

    def setUp(self):
        from scensim_batch import lidar as L
        self.L = L
        self.spec = L.LidarSpec.from_vehicle(MODEL3, "top")

    def test_the_gap_to_the_nearest_box_in_the_corridor(self):
        sensor = self.L.CorridorGap(_run([EGO_ENT, WALKER_ENT, CAR_ENT]), self.spec,
                                    dtype=torch.float64)
        # the walker at 20 m in the lane, a parked car at 12 m beside it, out of the corridor
        g = sensor(_obs([0.0, 20.0, 12.0], [0.0, 0.0, 4.0]))
        self.assertAlmostEqual(float(g[0]), 20.0 - 0.25 - (1.4 + 4.79 / 2), places=6)
        # the car pulled into the lane, nearer: it is what the sensor sees
        g = sensor(_obs([0.0, 20.0, 12.0], [0.0, 0.0, 0.0]))
        self.assertAlmostEqual(float(g[0]), 12.0 + 1.4 - 4.79 / 2 - (1.4 + 4.79 / 2), places=6)

    def test_it_reads_the_true_pose_and_nothing_else(self):
        sensor = self.L.CorridorGap(_run([EGO_ENT, WALKER_ENT]), self.spec, dtype=torch.float64)
        a = sensor(_obs([0.0, 20.0]))
        b = sensor(_obs([5.0, 25.0], [3.0, 3.0]))          # the scene moved rigidly
        self.assertAlmostEqual(float(a[0]), float(b[0]), places=9)


@unittest.skipIf(torch is None, "torch is not importable here")
class AebTtcOnTheLidar(unittest.TestCase):
    """AebTtc(gap=...) brakes on the corridor gap (seats' aeb_ttc's evidence), not on the
    walker's true box; a pilot's sensed pose (#204) gates when it may decide, never what."""

    def setUp(self):
        from scensim_batch import lidar as L
        from scensim_batch import pointmass as P
        self.L, self.P = L, P
        self.spec = L.LidarSpec.from_vehicle(MODEL3, "top")

    def aeb(self, ego_pose=None):
        run = _run([EGO_ENT, WALKER_ENT, CAR_ENT])
        return self.P.AebTtc(run, 1, ego_pose=ego_pose,
                             gap=self.L.CorridorGap(run, self.spec, dtype=torch.float64))

    def test_it_brakes_for_a_parked_car_the_truth_pilot_ignores(self):
        # at 10 m/s, the parked car's rear 8 m past the ego's bumper (TTC 0.8 s): its origin at
        # 8 + the ego's bumper (1.4 + 4.79 / 2) - its own rear offset (1.4 - 4.79 / 2) = 12.79;
        # the walker far off the lane
        obs = _obs([0.0, 60.0, 12.79], [0.0, 9.0, 0.0], vs=[10.0, 0.0, 0.0])
        run = _run([EGO_ENT, WALKER_ENT, CAR_ENT])
        truth = self.P.AebTtc(run, 1)
        self.assertEqual(float(truth(obs)["acceleration"][0]), 0.0)
        self.assertEqual(float(self.aeb()(obs)["acceleration"][0]), -self.P.DECEL)

    def test_a_sensed_pose_gates_but_does_not_decide(self):
        obs = _obs([0.0, 15.0, 80.0], [0.0, 0.0, 9.0], vs=[10.0, 0.0, 0.0])
        wrong = lambda o: (np.array([500.0]), np.array([-300.0]), np.array([2.0]),   # noqa: E731
                           np.array([True]))
        none_yet = lambda o: (np.array([0.0]), np.array([0.0]), np.array([0.0]),   # noqa: E731
                              np.array([False]))
        self.assertEqual(float(self.aeb(ego_pose=wrong)(obs)["acceleration"][0]), -self.P.DECEL)
        self.assertEqual(float(self.aeb(ego_pose=none_yet)(obs)["acceleration"][0]), 0.0)


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(torch is None, "torch is not importable here")
class AebTtcPredictCrossing(unittest.TestCase):
    """scensim #354: AebTtc(predict="crossing") brakes for a walker beside the corridor that is
    walking into it in time, on the lidar's side points and on the truth alike, before the walker
    is in the corridor; without it, not yet. A parked car beside the lane does not count."""

    def setUp(self):
        from scensim_batch import lidar as L
        from scensim_batch import pointmass as P
        self.L, self.P = L, P
        self.spec = L.LidarSpec.from_vehicle(MODEL3, "top")

    def drive(self, predict, lidar, walker_vy=1.4, steps=12):
        from types import SimpleNamespace as NS
        run = _run([EGO_ENT, WALKER_ENT, CAR_ENT])
        run.ctx = NS(t=torch.zeros(1, dtype=torch.float64))
        gap = (self.L.CorridorGap(run, self.spec, dtype=torch.float64, predict=predict)
               if lidar else None)
        aeb = self.P.AebTtc(run, 1, gap=gap, predict=predict)
        half = 2.06 / 2 + 0.1
        a = None
        for k in range(steps):
            t = 0.05 * k
            run.ctx.t = torch.full((1,), t, dtype=torch.float64)
            # the ego at 8.3 m/s; the walker 20 m ahead, its near edge 1.0 m beside the corridor
            # at t 0, walking toward it (in the corridor from step 14 on); a parked car 4.5 m to
            # the left, 12 m ahead
            wy = -(half + 1.0 + 0.3) + walker_vy * t
            a = aeb(_obs([8.3 * t, 20.0, 12.0], [0.0, wy, 4.5], [0.0, math.pi / 2, 0.0],
                         vs=[8.3, abs(walker_vy), 0.0]))
        return float(a["acceleration"][0])

    def test_it_brakes_before_the_walker_is_in_the_corridor(self):
        for lidar in (True, False):
            with self.subTest(lidar=lidar):
                self.assertEqual(self.drive("crossing", lidar), -self.P.DECEL)
                self.assertEqual(self.drive(None, lidar), 0.0)

    def test_a_walker_standing_beside_the_corridor_does_not_count(self):
        for lidar in (True, False):
            with self.subTest(lidar=lidar):
                self.assertEqual(self.drive("crossing", lidar, walker_vy=0.0), 0.0)

    def test_the_lidar_needs_predict_too(self):
        run = _run([EGO_ENT, WALKER_ENT])
        with self.assertRaisesRegex(ValueError, "CorridorGap needs"):
            self.P.AebTtc(run, 1, gap=self.L.CorridorGap(run, self.spec), predict="crossing")
