"""The batch ego's GNSS receiver (issue 204): scensim_batch.gnss, the bridges' model per slot.

A fix of the antenna's (gnss_link's) map position and the receiver's heading (gnss_link's yaw),
at the spec's gnss rate (10 Hz: on the frames whose stamp is a multiple of 100 ms), with the
bridges' defaults: 0.02 m horizontal and 0.04 m vertical white noise per fix, a per-receiver
bias of 0 m, 0.2 deg on the heading. The noise is drawn from the slot's seed and the fix's
index, never from a shared stream, so a replay of a record draws the same noise, a slot draws
the same alone or in any batch, and a reset slot starts its sequence again.
"""
import math
import sys
import unittest
from pathlib import Path

try:
    import torch
except ImportError:
    raise unittest.SkipTest("no torch")

NS = 1_000_000_000
FRAME_NS = 50_000_000
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
# this checkout's sim_vehicle_spec (the gnss mount): Isaac's Python has no install of it
SVS = Path(__file__).resolve().parents[2] / "sim_vehicle_spec"
if str(SVS) not in sys.path:
    sys.path.insert(0, str(SVS))
LEVER = (0.797, 0.0, 1.80)


def model(n, seeds=None, **kw):
    from scensim_batch import gnss
    seeds = torch.arange(n, dtype=torch.int64) + 100 if seeds is None else seeds
    return gnss.GnssModel(seeds, lever=LEVER, mount_yaw=-0.0364, dtype=torch.float64, **kw)


def pose(n, x=10.0, y=-4.0, z=0.0, yaw=0.7):
    f = lambda v: torch.full((n,), v, dtype=torch.float64)   # noqa: E731
    return f(x), f(y), f(z), f(yaw)


class TheRate(unittest.TestCase):
    def test_ten_fixes_a_second_on_the_100_ms_frames_each_with_its_heading(self):
        m = model(3)
        fixes = []
        for k in range(1, 21):
            t = torch.full((3,), k * FRAME_NS, dtype=torch.int64)
            r = m.measure(t, *pose(3))
            self.assertTrue(torch.equal(r.fix, r.heading), "a heading goes out with every fix")
            fixes.append(bool(r.fix[0]))
            self.assertEqual(bool(r.fix[0]), (k * FRAME_NS) % (NS // 10) == 0)
        self.assertEqual(sum(fixes), 10)


class TheGeometry(unittest.TestCase):
    def test_without_noise_the_fix_is_the_antenna_and_the_heading_its_yaw(self):
        m = model(1, sigma_xy=0.0, sigma_z=0.0, sigma_heading_deg=0.0)
        x, y, z, yaw = pose(1, yaw=0.7)
        r = m.measure(torch.tensor([NS // 10]), x, y, z, yaw)
        c, s = math.cos(0.7), math.sin(0.7)
        self.assertAlmostEqual(float(r.x[0]), 10.0 + c * LEVER[0] - s * LEVER[1], places=12)
        self.assertAlmostEqual(float(r.y[0]), -4.0 + s * LEVER[0] + c * LEVER[1], places=12)
        self.assertAlmostEqual(float(r.z[0]), LEVER[2], places=12)
        self.assertAlmostEqual(float(r.yaw[0]), 0.7 - 0.0364, places=12)

    def test_the_variances_are_the_noise_the_filter_is_told(self):
        r = model(1).measure(torch.tensor([NS // 10]), *pose(1))
        self.assertAlmostEqual(float(r.var_xy[0]), 0.02 ** 2, places=15)
        self.assertAlmostEqual(float(r.var_yaw[0]), math.radians(0.2) ** 2, places=15)


class TheNoise(unittest.TestCase):
    def draws(self, m, n, fixes):
        out = []
        for j in range(1, fixes + 1):
            r = m.measure(torch.full((n,), j * NS // 10, dtype=torch.int64), *pose(n))
            out.append(torch.stack([r.x, r.y, r.z, r.yaw], -1))
        return torch.stack(out, 1)        # [n, fixes, 4]

    def test_its_spread_is_the_bridges_defaults(self):
        d = self.draws(model(400), 400, 50).reshape(-1, 4)
        d = d - d.mean(0)
        sd = d.std(0)
        for got, want in ((sd[0], 0.02), (sd[1], 0.02), (sd[2], 0.04),
                          (sd[3], math.radians(0.2))):
            self.assertLess(abs(float(got) / want - 1.0), 0.03, (float(got), want))

    def test_it_is_centred_with_no_bias(self):
        d = self.draws(model(400), 400, 50).reshape(-1, 4)
        x0 = 10.0 + math.cos(0.7) * LEVER[0]
        self.assertLess(abs(float(d[:, 0].mean()) - x0), 4 * 0.02 / math.sqrt(len(d)))

    def test_a_replay_draws_the_same_and_slots_draw_their_own(self):
        a = self.draws(model(4), 4, 5)
        self.assertTrue(torch.equal(a, self.draws(model(4), 4, 5)))
        self.assertFalse(torch.equal(a[0], a[1]))

    def test_a_slot_draws_the_same_alone_or_in_any_batch(self):
        big = self.draws(model(8), 8, 5)
        alone = self.draws(model(1, seeds=torch.tensor([103])), 1, 5)
        self.assertTrue(torch.equal(big[3], alone[0]))

    def test_a_bias_is_one_offset_per_receiver(self):
        m = model(3, sigma_xy=0.0, sigma_z=0.0, sigma_heading_deg=0.0, bias_m=0.5)
        d = self.draws(m, 3, 6)
        self.assertTrue(torch.allclose(d[:, 0], d[:, -1]), "the same offset every fix")
        off = torch.hypot(d[:, 0, 0] - d[0, 0, 0], d[:, 0, 1] - d[0, 0, 1])
        self.assertGreater(float(off.max()), 0.0, "each receiver its own")


class TheMountComesFromTheSpec(unittest.TestCase):
    def test_the_model_3s_lever_and_yaw(self):
        try:
            from sim_vehicle_spec import spec as S  # noqa: F401
        except ImportError as e:
            self.skipTest(f"no sim_vehicle_spec ({e})")
        from scensim_batch import gnss
        lever, yaw = gnss.mount("tesla_model3")
        self.assertLess(math.dist(lever, LEVER), 0.005, lever)
        self.assertAlmostEqual(yaw, -0.0364, places=3)


if __name__ == "__main__":
    unittest.main()
