"""The MuSHR's sensed state (issue 226): the drift task observes the car through its RealSense
D435i, the visual-inertial odometry WheeledLab's real drift car steered by (arXiv 2502.07380,
section 4.1), not its true state.

`scensim_batch.vio`: the VIO (position, roll/pitch/yaw, body velocity) at the camera's rate and
the gyro (body angular rate) at the IMU's, both from the car's spec (sim_vehicle_spec
mushr_nano: d435i_color, d435i_imu), each a sample held until the next. The noise is
counter-based, as the GNSS receiver's (issue 204): a hash of (the slot's seed, the sample's
index, the component), so a slot draws the same alone or in a batch, and a replay the same. The
drift task's source rule: `vio` by default, `truth_debug` only in a debug project, marked."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

try:
    import torch
except ImportError:          # the lane's rule: say so rather than fail to collect
    torch = None

NS = 1_000_000_000
STEP_NS = 20_000_000         # the drift task's control step: dt 0.005 x decimation 4


def frames(n_steps):
    return [k * STEP_NS for k in range(n_steps)]


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class TheRatesAreTheSpecs(unittest.TestCase):
    def test_the_vio_runs_at_the_camera_s_rate_and_the_gyro_at_the_imu_s(self):
        from scensim_batch import vio
        self.assertEqual(vio.rates("mushr_nano"), (30.0, 200.0))


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class SampleAndHold(unittest.TestCase):
    def sensor(self, rate, sigma=0.0, n=2, seed=7):
        from scensim_batch import vio
        return vio.HeldSensor(torch.full((n,), seed, dtype=torch.int64), rate, [sigma] * 3,
                              stream=100)

    def run_ramp(self, s, steps=20):
        """Truth = the frame's time in s, in every column; the held values per step."""
        out = []
        for t in frames(steps):
            truth = torch.full((s.n, 3), t / NS, dtype=torch.float64)
            out.append(s.measure(torch.full((s.n,), t, dtype=torch.int64), truth)[0, 0].item())
        return out

    def test_a_30_hz_sample_holds_across_50_hz_steps(self):
        got = self.run_ramp(self.sensor(30.0))
        # a new sample whenever floor(t / (1/30 s)) advances, the truth at that frame
        want, last = [], None
        for t in frames(20):
            k = (t * 30) // NS
            if k != last:
                held, last = t / NS, k
            want.append(held)
        self.assertEqual(got, want)
        self.assertLess(len(set(got)), 20)          # some steps hold

    def test_a_200_hz_gyro_is_fresh_every_step(self):
        got = self.run_ramp(self.sensor(200.0))
        self.assertEqual(got, [t / NS for t in frames(20)])

    def test_no_noise_is_the_truth_at_the_sample(self):
        s = self.sensor(200.0)
        truth = torch.tensor([[1.0, -2.0, 3.0], [4.0, 5.0, -6.0]], dtype=torch.float64)
        got = s.measure(torch.zeros(2, dtype=torch.int64), truth)
        self.assertTrue(torch.equal(got, truth))


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class Noise(unittest.TestCase):
    def draws(self, seeds, sigma=0.5, steps=2000, rate=200.0):
        from scensim_batch import vio
        s = vio.HeldSensor(torch.as_tensor(seeds, dtype=torch.int64), rate, [sigma] * 3,
                           stream=100)
        out = []
        for t in frames(steps):
            n = len(seeds)
            out.append(s.measure(torch.full((n,), t, dtype=torch.int64),
                                 torch.zeros(n, 3, dtype=torch.float64)))
        return torch.stack(out)            # [steps, N, 3]

    def test_the_noise_has_its_sigma_and_independent_columns(self):
        d = self.draws([3])
        self.assertAlmostEqual(float(d.std()), 0.5, delta=0.03)
        import numpy as np         # apt torch 1.8 (the batch lane's) has no corrcoef
        c = np.corrcoef(d[:, 0, :].numpy().T)
        self.assertLess(float(np.abs(c - np.eye(3)).max()), 0.1)

    def test_a_slot_draws_the_same_alone_or_in_a_batch(self):
        alone = self.draws([11], steps=50)[:, 0]
        batch = self.draws([5, 11, 9], steps=50)[:, 1]
        self.assertTrue(torch.equal(alone, batch))

    def test_another_seed_draws_other_noise(self):
        d = self.draws([1, 2], steps=50)
        self.assertFalse(torch.equal(d[:, 0], d[:, 1]))

    def test_a_reset_starts_the_slot_over_with_its_new_seed(self):
        from scensim_batch import vio
        s = vio.HeldSensor(torch.tensor([4, 4], dtype=torch.int64), 30.0, [0.5] * 3, stream=100)
        z = torch.zeros(2, 3, dtype=torch.float64)
        for t in frames(10):
            s.measure(torch.full((2,), t, dtype=torch.int64), z)
        s.reset(torch.tensor([False, True]), torch.tensor([4, 8], dtype=torch.int64))
        t0 = torch.zeros(2, dtype=torch.int64)       # the reset slot's episode starts at 0 again
        got = s.measure(t0, z)
        fresh = vio.HeldSensor(torch.tensor([8], dtype=torch.int64), 30.0, [0.5] * 3, stream=100)
        self.assertTrue(torch.equal(got[1], fresh.measure(t0[:1], z[:1])[0]))


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class SensedState(unittest.TestCase):
    def test_the_observation_terms_come_from_the_vio_and_the_gyro(self):
        """pos, euler and lin_vel from the VIO (held at 30 Hz), ang_vel from the gyro (fresh at
        200 Hz); with no noise they are the truth at their samples."""
        from scensim_batch import vio
        st = vio.SensedState(2, seed=1, sigmas={"pos": 0.0, "euler": 0.0, "lin_vel": 0.0,
                                                 "ang_vel": 0.0})
        got = []
        for t in frames(3):
            v = t / NS
            x = torch.full((2, 3), v, dtype=torch.float32)
            got.append(st(torch.full((2,), t, dtype=torch.int64), x, x + 1, x + 2, x + 3))
        pos, euler, lin, ang = got[1]                # t = 0.02 s: the VIO holds its t = 0 sample
        self.assertTrue(torch.equal(pos, torch.zeros(2, 3)))
        self.assertTrue(torch.equal(euler, torch.ones(2, 3)))
        self.assertTrue(torch.equal(lin, torch.full((2, 3), 2.0)))
        self.assertTrue(torch.allclose(ang, torch.full((2, 3), 3.02)))
        self.assertEqual(pos.dtype, torch.float32)


class TheSourceRule(unittest.TestCase):
    def project(self, purpose):
        d = Path(tempfile.mkdtemp())
        (d / "testbench.yaml").write_text(f"purpose: {purpose}\nsimulator: carla\n")
        return str(d)

    def test_vio_is_the_default_and_marks_nothing(self):
        from scensim_batch import vio
        self.assertEqual(vio.observation_marks(self.project("evaluation")), ("vio", []))

    def test_truth_is_a_debug_run_only(self):
        from scensim_batch import vio
        with self.assertRaisesRegex(ValueError, "purpose: debug"):
            vio.observation_marks(self.project("evaluation"), "truth_debug")
        self.assertEqual(vio.observation_marks(self.project("debug"), "truth_debug"),
                         ("truth_debug", ["ego_state_truth_debug"]))

    def test_another_source_is_refused_by_name(self):
        from scensim_batch import vio
        with self.assertRaisesRegex(ValueError, "state_source 'gps': one of vio, truth_debug"):
            vio.observation_marks(self.project("debug"), "gps")


if __name__ == "__main__":
    unittest.main()
