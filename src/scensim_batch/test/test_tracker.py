"""The lead tracker (scensim #227; the user's choice 2026-12-07: alpha-beta-gamma): leadbrake's lead
terms from the lidar's gap over frames, never from the lead's state.

- The gap's tracker is the steady-state Kalman filter of a constant-acceleration target: fixed
  gains, the fixed point of the filter's Riccati recursion for measurement noise sigma_meas and
  white jerk sigma_jerk. State (g, g', g'') per slot.
- closing = v - lead_v = -g'; lead_a = g'' + the ego's own acceleration, from its sensed speed.
- A slot with no hit coasts (predicts) for up to `coast_s`; then the track is dropped. With no
  track the terms are the free road: gap = the lidar's range, closing 0, lead_a 0 (133). The
  frames with no track are counted per slot."""
import math
import unittest

try:
    import torch
except ImportError:
    torch = None

DT = 0.05


def drive(tracker, gaps, ego_v=None):
    """Feed per-step gaps (a list of floats or inf, one slot); returns the per-step outputs."""
    out = []
    for k, g in enumerate(gaps):
        v = torch.tensor([ego_v[k] if ego_v else 10.0], dtype=torch.float64)
        out.append(tracker.step(torch.tensor([g], dtype=torch.float64), v))
    return out


@unittest.skipIf(torch is None, "torch is not importable here")
class Gains(unittest.TestCase):
    def test_the_gains_are_the_steady_state_kalman_gains(self):
        from scensim_batch import tracker as T
        t = T.LeadTracker(1, DT, sigma_meas=0.05, sigma_jerk=10.0, free_range=200.0,
                          dtype=torch.float64)
        K, P = t.gain, t.covariance
        F = torch.tensor([[1, DT, DT * DT / 2], [0, 1, DT], [0, 0, 1]], dtype=torch.float64)
        H = torch.tensor([[1.0, 0.0, 0.0]], dtype=torch.float64)
        Q = 10.0 ** 2 * torch.tensor(
            [[DT ** 5 / 20, DT ** 4 / 8, DT ** 3 / 6], [DT ** 4 / 8, DT ** 3 / 3, DT ** 2 / 2],
             [DT ** 3 / 6, DT ** 2 / 2, DT]], dtype=torch.float64)
        Pp = F @ P @ F.T + Q                          # one more predict and update: unchanged
        S = H @ Pp @ H.T + 0.05 ** 2
        K2 = Pp @ H.T / S
        self.assertTrue(torch.allclose(K2.flatten(), K, atol=1e-10))
        self.assertTrue(torch.allclose((torch.eye(3, dtype=torch.float64) - K2 @ H) @ Pp, P,
                                       atol=1e-12))
        self.assertTrue(0 < float(K[0]) < 1 and float(K[1]) > 0 and float(K[2]) > 0)


@unittest.skipIf(torch is None, "torch is not importable here")
class Tracking(unittest.TestCase):
    def tracker(self, n=1, **kw):
        from scensim_batch import tracker as T
        kw.setdefault("sigma_meas", 0.02)
        return T.LeadTracker(n, DT, sigma_jerk=10.0, free_range=200.0, dtype=torch.float64,
                             **kw)

    def test_a_lead_closing_at_constant_speed(self):
        gaps = [40.0 - 5.0 * DT * k for k in range(40)]          # closing 5 m/s
        o = drive(self.tracker(), gaps)[-1]
        self.assertAlmostEqual(float(o.closing[0]), 5.0, delta=1e-3)
        self.assertAlmostEqual(float(o.lead_a[0]), 0.0, delta=1e-2)
        self.assertAlmostEqual(float(o.gap[0]), gaps[-1], delta=1e-3)

    def test_a_braking_lead_and_a_braking_ego(self):
        """The lead brakes at 6 m/s^2 from 12 m/s, the ego at 2 m/s^2 from 12 m/s, from 30 m:
        lead_a is the gap's acceleration plus the ego's own, within 0.5 m/s^2 after 1 s."""
        gaps, vs = [], []
        for k in range(21):
            t = k * DT
            gaps.append(30.0 + (12 * t - 3 * t * t) - (12 * t - 1 * t * t))
            vs.append(12.0 - 2.0 * t)
        o = drive(self.tracker(), gaps, vs)[-1]
        self.assertAlmostEqual(float(o.lead_a[0]), -6.0, delta=0.5)
        self.assertAlmostEqual(float(o.closing[0]), (12 - 2 * 1.0) - (12 - 6 * 1.0), delta=0.2)

    def test_seeded_noise_gives_the_same_track(self):
        g = torch.Generator().manual_seed(227)
        gaps = [40.0 - 5.0 * DT * k + 0.05 * float(torch.randn(1, generator=g))
                for k in range(80)]
        t = self.tracker(sigma_meas=0.05)
        a = drive(t, gaps)
        b = drive(self.tracker(sigma_meas=0.05), gaps)
        self.assertEqual([float(x.closing[0]) for x in a], [float(x.closing[0]) for x in b])
        # consistent with its own covariance: within 4 of its steady-state sigmas of g'
        err = [abs(float(x.closing[0]) - 5.0) for x in a[40:]]
        self.assertLess(max(err), 4 * float(t.covariance[1, 1]) ** 0.5)


@unittest.skipIf(torch is None, "torch is not importable here")
class TrackLife(unittest.TestCase):
    def tracker(self, n=1):
        from scensim_batch import tracker as T
        return T.LeadTracker(n, DT, sigma_meas=0.02, sigma_jerk=10.0, free_range=200.0,
                             coast_s=0.5, dtype=torch.float64)

    def test_before_any_hit_the_road_is_free(self):
        o = drive(self.tracker(), [math.inf] * 3)
        for x in o:
            self.assertEqual((float(x.gap[0]), float(x.closing[0]), float(x.lead_a[0])),
                             (200.0, 0.0, 0.0))
        self.assertEqual(int(o[-1].no_track_frames[0]), 3)

    def test_the_first_hit_starts_a_track_at_rest(self):
        o = drive(self.tracker(), [math.inf, 30.0])[-1]
        self.assertEqual((float(o.gap[0]), float(o.closing[0]), float(o.lead_a[0])),
                         (30.0, 0.0, 0.0))

    def test_a_coasting_track_is_not_a_free_road(self):
        gaps = [40.0 - 5.0 * DT * k for k in range(30)]
        o = drive(self.tracker(), gaps + [math.inf] * 8)      # 0.4 s without a hit
        last = o[-1]
        self.assertLess(float(last.gap[0]), gaps[-1])          # still closing: predicted
        self.assertAlmostEqual(float(last.closing[0]), 5.0, delta=0.05)
        self.assertEqual(int(last.no_track_frames[0]), 0)

    def test_past_the_coast_the_track_is_dropped(self):
        gaps = [40.0 - 5.0 * DT * k for k in range(30)]
        o = drive(self.tracker(), gaps + [math.inf] * 12)     # 0.6 s without a hit
        last = o[-1]
        self.assertEqual((float(last.gap[0]), float(last.closing[0]), float(last.lead_a[0])),
                         (200.0, 0.0, 0.0))
        self.assertGreater(int(last.no_track_frames[0]), 0)

    def test_a_reset_clears_its_slots_only(self):
        t = self.tracker(2)
        v = torch.tensor([10.0, 10.0], dtype=torch.float64)
        for k in range(10):
            t.step(torch.tensor([30.0 - k * 0.25, 30.0 - k * 0.25], dtype=torch.float64), v)
        t.reset(torch.tensor([True, False]))
        o = t.step(torch.tensor([math.inf, math.inf], dtype=torch.float64), v)
        self.assertEqual(float(o.gap[0]), 200.0)
        self.assertLess(float(o.gap[1]), 200.0)
        self.assertEqual(int(o.no_track_frames[0]), 1)


if __name__ == "__main__":
    unittest.main()
