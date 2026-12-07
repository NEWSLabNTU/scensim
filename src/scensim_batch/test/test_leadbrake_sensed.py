"""Issue 204 on the leadbrake task: its policy observes the ego through the car's sensors (the
GNSS receiver and the pose filter, `scensim_batch.ego_pose`) by default, `truth_debug` only
under `purpose: debug`. The lead's terms (gap, closing speed, the lead's acceleration) are the
lead's true state until #227 gives the batch a sensed lead: labelled `lead_truth_debug`, so the
task runs only from a project whose settings say `purpose: debug`.

`LB.observation_marks(project, pose_source)` resolves both (the cfg's `pose_source` and
`debug`); `LB.SensedEgo` is the ego's observed (y, yaw, v, yaw rate) per env: no pose before the
filter starts (y 0 and yaw 0, the lane's centre line, where every episode starts), the velocity
report as it is, and each episode its own noise draw."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))
sys.path.insert(0, str(HERE.parents[1] / "scensim_agent"))
# this checkout's sim_vehicle_spec (the gnss mount): Isaac's Python has no install of it
SVS = Path(__file__).resolve().parents[2] / "sim_vehicle_spec"
if str(SVS) not in sys.path:
    sys.path.insert(0, str(SVS))
DEBUG = HERE / "data" / "leadbrake_rl"         # its testbench.yaml says purpose: debug
NS = 1_000_000_000
STEP = 50_000_000                              # the task's 20 Hz policy step

try:
    import torch
    from scensim_batch.tasks import leadbrake as LB
except ImportError:      # pragma: no cover
    torch = None


@unittest.skipIf(torch is None, "no torch")
class TheMarks(unittest.TestCase):
    def test_the_lead_is_truth_so_a_debug_project_only(self):
        self.assertEqual(LB.observation_marks(str(DEBUG), "sensors"),
                         ("sensors", ["lead_truth_debug"]))
        self.assertEqual(LB.observation_marks(str(DEBUG), ""),
                         ("sensors", ["lead_truth_debug"]))
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, r"purpose: debug.*#227"):
                LB.observation_marks(d, "sensors")

    def test_the_true_pose_adds_its_mark(self):
        self.assertEqual(LB.observation_marks(str(DEBUG), "truth_debug"),
                         ("truth_debug", ["lead_truth_debug", "pilot_truth_pose"]))


@unittest.skipIf(torch is None, "no torch")
class TheSensedEgo(unittest.TestCase):
    def episode(self, ego, n, frames, y0=0.3, yaw=0.01, v=10.0, mask=None):
        out = []
        for k in range(frames):
            t = torch.full((n,), k * STEP, dtype=torch.int64)
            s = v * k * STEP / NS
            x = torch.full((n,), s * math.cos(yaw), dtype=torch.float64)
            y = torch.full((n,), y0 + s * math.sin(yaw), dtype=torch.float64)
            out.append((y, ego(t, x, y, torch.full_like(x, yaw), torch.full_like(x, v),
                               torch.zeros_like(x))))
        return out

    def test_no_pose_then_the_true_one_within_the_noise_and_the_velocity_as_reported(self):
        ego = LB.SensedEgo(2, seed=3, device="cpu")
        frames = self.episode(ego, 2, 40)
        _, (y, yaw, v, r) = frames[0]
        self.assertEqual((y.tolist(), yaw.tolist()), ([0.0, 0.0], [0.0, 0.0]))
        self.assertEqual((v.tolist(), r.tolist()), ([10.0, 10.0], [0.0, 0.0]))
        for truth_y, (y, yaw, v, _) in frames[4:]:
            self.assertLess(float((y - truth_y).abs().max()), 0.05)
            self.assertLess(float((yaw - 0.01).abs().max()), math.radians(1.0))

    def test_each_episode_draws_its_own_noise_and_a_replay_the_same(self):
        def two_episodes():
            ego = LB.SensedEgo(1, seed=3, device="cpu")
            a = [o[1][0] for o in self.episode(ego, 1, 12)]
            ego.reset(torch.tensor([True]))
            b = [o[1][0] for o in self.episode(ego, 1, 12)]
            return torch.cat(a[4:]), torch.cat(b[4:])
        a, b = two_episodes()
        self.assertFalse(torch.equal(a, b), "a new episode, a new draw")
        a2, b2 = two_episodes()
        self.assertTrue(torch.equal(a, a2) and torch.equal(b, b2), "a replay draws the same")

    def test_the_mount_is_the_model_3s(self):
        try:
            from sim_vehicle_spec import spec  # noqa: F401
        except ImportError as e:
            self.skipTest(f"no sim_vehicle_spec ({e})")
        ego = LB.SensedEgo(1, seed=0, device="cpu")
        self.assertAlmostEqual(ego.pose.gnss.lx, 0.797, places=2)


@unittest.skipIf(torch is None, "no torch")
class TheCfg(unittest.TestCase):
    def test_resolve_refuses_an_evaluation_project_and_marks_a_debug_one(self):
        try:
            from scensim_batch.tasks.leadbrake_env import LeadBrakeEnvCfg
        except ImportError as e:      # outside Isaac Lab's Python
            self.skipTest(f"no Isaac Lab: {e}")
        cfg = LeadBrakeEnvCfg(num_envs=2)
        self.assertEqual(cfg.pose_source, "sensors")
        cfg.project_dir = str(DEBUG)
        cfg.resolve()
        self.assertEqual(cfg.debug, ["lead_truth_debug"])
        with tempfile.TemporaryDirectory() as d:
            import shutil
            shutil.copytree(DEBUG / "scenarios", Path(d) / "scenarios")
            cfg.project_dir = d
            with self.assertRaisesRegex(ValueError, r"purpose: debug.*#227"):
                cfg.resolve()


if __name__ == "__main__":
    unittest.main()
