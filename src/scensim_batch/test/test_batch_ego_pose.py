"""The batch ego's pose source (issue 204): the car's own sensors by default, the true pose only
as a debug option under a `purpose: debug` project, and the truth-only parts refused outside
one.

- `scensim_batch.ego_pose.pose_source(project, given)`: `sensors` (the default) or
  `truth_debug`, which a project whose settings do not say `purpose: debug` refuses (the
  project file is the one seats read, `scensim.project.debug_purpose`);
- `require_debug(project, what, issue)`: a part that reads the truth and has no sensed form yet
  (the batch's walker, #225; the drift task, #226) is refused outside `purpose: debug`, naming
  its issue;
- `SensedPose`: the GNSS receiver (`scensim_batch.gnss`) and the pose filter
  (`scensim_batch.pose_filter`) per slot, fed from the batch's state each frame; no pose until
  the filter starts, then the antenna's fix brought back to base_link.

search_run (K11c's search) runs `aeb_ttc` on the walker's true box: it is refused outside a
debug project, every outcome is marked `aeb_ttc_truth_debug` (and `pilot_truth_pose` when the
ego drives on its true pose), and each row names the ego's pose source.
"""
import importlib.util
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))
sys.path.insert(0, str(HERE.parents[1] / "scensim_agent"))
sys.path.insert(0, str(HERE.parents[1] / "scensim_launch" / "scripts"))
sys.path.insert(0, str(HERE))

try:
    import torch
    from test_core import DT, StraightWorld
except ImportError:
    torch = None

DEBUG = HERE / "data" / "batch_debug"            # testbench.yaml: purpose: debug
EVALUATION = HERE / "data" / "batch_evaluation"  # testbench.yaml: no purpose (evaluation)
NS = 1_000_000_000
LEVER, MOUNT_YAW = (0.797, 0.0, 1.80), -0.0364

CASE = HERE.parents[1] / "scensim_sampler" / "examples" / "cases" / "cs1_walker_gap_acceptance.xosc"
RECS = [{"id": f"{i:064x}", "values": {"ttc_entry": t},
         "scenario": {"path": "cases/cs1.xosc", "sha256": "0" * 64},
         "seeds": {"scenario": 1 + i, "pilots": {"walker": 2 + i}}}
        for i, t in enumerate((0.5, 1.5, 3.0, 6.0))]


def _search_run():
    spec = importlib.util.spec_from_file_location("search_run",
                                                  HERE.parent / "scripts" / "search_run.py")
    sr = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sr)
    return sr


@unittest.skipIf(torch is None, "no torch")
class ThePoseSource(unittest.TestCase):
    def test_the_default_is_the_sensors_anywhere(self):
        from scensim_batch import ego_pose as EP
        for project in (DEBUG, EVALUATION, None):
            self.assertEqual(EP.pose_source(project), "sensors")
            self.assertEqual(EP.pose_source(project, "sensors"), "sensors")

    def test_the_true_pose_only_under_purpose_debug(self):
        from scensim_batch import ego_pose as EP
        self.assertEqual(EP.pose_source(DEBUG, "truth_debug"), "truth_debug")
        for project in (EVALUATION, None):
            with self.assertRaisesRegex(ValueError, "purpose: debug"):
                EP.pose_source(project, "truth_debug")

    def test_another_source_is_refused_by_name(self):
        from scensim_batch import ego_pose as EP
        with self.assertRaisesRegex(ValueError, "sensors or truth_debug"):
            EP.pose_source(DEBUG, "truth")

    def test_a_truth_only_part_is_refused_outside_debug_naming_its_issue(self):
        from scensim_batch import ego_pose as EP
        EP.require_debug(DEBUG, "aeb_ttc reads the walker's true box", 225)
        for project in (EVALUATION, None):
            with self.assertRaisesRegex(ValueError, r"purpose: debug.*#225"):
                EP.require_debug(project, "aeb_ttc reads the walker's true box", 225)


@unittest.skipIf(torch is None, "no torch")
class TheSensedPose(unittest.TestCase):
    def drive(self, sp, n, frames, v=10.0, yaw=0.6, step=50_000_000, start=0):
        """A straight drive per slot; returns the truth and the estimate of every frame."""
        out = []
        x0 = torch.arange(n, dtype=torch.float64) * 5.0
        for k in range(start, start + frames):
            t = torch.full((n,), k * step, dtype=torch.int64)
            s = v * k * step / NS
            x = x0 + s * math.cos(yaw)
            y = torch.full((n,), s * math.sin(yaw), dtype=torch.float64)
            z = torch.zeros(n, dtype=torch.float64)
            yw = torch.full((n,), yaw, dtype=torch.float64)
            vv = torch.full((n,), v, dtype=torch.float64)
            e = sp(t, x, y, z, yw, vv, torch.zeros_like(vv), torch.zeros_like(vv))
            out.append(((x, y, yw), e))
        return out

    def sensed(self, n):
        from scensim_batch import ego_pose as EP
        return EP.SensedPose(torch.arange(n, dtype=torch.int64) + 7, lever=LEVER,
                             mount_yaw=MOUNT_YAW, dtype=torch.float64)

    def test_no_pose_before_the_first_fix_then_the_true_one_within_the_noise(self):
        frames = self.drive(self.sensed(3), 3, 40)
        self.assertFalse(bool(frames[0][1].valid.any()), "no fix folded in on frame 0")
        for (x, y, yw), e in frames[4:]:
            self.assertTrue(bool(e.valid.all()))
            self.assertLess(float(torch.hypot(e.x - x, e.y - y).max()), 0.1)
            self.assertLess(float((e.yaw - yw).abs().max()), math.radians(1.0))
            self.assertLess(float((e.v - 10.0).abs().max()), 1e-9)

    def test_a_reset_slot_starts_again_and_the_others_keep_theirs(self):
        sp = self.sensed(2)
        self.drive(sp, 2, 20)
        sp.reset(torch.tensor([True, False]))
        (_, e), = self.drive(sp, 2, 1, start=21)       # a frame off the fixes' 100 ms
        self.assertEqual(e.valid.tolist(), [False, True])


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class SearchRunIsADebugRun(unittest.TestCase):
    def run_batch(self, out, **kw):
        sr = _search_run()
        sr.run(RECS, CASE, StraightWorld(), Path(out), steps=240, step_time=DT, **kw)
        rows = [json.loads(x) for x in Path(out, "outcomes.jsonl").read_text().splitlines()]
        return rows, json.loads(Path(out, "run.json").read_text())

    def test_on_the_lidar_it_runs_outside_a_debug_project_unmarked(self):
        """#225: the walker sensed through the car's lidar is the default; the run is no longer
        a debug run, and its pilot says so."""
        for project in (EVALUATION, None):
            with tempfile.TemporaryDirectory() as d:
                rows, summary = self.run_batch(d, project=project)
            self.assertEqual(len(rows), len(RECS))
            for r in rows:
                self.assertEqual(r["outcome"]["debug"], [])
                self.assertEqual(r["outcome"]["pose_source"], {"ego": "sensors"})
                self.assertEqual(r["outcome"]["walker_source"], "lidar")
                self.assertEqual(r["outcome"]["system"]["pilot"]["kind"], "aeb_ttc (lidar)")
            self.assertEqual(summary["debug"], [])

    def test_the_walkers_true_box_is_refused_outside_a_debug_project(self):
        for project in (EVALUATION, None):
            with tempfile.TemporaryDirectory() as d, \
                    self.assertRaisesRegex(SystemExit, r"purpose: debug.*#225"):
                self.run_batch(d, project=project, walker_source="truth_debug")

    def test_the_walkers_true_box_and_the_true_pose_add_their_marks(self):
        with tempfile.TemporaryDirectory() as d:
            rows, summary = self.run_batch(d, project=DEBUG, walker_source="truth_debug")
        for r in rows:
            self.assertEqual(r["outcome"]["debug"], ["aeb_ttc_truth_debug"])
            self.assertEqual(r["outcome"]["system"]["pilot"]["kind"], "aeb_ttc (truth_debug)")
        with tempfile.TemporaryDirectory() as d:
            rows, summary = self.run_batch(d, project=DEBUG, walker_source="truth_debug",
                                           pose_source="truth_debug")
        for r in rows:
            self.assertEqual(r["outcome"]["debug"], ["aeb_ttc_truth_debug", "pilot_truth_pose"])
            self.assertEqual(r["outcome"]["pose_source"], {"ego": "truth_debug"})
        self.assertEqual(summary["debug"], ["aeb_ttc_truth_debug", "pilot_truth_pose"])

    def test_the_lidar_pilot_ends_each_record_as_the_truth_pilot(self):
        """The walker stands in the lane: the lidar sees its near face, as the true box gives it,
        so every record ends the same way, the closest gaps within a column's sampling."""
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            lidar, _ = self.run_batch(a, project=DEBUG)
            truth, _ = self.run_batch(b, project=DEBUG, walker_source="truth_debug")
        for s, t in zip(lidar, truth):
            self.assertEqual(s["record"], t["record"])
            self.assertEqual(s["outcome"].get("failed"), t["outcome"].get("failed"))
            self.assertLess(abs(s["outcome"]["score"] - t["outcome"]["score"]), 0.3)

    def test_the_sensed_ego_brakes_as_the_true_one_within_the_noise(self):
        """The filter's pose is the truth within centimetres: every record ends the same way,
        and the closest gaps agree within 0.2 m (the noise over the braking distance)."""
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            truth, _ = self.run_batch(b, project=DEBUG, pose_source="truth_debug",
                                      walker_source="truth_debug")
            sensed, _ = self.run_batch(a, project=DEBUG, walker_source="truth_debug")
        for s, t in zip(sensed, truth):
            self.assertEqual(s["record"], t["record"])
            self.assertEqual(s["outcome"].get("failed"), t["outcome"].get("failed"))
            self.assertLess(abs(s["outcome"]["score"] - t["outcome"]["score"]), 0.2)

    def test_tutorial_9s_project_is_an_evaluation(self):
        """The sampling example (Tutorial 9's `--project .`) reads no truth by default (#225), so
        it is an evaluation (the tutorial-04 ruling): its default run carries no debug marks,
        and either truth option is refused there."""
        example = HERE.parents[1] / "scensim_examples" / "sampling"
        with tempfile.TemporaryDirectory() as d:
            rows, summary = self.run_batch(d, project=example)
        self.assertTrue(all(r["outcome"]["debug"] == [] for r in rows))
        self.assertEqual(summary["debug"], [])
        for kw in ({"pose_source": "truth_debug"}, {"walker_source": "truth_debug"}):
            with tempfile.TemporaryDirectory() as d, \
                    self.assertRaisesRegex(SystemExit, "purpose: debug"):
                self.run_batch(d, project=example, **kw)

    def test_the_flags(self):
        ap = _search_run().parser()
        base = ["--records", "g0.jsonl", "--scenario", "s.xosc", "--world", "w.json",
                "--out", "out"]
        a = ap.parse_args(base + ["--project", str(DEBUG)])
        self.assertEqual((a.project, a.pose_source, a.walker_source),
                         (str(DEBUG), "sensors", "lidar"))
        a = ap.parse_args(base + ["--walker-source", "truth_debug"])
        self.assertEqual(a.walker_source, "truth_debug")
        a = ap.parse_args(base + ["--project", str(DEBUG), "--pose-source", "truth_debug"])
        self.assertEqual(a.pose_source, "truth_debug")


if __name__ == "__main__":
    unittest.main()
