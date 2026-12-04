"""Issue 212: a resumed training run continues its first run's draws (option 1, 133's decision).

- The start pool continues at a row: a pool built with start_row=M gives the records an
  unbroken pool gives from row M, and not those a same-seed restart draws from row 0 (today's
  bug, 139's form of the test), drawing no chunk before M's.
- resume_state captures the pool's place and the RNG states (python, numpy, torch) beside a
  checkpoint and restores the RNGs, so their next draws are an unbroken run's.
- train_leadbrake.py's argument handling turns `--checkpoint model_N.pt` into the pool's
  overrides from the side file, and refuses a checkpoint without one by name.
- The runner hooks (save writes the side file, load restores the RNGs) on a stand-in runner.

No option restores the env's state: every env starts a fresh episode at a resume, so a resume
continues the draws, not the run (issue 212)."""
import json
import random
import sys
import tempfile
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
REPO = HERE.parents[2]
# the MuSHR drift project's files the tests read (#131: the project left for its own repository)
DRIFT = HERE / "data" / "mushr_drift" / "scenarios" / "mushr_drift_dist.xosc"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}

from scensim_batch import resume_state as RS  # noqa: E402 (stdlib only at import)

try:
    import numpy as np
    import torch
    from scensim_batch import start_pool as SP
    from test_core import StraightWorld
except ImportError:      # no torch
    torch = None


def ids(pool, rows):
    return [pool.record(r)["id"] for r in rows]


@unittest.skipIf(torch is None, "no torch")
class PoolContinuesTest(unittest.TestCase):
    def pool(self, **kw):
        return SP.StartPool(DRIFT, StraightWorld(), seed=kw.pop("seed", 4), chunk=20,
                            catalogs=CATALOGS, background=False, **kw)

    def unbroken(self, upto):
        p = self.pool()
        rows = []
        while len(rows) < upto:
            rows += p.take(7)
        return p, rows

    def test_a_pool_started_at_a_row_gives_the_unbroken_pools_records_from_it(self):
        for start in (33, 40):                           # mid-chunk, and on a chunk's edge
            a, _ = self.unbroken(start + 30)
            b = self.pool(start_row=start)
            rows = b.take(25)
            self.assertEqual(rows, list(range(start, start + 25)))
            self.assertEqual(ids(b, rows), ids(a, rows))
            self.assertEqual(b.record(rows[0])["pool_chunk"], start // 20)
            self.assertEqual(min(r["pool_chunk"] for r in b.records), start // 20)

    def test_a_resumed_pools_first_records_are_not_a_same_seed_restarts(self):
        """Today's bug: a resume with the same seed drew rows 0.. again."""
        restart = self.pool()
        resumed = self.pool(start_row=33)
        self.assertFalse(set(ids(restart, restart.take(25))) & set(ids(resumed, resumed.take(25))))

    def test_the_init_of_a_continued_pool_is_its_records(self):
        b = self.pool(start_row=33)
        rows = b.take(3)
        x, y, _, _ = b.init(rows)
        for i, r in enumerate(rows):
            self.assertAlmostEqual(x[i].item(), b.record(r)["values"]["start_x"], places=12)
            self.assertAlmostEqual(y[i].item(), b.record(r)["values"]["start_y"], places=12)

    def test_a_negative_start_row_is_refused(self):
        with self.assertRaises(SP.PoolError):
            self.pool(start_row=-1)


@unittest.skipIf(torch is None, "no torch")
class RngTest(unittest.TestCase):
    def test_restored_rngs_draw_what_an_unbroken_run_draws_next(self):
        random.seed(1), np.random.seed(1), torch.manual_seed(1)
        random.random(), np.random.random(), torch.rand(3)
        state = json.loads(json.dumps(RS.capture_rng()))            # through JSON, as saved
        want = (random.random(), np.random.random(), torch.rand(3).tolist())
        random.seed(99), np.random.seed(99), torch.manual_seed(99)    # a resume re-seeds
        RS.restore_rng(state)
        self.assertEqual((random.random(), np.random.random(), torch.rand(3).tolist()), want)


class FakePool:
    seed, seeding, chunk, next = 4, 2, 20, 57


@unittest.skipIf(torch is None, "no torch")
class SideFileTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.ckpt = self.tmp / "model_800.pt"
        self.ckpt.write_bytes(b"x")

    def test_the_side_file_is_beside_its_checkpoint(self):
        self.assertEqual(RS.side_path(self.ckpt), self.tmp / "model_800.scensim.json")

    def test_a_side_file_holds_the_pools_place_and_the_rngs(self):
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        doc = json.loads(RS.side_path(self.ckpt).read_text())
        self.assertEqual(doc["version"], RS.VERSION)
        self.assertEqual(doc["pool"], {"seed": 4, "pool_seeding": 2, "chunk": 20, "next": 57})
        self.assertEqual(doc["iteration"], 800)
        self.assertEqual(set(doc["rng"]), {"python", "numpy", "torch", "cuda"})

    def test_a_resume_continues_the_pool_from_the_side_file(self):
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        argv, env = RS.resume_args(["--task", "T", "--checkpoint", str(self.ckpt), "--seed", "4"])
        self.assertEqual(argv[:6], ["--task", "T", "--checkpoint", str(self.ckpt), "--seed", "4"])
        self.assertEqual(argv[6:], ["env.pool_start_row=57", "env.pool_seed=4",
                                    "env.pool_seeding=2", f"env.resumed_from={self.ckpt}"])
        self.assertEqual(env, {"SCENSIM_RESUME_STATE": str(RS.side_path(self.ckpt))})

    def test_the_equals_form_of_checkpoint_is_read_too(self):
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        argv, _ = RS.resume_args([f"--checkpoint={self.ckpt}"])
        self.assertIn("env.pool_start_row=57", argv)

    def test_no_checkpoint_changes_nothing(self):
        self.assertEqual(RS.resume_args(["--task", "T"]), (["--task", "T"], {}))

    def test_a_checkpoint_without_a_side_file_is_refused_by_name(self):
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.ckpt)])
        msg = str(e.exception)
        self.assertIn("model_800.scensim.json", msg)
        self.assertIn("issue 212", msg)
        self.assertIn("env.pool_start_row=", msg)

    def test_a_start_row_given_by_hand_resumes_without_a_side_file(self):
        argv, env = RS.resume_args(["--checkpoint", str(self.ckpt), "env.pool_start_row=12",
                                    "env.pool_seeding=1"])
        self.assertEqual(argv, ["--checkpoint", str(self.ckpt), "env.pool_start_row=12",
                                "env.pool_seeding=1", f"env.resumed_from={self.ckpt}"])
        self.assertEqual(env, {})

    def test_a_start_row_by_hand_must_name_its_runs_pool_seeding(self):
        """139: a run before issue 213 drew version 1; resumed by new code without saying so
        it would draw version 2 from the resume on."""
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.ckpt), "env.pool_start_row=12"])
        msg = str(e.exception)
        self.assertIn("env.pool_seeding=", msg)
        self.assertIn("issue 213", msg)

    def test_a_checkpoint_not_a_model_file_is_refused(self):
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.tmp)])
        self.assertIn("model_<N>.pt", str(e.exception))

    def test_a_pool_seed_other_than_the_side_files_is_refused(self):
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.ckpt), "env.pool_seed=5"])
        self.assertIn("env.pool_seed=5", str(e.exception))

    def test_a_non_integer_override_is_refused_by_name(self):
        """139's nit: not int()'s bare ValueError."""
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.ckpt), "env.pool_seed=abc"])
        self.assertIn("env.pool_seed=abc", str(e.exception))

    def test_an_unknown_side_file_version_is_refused(self):
        RS.write_side(self.ckpt, FakePool(), iteration=800)
        p = RS.side_path(self.ckpt)
        doc = json.loads(p.read_text())
        doc["version"] = 99
        p.write_text(json.dumps(doc))
        with self.assertRaises(RS.ResumeError) as e:
            RS.resume_args(["--checkpoint", str(self.ckpt)])
        self.assertIn("version 99", str(e.exception))


class DriftResumeTest(unittest.TestCase):
    """train_drift.py trains with WheeledLab's train_rl.py, which resumes through
    train.load_run; 212's fix does not cover it, so it refuses a resume by name (133)."""

    def test_a_drift_resume_is_refused_by_name(self):
        for arg in ("train.load_run=2026-11-22_10-00-00", "train.load_run_checkpoint=500"):
            with self.assertRaises(RS.ResumeError) as e:
                RS.refuse_drift_resume(["-r", "SCENSIM_DRIFT_CONFIG", arg])
            self.assertIn("issue 212", str(e.exception))
            self.assertIn("not handled for drift yet", str(e.exception))

    def test_a_drift_run_without_a_resume_passes(self):
        RS.refuse_drift_resume(["-r", "SCENSIM_DRIFT_CONFIG", "train.load_run=null",
                                "train.log.no_wandb=True"])

    def test_train_drift_refuses_before_kit(self):
        text = (HERE.parent / "scripts" / "train_drift.py").read_text()
        i = text.index("refuse_drift_resume(")
        self.assertLess(i, text.index("app_exit.run("))


@unittest.skipIf(torch is None, "no torch")
class RunnerHooksTest(unittest.TestCase):
    """The hooks on a stand-in of rsl_rl 5.5's OnPolicyRunner (save(path, infos), load(path,
    ...) returning infos, current_learning_iteration, env.unwrapped)."""

    def runner_class(self):
        class Runner:
            def __init__(self, pool):
                self.env = types.SimpleNamespace(unwrapped=types.SimpleNamespace(pool=pool))
                self.current_learning_iteration = 0
                self.saved, self.loaded = [], []

            def save(self, path, infos=None):
                Path(path).write_bytes(b"model")
                self.saved.append(path)

            def load(self, path, load_cfg=None, strict=True, map_location=None):
                self.loaded.append(path)
                return None
        RS.patch_runner(Runner)
        return Runner

    def test_save_writes_the_side_file_and_load_restores_the_rngs(self):
        tmp = Path(tempfile.mkdtemp())
        Runner = self.runner_class()
        r = Runner(FakePool())
        r.current_learning_iteration = 12
        torch.manual_seed(3)
        torch.rand(2)
        r.save(str(tmp / "model_12.pt"))
        want = torch.rand(4).tolist()
        doc = json.loads((tmp / "model_12.scensim.json").read_text())
        self.assertEqual(doc["iteration"], 12)
        self.assertEqual(doc["pool"]["next"], 57)
        torch.manual_seed(77)                                        # the resume re-seeds
        r2 = Runner(FakePool())
        import os
        os.environ["SCENSIM_RESUME_STATE"] = str(tmp / "model_12.scensim.json")
        try:
            r2.load(str(tmp / "model_12.pt"))
        finally:
            del os.environ["SCENSIM_RESUME_STATE"]
        self.assertEqual(torch.rand(4).tolist(), want)

    def test_a_runner_without_a_pool_saves_as_before(self):
        tmp = Path(tempfile.mkdtemp())
        Runner = self.runner_class()
        r = Runner(None)
        r.save(str(tmp / "model_1.pt"))
        self.assertTrue((tmp / "model_1.pt").exists())
        self.assertFalse((tmp / "model_1.scensim.json").exists())

    def test_patching_twice_patches_once(self):
        Runner = self.runner_class()
        save = Runner.save
        RS.patch_runner(Runner)
        self.assertIs(Runner.save, save)


if __name__ == "__main__":
    unittest.main()
