"""Issue 212, end to end (slow, opt-in): a real lead-brake training run, resumed, continues its
first run's draws. Isaac Lab's train.py through train_leadbrake.py, 16 envs on one GPU:

- U, unbroken: 30 iterations, long enough to take every row the resume takes (a reset of
  16 envs takes 16 rows at once; later resets few);
- F, the first run: 3 iterations, saving model_2.pt and model_2.scensim.json beside it;
- R, the resume: `--checkpoint F/.../model_2.pt`, 2 iterations.

R's starts log names the resume (its checkpoint, the side file's next row, the RNGs restored);
its rows are F's next rows on, each the record U has at that row; its first records are not F's
rows from 0 (today's bug). Records are compared by row, not by slot or time: every env starts a
fresh episode at a resume (the draws continue, not the run).

    SCENSIM_RESUME_E2E=1 FORK=<WheeledLab checkout> OV=<Isaac Lab overlay python> \\
    ISAACLAB=<Isaac Lab checkout> GPU=<n> python3 -m unittest test_resume_e2e

Skipped unless SCENSIM_RESUME_E2E=1 (minutes of a GPU; not part of the gate)."""
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
ON = os.environ.get("SCENSIM_RESUME_E2E") == "1"


def rows(path):
    header, by_row = None, {}
    for line in Path(path).read_text().splitlines():
        r = json.loads(line)
        if "run" in r and header is None:
            header = r["run"]
        elif "record" in r:
            by_row[r["row"]] = r["record"]
    return header, by_row


@unittest.skipUnless(ON, "SCENSIM_RESUME_E2E=1 runs it (a GPU for minutes)")
class ResumeEndToEndTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fork, cls.ov = os.environ["FORK"], os.environ["OV"]
        cls.isaaclab, cls.gpu = os.environ["ISAACLAB"], os.environ.get("GPU", "0")
        cls.tmp = Path(os.environ.get("SCENSIM_RESUME_E2E_DIR") or tempfile.mkdtemp())

    def train(self, name, iterations, *extra):
        d = self.tmp / name
        d.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ, OMNI_KIT_ACCEPT_EULA="YES", PYTHONNOUSERSITE="1",
                   CUDA_VISIBLE_DEVICES=self.gpu,
                   PYTHONPATH=":".join([f"{self.fork}/bench", f"{self.fork}/bench/p4_leadbrake",
                                        f"{REPO}/src/autoware_isaac_bridge/src/aib",
                                        f"{REPO}/src/sim_vehicle_ecu",
                                        f"{REPO}/src/sim_vehicle_spec",
                                        f"{REPO}/src/scensim_sampler",
                                        f"{REPO}/src/scensim_batch"]))
        env.pop("DISPLAY", None)
        cmd = [self.ov, str(REPO / "src/scensim_batch/scripts/train_leadbrake.py"),
               f"{self.isaaclab}/scripts/reinforcement_learning/train.py",
               "--kit_args=--/renderer/multiGpu/activeCudaGpus=0,",
               "--rl_library", "rsl_rl", "--task", "Scensim-LeadBrake-v0", "--num_envs", "16",
               "--max_iterations", str(iterations), "--seed", "1", *extra,
               "env.train_headway=stock", f"env.starts_log={d}/starts.jsonl"]
        with open(d / "train.log", "w") as log:
            rc = subprocess.run(cmd, cwd=d, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
        self.assertEqual(rc, 0, f"{name}: train exited {rc}; see {d}/train.log")
        return d

    def test_a_resume_continues_the_first_runs_draws(self):
        u = self.train("unbroken", 30)
        f = self.train("first", 3)
        ckpt = next(f.glob("logs/rsl_rl/*/*/model_2.pt"))
        side = json.loads(ckpt.with_name("model_2.scensim.json").read_text())
        r = self.train("resume", 2, "--checkpoint", str(ckpt))
        _, u_rows = rows(u / "starts.jsonl")
        _, f_rows = rows(f / "starts.jsonl")
        hdr, r_rows = rows(r / "starts.jsonl")
        nxt = side["pool"]["next"]
        self.assertEqual(hdr["resumed"]["from"], str(ckpt))
        self.assertEqual(hdr["resumed"]["start_row"], nxt)
        self.assertEqual(hdr["resumed"]["rng"], "restored")
        self.assertEqual(hdr["pool_seeding"], 2)
        self.assertEqual(min(r_rows), nxt)                       # no row before the saved next
        self.assertLessEqual(set(r_rows), set(u_rows), "the unbroken run is too short to compare")
        for row, rec in r_rows.items():
            self.assertEqual(rec, u_rows.get(row), f"row {row}")
        first = [r_rows[k] for k in sorted(r_rows)[:16]]
        self.assertFalse(set(first) & {f_rows[k] for k in range(16)})   # not a restart
        print(json.dumps({"next": nxt, "resume_rows": len(r_rows), "unbroken_rows": len(u_rows),
                          "first_rows": len(f_rows), "dir": str(self.tmp)}), file=sys.stderr)


if __name__ == "__main__":
    unittest.main()
