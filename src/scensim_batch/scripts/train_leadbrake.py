"""094 P4: Isaac Lab's own train.py on scensim's lead-brake task, as stock's run_p4.sh trains
P4-LeadBrake-v0 with it. It registers Scensim-LeadBrake-v0 (scensim_batch.tasks), whose PPO
settings are stock's (p4_leadbrake.agent, verbatim), then runs the script:

    python -m wheeledlab_bench.launch ... -- <this> <Isaac Lab>/scripts/reinforcement_learning/train.py \\
        --rl_library rsl_rl --task Scensim-LeadBrake-v0 --num_envs 1024 --max_iterations 1500 \\
        --seed 1 env.project_dir=<the lead-brake project> env.train_headway=stock \\
        env.starts_log=<jsonl>

The project settings are the env's hydra arguments: env.project_dir=<dir>, required (the
lead-brake project, 2026-scensim-testing-studies' scenarios/projects/leadbrake_rl, scensim
#134), env.train_headway=record|stock, env.starts_log=<jsonl>, env.pool_seed=<n>.

A resume (`--checkpoint .../model_N.pt`) continues its first run's draws (scensim issue 212):
the start pool from the first row the run had not taken, the RNG states restored, both from
the `model_N.scensim.json` saved beside the checkpoint (scensim_batch.resume_state); a
checkpoint without one is refused by name.

`--threads=N` (taken out before the script sees its arguments) caps the process's CPU threads:
OMP (torch's intra-op threads too), MKL, OpenBLAS and USD's, as train_drift.py's; torch is not
imported here, before Kit's app."""
import os
import runpy
import sys
from pathlib import Path

THREADS = None
for _a in list(sys.argv[1:]):
    if _a.startswith("--threads="):
        THREADS = int(_a.split("=", 1)[1])
        sys.argv.remove(_a)
if THREADS:
    for _k in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS",
               "PXR_WORK_THREAD_LIMIT"):
        os.environ[_k] = str(THREADS)

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aib import app_exit  # noqa: E402 (stdlib only: nothing before Kit's app)
__import__("scensim_batch.tasks")      # registers Scensim-LeadBrake-v0
if os.environ.get("PPO_LOG"):          # per-update KL, clip fraction, learning rate (094 P4)
    from scensim_batch import ppo_log  # noqa: E402 (stdlib only until a PPO is built)
    ppo_log.install(os.environ["PPO_LOG"])

from scensim_batch import resume_state  # noqa: E402 (stdlib only at import)
try:
    _args, _env = resume_state.resume_args(sys.argv[2:])
except resume_state.ResumeError as _e:
    print(f"problem: {_e}", file=sys.stderr)
    sys.exit(2)
os.environ.update(_env)
resume_state.install()                 # model_N.scensim.json beside every checkpoint (212)
sys.argv = sys.argv[:2] + _args

script, sys.argv = sys.argv[1], sys.argv[1:]
# Isaac Lab's train.py builds its app itself: an escaped exception ends with 1 without Kit's
# cleanup, rather than with Kit's 0 (scensim issue 118)
app_exit.guard()
app_exit.run(runpy.run_path, script, run_name="__main__")
