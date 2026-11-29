# 212: a resumed training run replays its first run's start sequence from iteration 0

**Status:** fixed in code and tests 2026-11-29 (241, option 1 after
[issue 213](213-adjacent-start-pool-seeds-share-chunks.md)'s fix; 139 reviewed): a resume
continues its first run's draws ("The fix, as built" below). Filed by 139; number from 133. **Severity:** medium. A resumed run is not the unbroken run it stands in for: it trains a
second time on the starts its policy has already seen, and nothing in its output says so.

## What happens

A P4 training run is resumed with Isaac Lab's `train.py --checkpoint <model_N.pt>` and the same
`--seed N` as the first run (scensim_batch's `train_leadbrake.py`; the batch-T resumes, 118,
2026-11-28). rsl_rl's checkpoint holds the actor and critic (with the observation normaliser),
the Adam state and the iteration, and `--resume_optimizer_state` defaults to restoring all of
them. It holds no RNG state and nothing of the start pool. Isaac Lab then re-seeds with the
same seed (`configure_seed(env_cfg.seed)`), every env starts a fresh episode, and the start pool
(`scensim_batch.start_pool`) draws its sequence again from the beginning.

## The evidence

The first 300 rows of each resume's `starts.jsonl` (each row an episode's slot, episode and the
sampled record's hash) against the first run's:

| resume | resumed at | first 300 rows identical to the first run's |
|---|---|---|
| fixed-LR 3e-4 seed 4 | model_800 | 300 |
| fixed-LR 3e-4 seed 5 | model_750 | 300 |
| KL diagnostic seed 2 | model_1150 | 300 |

The 300 rows are 300 distinct records, so they are draws, not a constant, and the repeat is the
seed's: a resume rebuilds its seed's chunk 0 and takes rows from row 0. Records: the batch-T
copies on the NAS (`094-p4/118-ecu-A-kl/{fixed-lr3e-4,diag-seed2,resume}/`).

That seed 4's and seed 5's first runs share none of their first 300 rows holds for chunk 0 only,
and does not mean their starts are independent. Each chunk k is drawn with seed pool_seed + k,
so chunk k + 1 of one seed is chunk k of the next, record for record: batch T's five fixed-LR
seeds share most of their starts at offsets of one chunk (seed 4's and seed 5's distinct records
all occur in seeds 2 and 3). That is [issue 213](213-adjacent-start-pool-seeds-share-chunks.md), filed by 241.

After each resume the median KL is 2 to 4 times its value over the 5 updates before, for 2
updates (seed 4: 0.035 and 0.033 against 0.007 to 0.015; seed 5: 0.058 and 0.053 against 0.007
to 0.015; the diagnostic shows none). That fits fresh episodes, not a reset optimizer, which
was not reset.

## What it affects

Batch T's resumed rows: fixed-LR seeds 4 and 5 and the KL diagnostic's seed 2. Every P4 row
labels them "resumed at model_N", and the verdict names this issue beside each and reads C1 to
C3 with and without seeds 4 and 5. Any earlier resume made the same way repeats its first run's
starts too (engine A seed 3, resumed at model_1050).

## The fix, not built

Either:
- save and restore the RNG state (torch, numpy, Python) and the start pool's position in the
  checkpoint, so a resume continues the first run's draws where they stopped; or
- seed a resume from (seed, iteration), so its draws are new and named, and record that seed in
  the run's output.

Whichever is chosen, the run's output says it was resumed, from which checkpoint, and how its
draws were seeded, and a test resumes a short run and checks its first starts against the first
run's.

## The fix, as built (option 1, 133's decision)

- **Beside every checkpoint** rsl_rl saves, `model_N.scensim.json`
  (`scensim_batch.resume_state`, hooks on `OnPolicyRunner.save` and `load`): the pool's seed,
  `pool_seeding`, chunk and next row (the first row not taken), and python's, numpy's and
  torch's RNG states (CPU and every CUDA device; warp's is re-seeded, not saved).
- **A resume** (`train_leadbrake.py ... --checkpoint .../model_N.pt`) reads it before Kit
  starts and passes `env.pool_start_row`, `env.pool_seed`, `env.pool_seeding` and
  `env.resumed_from` to the task; the hooked load restores the RNG states. The pool
  (`StartPool(start_row=)`) begins at that row's chunk with the first run's row numbers and
  draws no chunk before it; the first reset takes the rows an unbroken run would have taken
  next.
- **Refused by name:** a checkpoint without a side file (unless `env.pool_start_row` and
  `env.pool_seeding` are given by hand: 1 for a run before issue 213, whose starts log has no
  `pool_seeding`), a path that is not a `model_<N>.pt`, an override that clashes with the side
  file or is not an integer, and a side file of another version.
- **The output says so:** the starts log's header gains `resumed` (the checkpoint, the start
  row, `rng`: `restored`, or `seeded` for a resume by hand), and the load prints the row and
  the side file.
- **It continues the draws, not the run.** No checkpoint holds the env's state, so at a resume
  every env starts a fresh episode and the rollout storage is empty (the 2-update KL bump
  above). And rsl_rl saves model_N after iteration N's update with `iter` N, and its `learn()`
  resumes at `range(N, ...)`: a resume from model_N runs iteration N's update a second time,
  so it makes one update more than an unbroken run, with no record repeated (139).
- **Drift is not covered:** `train_drift.py` trains with WheeledLab's `train_rl.py`, which
  resumes through `train.load_run`; a drift resume would replay its starts the same way, so
  `train_drift.py` refuses `train.load_run` and `train.load_run_checkpoint` by name ("not
  handled for drift yet", 133).
- **Tests:** `test_resume_state.py` (the pool continuing at a row, mid-chunk and on a chunk's
  edge, and not a same-seed restart's records; the RNG round-trip; the side file; the argument
  handling and its refusals; the runner hooks on an rsl_rl-shaped stand-in; drift's refusal),
  and `test_resume_e2e.py`, opt-in (`SCENSIM_RESUME_E2E=1`, a GPU for minutes): an unbroken run
  of 30 iterations, a first run of 3 and its resume from model_2, 16 envs, compared by row
  (passed 2026-11-29 on 241's GPU 1: the resume took rows 19 to 37, each the unbroken run's).
  It stays within one chunk (85 rows of 10000); a start across a chunk's edge is proved by the
  unit tests only.
