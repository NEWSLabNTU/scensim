# 212: a resumed training run replays its first run's start sequence from iteration 0

**Status:** open, unowned (filed by 139; number from 133, 2026-11-29). The fix comes after 133's
OK. **Severity:** medium. A resumed run is not the unbroken run it stands in for: it trains a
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
