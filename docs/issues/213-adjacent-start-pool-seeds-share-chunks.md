# 213: adjacent start-pool seeds share chunks (pool_seed + k)

**Status:** fixed in code and tests 2026-11-29 (241; 139 reviewed): chunk k is drawn with
`SeedSequence([pool_seed, k])`, `pool_seeding` 2 ("The fix, as built" below). Filed by 241;
number from 133. **Severity:** high for any comparison across
seeds. Runs meant to be independent trained on mostly the same starts, shifted by a chunk.
**Found:** 2026-11-29, 241, planning issue 212's fix.

## What is wrong

`StartPool.refill` (`scensim_batch/start_pool.py`) draws chunk k of a run's pool with
`sampler.draw(n=chunk, seed=pool_seed + k)`. So chunk k + 1 of seed s is chunk k of seed s + 1,
record for record. A run with seed s and one with seed t > s share every chunk k >= t - s of
seed s, as far as both runs drew. The pool's seed is the run's (`cfg.seed`, the trainer's seed)
unless `env.pool_seed` names another.

## The evidence

`overlap213.py` reads every `starts.jsonl` under NAS `autoveh/logs/094-p1` to `094-p4` (38
files), and compares the record hashes of each pair of runs of different seeds on the same
distribution file. Outputs: NAS `home/2026-11-29 issue 213 start-pool seed overlap (241)/`
(SHA256SUMS; `overlap213_p4.out` is the reading below; `overlap213.out`, the first pass, stopped
on a row without a record).

**Batch T's fixed-LR first runs** (094-p4 `118-ecu-A-kl/fixed-lr3e-4`, the lead-brake
distribution, chunk 10000). The share of row a's distinct records also in column b's run:

| seed (records) | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| 1 (62894) | - | 0.841 | 0.682 | 0.523 | 0.364 |
| 2 (66434) | 0.796 | - | 0.849 | 0.519 | 0.526 |
| 3 (65382) | 0.656 | 0.863 | - | 0.527 | 0.535 |
| 4 (34484) | 0.954 | 1.000 | 1.000 | - | 0.710 |
| 5 (34962) | 0.655 | 1.000 | 1.000 | 0.700 | - |

Seeds 4 and 5 share 24484 records, about 70 % of each: seed 4's chunks 1, 2 and 3 are seed 5's
chunks 0, 1 and 2 (10000, 10000 and 4484). Every one of seed 4's and seed 5's records is in
seed 2's run and in seed 3's.

**Every lead-brake campaign is one stream.** The same holds across campaigns on that
distribution, at the same offsets:
- 241's engine-A seeds 3, 4 and 5 (`ours-241/seeds`): 3 and 4 share 54862 records (0.85 of
  each), 3 and 5 44862 (0.69), 4 and 5 54299 (0.83 to 0.84).
- Against 118's runs: 241's seed 3 holds every record of 118's seeds 4 and 5 and of their
  resumes (1.000); 118's diagnostic seed 2 (51896 records) lies wholly in 118's seed 1 run
  (1.000), and 0.81 of it in each seed 3 run.
- The resumes (issue 212) add nothing new: each resume's records are all in a first run of
  another seed.

**The drift runs** (094-p3, `mushr_drift_dist.xosc`) all ran seed 1, so their blocks share
records by design (the A/B pairs); no pair of different seeds is there to compare.

## What it affects

- Every comparison across seeds in 094 P4 (batch T's C1 to C3 over seeds 1 to 5, the
  engine-A rows): the seeds vary the policy's initialisation and the action noise, but their
  starts are largely one shared set at shifted offsets. A spread across seeds understates how
  much a result depends on the starts.
- Issue 212's control ("seed 4's and seed 5's first runs share 0 of their first 300") holds for
  chunk 0 only.
- Any study that draws pools with nearby seeds the same way.

## The fix, not built (133's decision)

- Chunk k's seed from `numpy.random.SeedSequence([pool_seed, k])` (one 63-bit integer), not the
  sum, so no two (seed, chunk) pairs share a stream.
- The run header in `starts.jsonl` records `"pool_seeding": 2`. A pool asked to continue or
  replay a run whose header names another version (or none, version 1) is refused by name.
- Tests first: pools of seeds 4 and 5 share no record over 4 chunks (today they share 3
  chunks); a pool's chunks are still reproducible from (seed, k); an unknown `pool_seeding` is
  refused.
- Then issue 212's option 1 on top.

## The fix, as built

- `start_pool.chunk_seed(seed, k, seeding)`: version 2, a 63-bit integer from
  `SeedSequence([seed, k]).generate_state(2, uint32)` (the sampler takes any integer >= 0);
  version 1, seed + k, still drawn for an old run's records (`StartPool(seeding=1)`).
- `StartPool(seeding=)` refuses any other version by name, a non-integer too; `stats()` and
  the starts log's header (`start_pool.run_header`, which the env writes) name it.
- The env passes the start pool's `pool_seeding` (default 2); the lead-brake task's
  `env.pool_seeding`.
- Tests (`test_start_pool.py`): pools of seeds 4 and 5 share no record over 4 chunks (before,
  3 whole chunks); each chunk is drawn with `chunk_seed(seed, k)`, reproducibly; version 1
  draws the old stream; an unknown or non-integer version is refused; the header names it.
