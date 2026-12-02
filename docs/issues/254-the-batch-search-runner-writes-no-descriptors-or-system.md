# 254: the batch search runner writes no descriptors or system

**Status:** fixed 2026-12-03 (241, number from 133): `search_run.py` writes both. **Severity:** high for step 8: it blocks
the testing framework's task 6. Explore fills its archive from each outcome's descriptors, and
the batch's outcomes have none, so a batch explore's archive stays empty. **Found:**
2026-12-03, by 241, writing task 6's predictions (NAS, sha256 135ec191..., P1).

## What is seen

`src/scensim_batch/scripts/search_run.py` (main 0179391c) writes each slot's outcome as
`{score, failed, contact, error, run, closest, ...}` (scensim_batch.score). Explore
(`scensim_sampler.explore.next_step`) reads, per outcome:

- `descriptors`: a behaviour descriptor's value by its name; a run missing one is not inserted
  in a bin (the archive's `outside`), and the step lists it under `missing_descriptors`;
- `system`: the archive's system under test (task 1: one system per archive; a run of another
  is refused by the key that differs). Without it every run has `{}`.

So a batch explore with a behaviour descriptor (task 6: `brake_onset_delay`) puts every run
outside, holds no elite, and fails task 6's acceptance at its first clause. The seats executor
(`scensim search run`, task 4) writes both.

## Fix

1. Tests first, on the batch's own small case (cs1_walker_gap_acceptance on the straight world,
   as test_score's runner tests): with `--truth`, each outcome carries the requested
   descriptors, each behaviour value equal to `scensim.search_seats.behaviour` on that slot's
   exported truth (one definition for batch and seats), a parameter from the record; a
   behaviour descriptor without `--truth` is refused; every outcome carries the same `system`.
2. `search_run.py --descriptor KIND:SOURCE` (repeatable) and, for records in an explore's cell,
   the explore spec's descriptors by its names (`search_seats.descriptors_for`, as the seats
   executor). Behaviour values come from the truth export through `search_seats`, so the batch
   needs `--truth` for them.
3. `system`: the surrogate as a claim's keys name a system (`claim.SYSTEM_KEYS`): the pilot
   (aeb_ttc on the point mass, its threshold and deceleration), no car spec, the world export's
   sha256, the simulator (`scensim_batch`) and the checkout's commit.
