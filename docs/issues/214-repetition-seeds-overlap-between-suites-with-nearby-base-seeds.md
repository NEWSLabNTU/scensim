# 214: scensim run's repetition seeds (seed + k) overlap between suites with nearby base seeds

> **On GitHub:** [#48](https://github.com/NEWSLabNTU/scensim/issues/48) since the cutover (2026-12-03). This file is history (doc-214); findings go there as comments.

**Status:** open, unowned (filed by 139; number from 133, 2026-11-29). No fix yet: the fix
changes existing records' run seeds, which is the user's call. **Severity:** low today (no study
found affected), medium as a trap.

## The mechanism

A suite's (or a scenario's) runs get their seed from the base `seed` and the repetition index:
run k gets `seed + k` (`scensim/run.py`, `_seed`; `run --seeds A-B` gives seeds A to B, one run
each; `docs/reference/project-file.md`). So a suite seeded S with R repetitions runs seeds S to
S + R - 1, and a suite seeded S + d runs S + d to S + d + R - 1: for d < R the two share R - d
seeds. Each seed drives everything a run draws from it (the scenario's stochastic draws, the
pilots' and the vehicle side's noise, `{seed}` and `SCENSIM_RUN_SEED`), so runs with the same
seed, scenario and parameters are the same draw. It is the same pattern as the start pool's
chunks (issue 213), one level up.

Replay by seed is not affected either way: a run is named by its seed and replays from it, and
any fix keeps that (a run records the seed it used).

## The risk

Two suites read as independent samples share runs. Suites seeded 1000 (5 repetitions) and 1001
run 1000 to 1004 and 1001 to 1005: four of five runs are the same draws, and a pooled pass rate
counts them twice, or a comparison of the two finds them alike for that reason.

## Our own studies (checked 2026-11-29, in this repository)

The suites that set a base seed or repetitions: `c2b` (seed 0, 2), `s5` (seed 0, 2),
`k12_commanded/suites/lockstep` (seed 1, 3), `k12_commanded_free/suites/free` (seed 1, 1),
`k13_platoon/suites/lockstep` (seed 1, 1), `scensim_examples/.../cut_in_seeds` (seed 1000, 5);
with no seed (runs unseeded): `gap` (2), `demo/i6_centerpoint` (3), `roboracer/protocol` (5).
The searches (`k11c`, `k11d`, `k11e` seed 11, `k13v` seed 13) seed the sampler, not
repetitions. The `--seeds` ranges in the docs: 088's `town01_pedestrian --seeds 1-8` (twice, A
against B) and issue 126's `--seeds 1-3`.

None compares or pools suites whose base seeds differ by less than the repetition count:
- the shared seeds there are deliberate pairs, the same seeds on purpose: K12's lockstep against
  free (both seed 1), 088's two runs of seeds 1 to 8 (serial against parallel);
- `c2b` and `s5` share seeds 0 and 1, but are different projects and scenarios; no doc here
  pools or compares them.

This checks the repository's suites and docs only, not records outside it.

## The fix, not built

Seed run k from numpy's SeedSequence([seed, k]) (as 213's start pool, version 2), so no two
(base seed, k) pairs share a draw. The cost: every existing record's run seeds change, so an old
record replays only if runs record a seeding version (version 1: seed + k) and replay honours
it. A suite's paired design (the same seeds on purpose) keeps working, since both sides still
name the same base seed. That trade is the user's call.
