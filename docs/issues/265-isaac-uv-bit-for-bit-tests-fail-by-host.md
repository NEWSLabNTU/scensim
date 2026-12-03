# 265: Isaac world's uv bit-for-bit tests fail by host

**Status:** fixed on the scensim_isaac_world branch `issue-265` (a5d517c5; 139, 2026-12-03), in
stack 11. **Severity:** medium. Three tests passed or failed by CPU and BLAS kernel, not by code;
the PR lane quarantines them until this lands. **Found:** 2026-12-03, by 118, on GitHub's
hosted runners (the PR lane, `ci-pr-lane`).

## What happened

scensim_isaac_world's `test_issue_128.Exact.test_tiles_along_and_off_the_road_are_unchanged`,
`test_issue_142.Blocks.test_a_hairpin_and_its_ties` and
`test_issue_142.Blocks.test_tiles_are_the_per_tile_culls_bit_for_bit` compare `Corridor.uv`'s
two paths, the per-segment loop `_uv` and the block path `_uv_block` (issue 142), bit for bit.
On GitHub's hosted CPUs they differed by 1 ulp, 457 of 6724 elements (up to 6633 of 103041),
failing 3 runs in 4.

## Cause

The two paths projected a point onto a segment with different arithmetic: the loop as
`rel @ dir`, a BLAS call, the block path as two products and a sum. An OpenBLAS kernel with fused
multiply-add (FMA) rounds the first once, the second twice. Measured on newslab-server139 (Ryzen
9 9950X), before the fix:

| numpy, BLAS | the three tests, exact |
|---|---|
| 1.21.5 (apt), OpenBLAS default kernel | fail |
| 1.21.5 (apt), `OPENBLAS_CORETYPE=Prescott` (no FMA) | pass |
| 2.3.1 (Isaac 6.2's venv), tolerance removed | fail: 457 of 6724, 541 and 6633 of 103041 |

The gate passed on 139 only because its Isaac lane runs these tests under numpy 2, where
`same_uv` allowed u 1e-6 m and v 1e-3 m (issue 145's numpy note). That tolerance had the same
cause: the GitHub counts and the numpy 2.3.1 counts are the same.

## Fix (scensim_isaac_world `issue-265`)

- a98eb43, red: `test_issue_265` forces an FMA's rounding (the products summed in extended
  precision, rounded once) into the shared projection and requires the two paths to agree bit for
  bit. With the shared function in the block path only, 19 of 6724 elements differed.
- c7e93b3: `road_detail.along(rel, d)`, two products and one sum element by element, used by both
  `_uv` and `_uv_block`. They now round alike on any CPU, BLAS and numpy.
- a5d517c5: the numpy 2 tolerance in the `same_uv` of tests 128 and 142 removed; they are exact
  on every numpy.

Results on 139: the siw suite passes (575 tests, 48 skipped) under apt numpy 1.21. Tests 128,
142 and 265 pass under Isaac's numpy 2.3.1. `Cost`'s culled-to-full CPU ratio is about 0.025
under both (bar 0.25). The pre-fix loop's threaded `@` had spent 27 s of CPU for 0.9 s of wall
time; it is now 0.35 s.

## After landing

siw main fast-forwards to a5d517c5 with the pin. 118 drops the three tests from the PR lane's
quarantine (`.github/quarantine.txt` on `ci-pr-lane`).
