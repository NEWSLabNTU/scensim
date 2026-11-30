# 217: W10's friction search misses p1's valley and calls the wrong rear constrained

**Status:** fixed in code and tests, its judge on p1 to come (241, 2026-11-30; number from 133). **Severity:** medium: a
twin fitted to a car's logs reports a rear friction 93 % off as identified.
**Found:** 2026-11-30, 241, the W10 re-judge with W11's estimator (roadmap 091, "W10
re-judged with the W11 estimator" and "W10: p1's frictions at the truth").

## What is wrong

`refine_twin.search()` evaluates the fit, a 4-point log grid per friction over
`fit.FRICTION_SPAN` (0.3 to 1.6), and runs Nelder-Mead from the grid's best (issue 215's
fix). On main 881d4058's p1 the pass ended at front 0.7019, rear 2.294 (truth 0.6796,
1.1913), cost 2.0065, and the +/-10 % probe called both frictions constrained, so
check_recovery marked the rear a miss where 215's run had reported it n/a.

## The evidence

- The truth's frictions with the stage's other values cost 0.145, under the pass's best by a
  factor of 14 (NAS home `2026-11-30 W10 re-judge with the W11 estimator (241)`,
  `truth_p1_point.log`). The cost has its minimum near the truth; the search does not reach it.
- 215's and the re-judge's p1 grids: the best cell is (0.916, 1.6) at 16.3; the cells around
  the truth, front 0.524 and 0.916 by rear 0.916 and 1.6, cost 168 to 298 on three sides. The
  deep basin lies between cells and is not a grid minimum, so no start from the grid reaches
  it; from (0.916, 1.6) Nelder-Mead climbs the rear.
- The probe tests a local minimum only: at 2.294 the cost rises on both sides (2.2516 and
  2.1124), so it certifies the shallow basin.

## The fix (133 accepted the design, 2026-11-30)

- The grid's span stays `fit.FRICTION_SPAN`, W23's prior; nothing of any draw's truth enters
  the grid or the starts. Only the count changes: 6 log-spaced points per axis (0.3, 0.419,
  0.587, 0.820, 1.146, 1.6; a step of x 1.40 against x 1.75).
- Nelder-Mead from every grid cell that is a local minimum of the grid (lower than its grid
  neighbours along each axis) and within 10 times the best cell's cost, at most 3 starts, each
  with its own `--max-evals`.
- The starts' ends within 5 % in every refined parameter are one basin. A parameter is
  identified only if one basin is best by a margin (every other basin costs 1.5 times the best
  or more), or the basins under that margin agree on it within 5 %. Otherwise it is reported
  not identified, with every basin, whatever the probe says.
- The first start is the grid's best cell: its end is what the finer grid alone, one start,
  gives from the same evaluations, so the grid's effect and the extra starts' are told apart.
- Cost: 1 + 36 + up to 3 x 20 evaluations, plus the probe's 4, against 215's 1 + 16 + 30 + 4.

**Tests first** (`scenarios/projects/roboracer/test/test_w10.py`, failing before the fix): a
cost shaped as p1's, a narrow deep basin at the truth point's 0.15 and a shallower one up the
rear at 2.0: the coarse grid with one start ends in the shallow basin; the finer grid with
several starts ends in the deep one and reports both. Two basins of about the same depth
identify neither friction; basins that agree on one friction identify it; ends within 5 %
merge; the grid depends on the span and the count only.
