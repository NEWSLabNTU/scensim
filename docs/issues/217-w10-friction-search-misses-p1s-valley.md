# 217: W10's friction search misses p1's valley and calls the wrong rear constrained

**Status:** fixed in code and tests, judged on p1 to p3; gate and landing to come (241,
2026-12-01; number from 133). **Severity:** medium: a twin fitted to a car's logs reports a
rear friction 93 % off as identified.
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

## The judge on p1 (241, 2026-11-30; predictions before the run)

p1 first; p2 and p3 only after p1 is scored (133). The re-judge's kit (roadmap 091, "W10
re-judged with the W11 estimator"; `rejudge.sh`) on this branch's tree, p1 only, the friction
pass as before (`--only M6,M6b --anchor 0`) with the new defaults (`--grid 6 --starts 3`) and
`--max-evals 20` per start, from the same `fit_p1_stiffness.yaml`, against the same real p1
logs; then the twin at the result over every manoeuvre, its 142 bands, and check_recovery.
newslab-server-241, GPU 1, nice 10, the 4 GB watch. The install is built at this branch.

*Predictions* (each judged as written; the friction tolerance is 5 %, the truth 0.6796 and
1.1913, the truth point's cost 0.145):
- Q1. Some start ends within 5 % of the truth in both frictions, at a cost under 0.5.
- Q2. That is the best basin, and every other basin costs 1.5 times it or more: both frictions
  identified, and check_recovery has them recovered within 5 %.
- Q3. The first start (the 6-point grid's best cell, one start) ends in that basin by itself:
  on p1 the finer grid alone is enough, and the extra starts only name the other basins.
- Q4. The pass takes at most 1 + 36 + 3 x 20 + 4 = 101 evaluations (215's: 51; the re-judge's
  p1: 51).
- Q5. The twin at the result passes 136 or more of the 142 bands (the re-judge's p1: 131).

*What follows* (fixed before the run): Q1 and Q2 hold: ask 133 to run p2 and p3 the same way,
then the gate. Q1 or Q2 fails: stop, report, and the fix is not landed as it stands. Q3 and
Q5 decide nothing alone; Q4 failing (more evaluations) is a bug in the budget, fixed before p2.

*The result* (241, 2026-11-30, 16:51 to 19:53 CST; NAS home `2026-11-30 issue 217 judge p1
(241)`, SHA256SUMS). The tree e861a8c2 with its gate tree's install (gate ok, 16:51:37),
read-only; no retries, no time-outs. One start: no other grid local minimum lay within 10
times the best cell. From the 6-point grid's best cell (0.819, 1.6) at 6.82, Nelder-Mead went
to front 0.6878 and rear 1.218 at 0.190 in 20 evaluations; one basin; the probe constrains
both (front 5.158 and 2.897 at -/+10 %, rear 3.531 and 0.661).

| | front friction | rear friction | best cost | evaluations | bands of 142 |
|---|---|---|---|---|---|
| this fix | 0.6878, +1.2 %, ok | 1.218, +2.3 %, ok | 0.190 | 61 | 140 |
| the re-judge (4-point grid) | 0.7019, +3.3 %, ok | 2.294, +93 %, miss | 2.007 | 51 | 131 |

15 of 15 recovered within tolerance. The two bands out are M1's `speed_trace_rms` at 2 and 4
m/s, which the friction pass does not touch.

Judged as written:
- Q1 holds: the start ends within 1.2 % and 2.3 % of the truth, at 0.190 (under 0.5).
- Q2 holds: it is the only basin, both frictions identified, both recovered within 5 %. The
  basin rule's margin was not exercised on p1: one start, one basin.
- Q3 holds: the first start alone, from the 6-point grid's best cell, reaches the basin. On p1
  the finer grid did the work; the extra starts did not run.
- Q4 holds: 61 evaluations (1 + 36 + 20 + 4), against the re-judge's 51.
- Q5 holds: 140 of 142.

By the rule above: ask 133 to run p2 and p3 the same way, then the gate.

## The judge on p2 and p3 (241, 2026-11-30; predictions before the runs)

133 accepted p1 as scored, with its caveat (the extra starts and the basin margin were not
exercised). p2 and p3 run the same way, one after the other: the same tree and install, the
same flags, from each draw's own `fit_<p>_stiffness.yaml` against the same real logs (p2 from
118's separating run, p3 from E5). The re-judge (4-point grid, one start) is the reference:
p2 front 0.9523 and rear 0.9933 (truth 0.95, 1.0), 14 of 15 recovered (the latency, -10 ms,
from its stage), 133 bands; p3 front 0.8371 (+4.4 %) and rear 0.9337 (truth 0.8022, 0.9066),
14 of 15 (the mass, -3.5 %, from its stage), 132 bands.

*Predictions* (each judged as written, per draw):
- R1. Both frictions recovered within 5 % of the truth, and both identified.
- R2. No regression against the re-judge: recovered within tolerance at least 14 of 15, and
  bands at least 133 for p2 and 132 for p3.
- R3. At most 101 evaluations each.
- Unknown, reported as it falls: whether more than one start runs, and so whether the basin
  margin decides anything. If neither draw runs a second start, these code paths rest on the
  synthetic tests alone, and this doc says so.

p3's front sat at +4.4 % in the re-judge, near the 5 % edge, and the friction pass there makes
up for the stage's mass (issue 215); R1 can fail on p3 for that reason alone.

*What follows* (fixed before the runs): R1 and R2 hold on both: rebase, gate, ask 133 to land.
R2 fails on either (a regression on a draw the old search handled): the landing is blocked,
and the cause is reported. R1 fails on p3's front alone with R2 holding (the re-judge's own
compensation, not this fix): reported, and 133 decides. R3 failing is a budget bug, fixed
first.

*The results* (241, 2026-11-30 19:55 to 12-01 01:08 CST; NAS home `2026-12-01 issue 217 judge
p2 p3 (241)`, SHA256SUMS). The same tree and install; no retries, no time-outs. Three starts
ran on each draw.

| | front | rear | best cost (re-judge) | recovered (re-judge) | bands (re-judge) | evals |
|---|---|---|---|---|---|---|
| p2 | 0.9504, +0.05 % | 0.9836, -1.6 % | 1.897 (1.126) | 14 of 15 (14) | 134 (133) | 101 |
| p3 | 0.8365, n/a | 0.9271, +2.3 % | 2.330 (0.362) | 13 of 14, 1 n/a (14 of 15) | 129 (132) | 101 |

p2's starts ended at 1.897, 39.78 and 86.80; p3's at 2.330, 30.39 and 102.45. On p3 the probe
found the front at -10 % costing 1.030, under the reported best: start 0 had stopped at its 20
evaluations short of its minimum, so the front is not constrained and check_recovery marks it
n/a. The out-of-tolerance parameters from the stages are as in the re-judge (p2's latency, p3's
mass).

Judged as written:
- p2: R1 holds (both within 5 %, both identified); R2 holds (14 of 15, 134 bands); R3 holds
  (101).
- p3: R1 fails (the front not identified); R2 fails (13 of 14 recovered with 1 n/a, against
  14 of 15; 129 bands against 132): a regression on a draw the old search handled; R3 holds.
- The unknowns: a second and third start ran on both draws, and the margin named one basin
  each time (by 21 and 13 times).

So, by the rule fixed before the runs: the landing is blocked.

*Findings* (133, 2026-12-01; recorded, not re-scored):
- The basin margin's test is weak. On both draws starts 1 and 2 ended at their 20 evaluations,
  still descending; their "basins" are budget ends, not minima.
- The even split of the budget costs depth in the winning basin. Start 0 stopped at 1.897 on
  p2 and 2.330 on p3, against the re-judge's one start with 30 evaluations at 1.126 and 0.362.
  On p3 that left the front short of its minimum, which is the regression: the search reached
  the right basin and was stopped in it.

*Next* (to propose, with its own tests and predictions): give the remaining budget to the
leading start once the others are clearly worse (successive halving or similar), so the
winning basin is searched as deep as one start was before. The code under test is unchanged.

## Budget to the leader (241, 2026-12-01; the plan, fixed before any code)

133's go (2026-12-01), 217 open. The grid and the choice of starts stay as above. What changes
is how the Nelder-Mead budget is spent: in rounds, the leader taking the rest.

*Constants* (fixed here, before the tests; not tuned after any run):
- `FIRST_ROUND = 10`: every start runs Nelder-Mead for 10 evaluations.
- `DROP_RATIO = 3.0`: after the first round, a start whose best costs more than 3 times the
  leader's best is dropped.
- `NM_BUDGET = 70`: the Nelder-Mead evaluations for all starts together (`--max-evals`, now a
  total). With 3 starts the first round takes 30.
- `LEADER_MIN = 30`: the leader's depth, its evaluations over both rounds, is at least 30
  (the re-judge's one start). Each other survivor gets one more round of 10; the leader gets
  everything left. With 3 starts and none dropped that is 10 + 70 - 30 - 20 = 30; one start
  survives, 50; one start in all, 70.
- A second round continues from the start's best so far with a fresh simplex of step 0.05 in
  log space (a third of the first round's 0.15), since it resumes inside a basin.
- The total stays bounded: 1 + 36 + 70 + 4 = 111 evaluations (101 before).

The basins, the 1.5 x margin and the 5 % merge are unchanged; a dropped start's end is its
first-round best, reported as such (a budget end, not a minimum).

*Tests first*, synthetic, failing before the code:
- (a) a near-tie: two basins of about equal depth both survive the first round, both get a
  second, and neither friction is identified;
- (b) a clear leader: the others are dropped after their first round, and the leader runs to
  the end of the budget, at least LEADER_MIN deep;
- (c) the total of evaluations never exceeds 1 + grid + NM_BUDGET, whatever the starts;
- and the existing tests (the p1-shaped cost, the merge, the grid) pass unchanged.

*The judge* (p1, p2, p3; the same kit, tree and gate-tree install reuse, predictions here):

| | must not be worse than | front, rear truth |
|---|---|---|
| p1 | 15 of 15 recovered, 140 bands (this branch) | 0.6796, 1.1913 |
| p2 | 14 of 15 recovered, 134 bands (this branch) | 0.95, 1.0 |
| p3 | 14 of 15 recovered, 132 bands (the re-judge) | 0.8022, 0.9066 |

Per draw:
- S1. Both frictions within 5 % of the truth, identified by the basins and constrained by the
  probe (for p3's front above all).
- S2. No regression: recovered and bands at least the table's.
- S3. At most 111 evaluations; the leader at least 30 deep.
- S4 (reported, decides nothing alone). The best cost at most 5 % over the better of the
  re-judge's and this branch's: p1 0.200, p2 1.183, p3 0.380.

*What follows*: S1 to S3 hold on all three: the gate on the head, then ask 133 to land. S1 or
S2 fails on any draw: the landing stays blocked, reported with its cause. S3 failing is a
budget bug, fixed and re-run before scoring the rest.

*The tests moved* (stated in a79ec1f4, accepted by 133 before any draw ran): (b)'s synthetic
cost had its far basins beside the deep one, so the grid offered no second start; they now sit
at the grid's corners, with the stage fit far from every basin. And (b) asserted that the
leader uses all of the budget; Nelder-Mead may converge first, so it asserts the leader's
allowance (the rest of the budget, at least LEADER_MIN) and that it stays within it. No
constant and no part of the judge changed.

*The results* (241, 2026-12-01, 01:14 to 05:35 CST; NAS home `2026-12-01 issue 217 leader
budget judge (241)`, SHA256SUMS). The tree a79ec1f4 with gate-e861a8c2's install, read-only
(the tools run from the tree); no retries, no time-outs.

| | front | rear | best cost | recovered | bands | evals | rounds (allowed) |
|---|---|---|---|---|---|---|---|
| p1 | 0.6795, -0.01 % | 1.1927, +0.12 % | 0.108 | 15 of 15 | 140 | 81 | 40 (70), one start |
| p2 | 0.9571, +0.75 % | 0.9933, -0.67 % | 1.121 | 14 of 15 | 134 | 103 | 10 + 32 (10 + 40) |
| p3 | 0.8123, +1.26 % | 0.9321, +2.81 % | 0.088 | 14 of 15 | 140 | 111 | 10 + 40 (10 + 40) |

On p2 and p3 starts 1 and 2 were dropped after their first round (at 50.3 and 100.3 on p2,
72.4 and 121.7 on p3, against the leader's 10-evaluation best); the leader took the rest. Out
of tolerance from the stages, as before: p2's latency, p3's mass.

Judged as written:
- S1 holds on all three: both frictions within 5 %, identified, and constrained by the probe
  (p3's front 4.695 and 2.740 at -/+10 % around 0.088).
- S2 holds: p1 15 of 15 and 140 (at least 15 and 140), p2 14 of 15 and 134 (14, 134), p3 14
  of 15 and 140 (14, 132).
- S3 holds: 81, 103 and 111 evaluations (at most 111); the leader 40, 42 and 50 deep.
- S4 holds: 0.108, 1.121 and 0.088 (at most 0.200, 1.183 and 0.380). p3's regression is gone:
  0.088 against the even split's 2.330 and the re-judge's 0.362.

*What the draws did not exercise.* Dropping ran on p2 and p3; a second round for a surviving
non-leader never ran on a real draw (every other start was over 3 times the leader). That path
rests on test (d) alone. p1 ran one start, so on p1 the grid did the work, as before.

By the rule above: the gate on the head, then ask 133 to land.
