# 215: W10's friction refinement settles in a false valley from the stage's start

**Status:** fixed in code and tests (241, 2026-11-29; number from 133). **Severity:** medium: a
twin fitted to a car's logs misses its tyres' friction by 20 % or more and looks converged.
**Found:** 2026-11-29, 241, W12's probe A (roadmap 091, "W12: E5 and the separating run").

## What is wrong

`refine_twin.py` ran Nelder-Mead over the frictions from the stage fit's values. A friction
the logs do not identify starts at its lower bound (b7eb46b8). On main 826451f5's p1 the rear's
bound is 0.6532 against a truth of 1.1913 (issue 108's rescale moved it from 0.7381), and from
there the search settled where a low front made up for the low rear: front 0.535 (truth
0.6796, -21 %), rear 0.638, at cost 14.45 after 34 evaluations.

## The evidence

Probe A (NAS home `2026-11-29 W12 probe A twin at p1 truth (241)`): the twin at p1's sealed
truth against the same real logs costs 1.356, and every +/-10 % probe of either friction costs
more (front 7.28 and 3.61, rear 2.96 and 1.70). The twin agrees with its generator; the search
found a valley ten times deeper than the truth's.

## The fix

`refine_twin.search()` evaluates the fit, then a coarse grid (`--grid`, default 4 points per
axis, log-spaced) over every tire_friction among the refined parameters, then Nelder-Mead from
the best of them; the other parameters stay at the fit. The grid spans `fit.FRICTION_SPAN`,
0.3 to 1.6: the tyre stages' own search span, W23's prior (af34e2a3, 2026-11-21, before any of
these draws), since neither the spec nor aib's rig bounds a friction. A friction outside the
span is reached only by the Nelder-Mead step. 16 more evaluations on two frictions, about 10 to
15 % of a pass. `--grid 0` is the old search.

**Tests first** (22e60dfd, failing before the fix): on a synthetic cost with probe A's two
valleys, Nelder-Mead from the stage ends in the false one and the grid with Nelder-Mead finds
the true one within 2 %; the grid spans only the frictions.

## The judge run (241, 2026-11-29; predictions sent to 133 before it)

Only the friction passes, re-run against existing real logs (p1 and p2 of 118's separating
run, p3 of E5), from each run's own stiffness-pass fit, on 826451f5 plus the fix. NAS home
`2026-11-29 W10 friction grid judge, issue 215 (241)`, SHA256SUMS.

| | front friction | rear friction | cost (before) | bands of 142 (before) |
|---|---|---|---|---|
| p1 | 0.6917, +1.8 %, ok | 2.439, not constrained (n/a) | 1.98 (14.45) | 132 (102) |
| p2 | 0.9450, -0.5 %, ok | 0.9839, -1.6 %, ok | 1.25 (1.25) | 135 (135) |
| p3 | 0.8694, +8.4 %, miss | 0.9323, +2.8 %, ok | 2.16 (5.03) | 121 (109) |

Fixed: p1's front, and p3's valley (5.03 to 2.16); p2 unchanged. The predictions held for p2
and for p1's front. They missed for p1's rear and cost, and for p3's front.

## Limits found, not fixed

- **A rear friction above its truth is not identified by M6 and M6b** (p1). Past about the
  truth the rear no longer limits either manoeuvre, the cost is flat (1.98 at the best and at
  +10 %), and Nelder-Mead wandered from the grid's (0.916, 1.6) to 2.44. The probe reports it
  not constrained and check_recovery marks it n/a, which is the honest output; it is not
  clamped to the span (133), since a clamped value would read as an identified one.
  **Worse since W11's estimator** (roadmap 091, "W10 re-judged with the W11 estimator", 241,
  2026-11-30): with `sideslip_peak` read from a line through the pose, the same pass ends
  at a rear of 2.294 and the probe calls it **constrained** (2.0065 at the best, 2.2516 at
  -10 %, 2.1124 at +10 %), so check_recovery marks a wrong rear (truth 1.1913, +93 %) a
  miss instead of n/a: a wrong value now reads as an identified one. The truth's
  frictions with the stage's other values cost 0.145, far under the pass's best: the
  search, not the cost, misses p1's valley (the grid's rear values are 0.3, 0.524, 0.916
  and 1.6, and Nelder-Mead climbed from (0.916, 1.6)). Open, no code changed.
- **The friction pass absorbs other stages' misfits** (p3). At p3's full truth the cost is
  2.03, both frictions constrained. At the truth's frictions with the stage's other values
  (mass 3.911 against 4.052, -3.5 %; latency 38 against 33.8 ms; speed_kp -6 %) it is 27.7,
  and the pass bends the front up 8 % to make up for them. This is W10's known compensation
  (the roboracer README, "Results (118, 2026-11-23, method v1)": the mass on p3 at -3.06 %
  from its stage, the latency on p2 from the drive unit's).
