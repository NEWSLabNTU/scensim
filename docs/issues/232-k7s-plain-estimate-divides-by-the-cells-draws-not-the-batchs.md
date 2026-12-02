# 232: K7's plain estimate divides by the cell's draws, not the batch's

**Status:** fixed 2026-12-02 (scensim 2f20cb02; 118, number from 133, 139 confirmed as K7's
design owner). A cell's joint divides by the batch's draws from the proposal, per category; a
run without an outcome is filled in at its own cell's failure share, inside its bracket. The
conditional P(failure | cell) followed with the exact P(cell) (f24f30e1).
**Severity:** high for a multi-cell batch on the plain path: its rates are wrong, by more than 3x
in one case below, with an interval that looks tight. **Found:** 2026-12-02, starting the design of
an exact P(cell) for the conditional (sample-record.md section 9), a few hours after K7 landed
(scensim b023399f).

## What is wrong

The coverage report's plain path (`coverage.py`, `_plain_rate`, since b023399f) groups a report's
rows by cell and, for a cell whose every draw has `normaliser` 1, prints

  p̂ = Σ_cell w f / n_cell,

with n_cell the cell's own draws, and labels it "P(failure and cell) under the base". A
proposal's draws spread over every cell, and E[w f 1_cell] = P_base(failure and cell), so the
unbiased estimate of that joint divides by N, the batch's draws from the proposal across all its
cells:

  p̂(c) = (1 / N) Σ_i w_i f_i 1[cell_i = c].

Dividing by n_cell ≈ N q(c) instead estimates P(failure and c) / q(c), with q(c) the proposal's own
mass of the cell. That is the joint only when the batch is one cell (q(c) = 1). It is the
conditional P(failure | c) only when the proposal leaves the cell's variables as the base draws
them (q(c) = p(c)). When the proposal moves a cell variable, it is neither.

## The numbers

200 000 draws; failure x > 2 with the base x ~ N(0, 1) drawn from N(2.5, 1); a cell variable c,
independent of x, with base P(c) = 0.3. Truth: the joint 0.0068 (c) and 0.0159 (not c), the
conditional 0.0228.

| proposal | cell | q(cell) | K7: Σ_cell w f / n_cell | Σ_cell w f / N |
|---|---|---|---|---|
| leaves c as the base draws it | c | 0.30 | 0.0228 | 0.0069 |
| | not c | 0.70 | 0.0228 | 0.0160 |
| moves c (q(c) = 0.8) | c | 0.80 | 0.0085 | 0.0068 |
| | not c | 0.20 | **0.0806** | 0.0161 |

In the first case K7 prints the conditional under the joint's label. In the second it prints
neither: 0.0806 in "not c" is 3.5 times the conditional and 5 times the joint.

139's hand case, which the red test uses: one Bernoulli cell variable, base P(c1) = 0.5, the
proposal 0.875; 8 draws, 7 in c1 and 1 in c2, every one a failure. The weights are 0.5 / 0.875 =
4/7 (c1) and 0.5 / 0.125 = 4 (c2). The joint for c1 is 7 · (4/7) / 8 = 0.5 and for c2 is 4 / 8 =
0.5, and they sum to 1 = P(failure). K7 gives 4/7 = 0.571 and 4.

## Who is exposed

A coverage report over a batch of several cells, from one proposal with `normaliser` 1, on
scensim b023399f or later. None found: no report in the repository or on the NAS shows the plain
path's `estimator: plain` or its interval method (searched 2026-12-02 at 04:20; the path had
been on main since 02:55). A batch of one cell, or a run without `normaliser` 1 (every record
before b023399f, and every search's), is not affected. K7's tests drew every row in one cell, so
they did not catch it.

## The fix (139's, as K7's owner; red test first)

1. N is every record in the report from the same proposal (one hash), across its cells; errors
   and unbound runs stay in N. They also enter the bracket, as failures and as passes, on the
   same N, as section 5 says.
2. The per-cell joints then sum, over the cells, to the batch's overall plain estimate exactly
   (an expectation that is pure arithmetic).
3. The normal interval uses the same N: the sample deviation of y_i = w_i f_i 1[cell_i = c] over
   all N draws. Kish's n_eff for the no-failure bound uses the weights of the N draws with the
   indicator in the summand. small_n stays a per-cell count (judged runs in the cell), as a
   warning only.
4. The label stays "P(failure and cell) under the base". The conditional P(failure | c) = joint /
   P_base(c) is a later step (the exact P(cell), section 9). Until then a cell's conditional is
   the self-normalised Σ_c w f / Σ_c w, which is consistent for it. The estimate never divides
   by n_cell.

The red test: 139's hand case; the simulation's two settings (a proposal that moves c and one
that does not), with the label checked; and the per-cell joints summing to the overall estimate.
