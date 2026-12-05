# 240: cs1_town01's walker decides 3 steps later in the batch than in the K12 exit runs

Found 2026-12-02 by 243's replay survey (roadmap 092; NAS
`autoveh/logs/092-replay-survey/243/`, rows 036 and 037). Assigned to 139 by 133, who suspected
the ordering family of issues 226, 233 and 234.

## What happens

The two seats runs of `k12_commanded/cs1_town01.xosc` in K12's exit set 3
(`092-k12-exit/set3/2026-11-23T23-08-38_...` and `...23-09-24_...`, scensim 6fd0c750+dirty)
replayed with agreement_run --ego-from-truth at current main:

- every walker decision is 3 steps later in the batch: seats [61 appear, 82 reject, 121 go_after],
  batch [64, 85, 124] (run 036), and the same 3-step offset on run 037;
- `walker_far_kerb`'s runningState is 3 steps later (218 against 221), and the batch ends 3 steps
  after the seats truth;
- the ego and the van agree to 0.0 m; the walker is within 0.21 m, which is 3 steps of its walk
  (3 x 0.05 s x about 1.4 m/s).

The newer seats runs of `cs1_town01_k11c.xosc` (2026-11-29, the same project and model) agree on
the walker's decisions and the triggers in every usable row; their disagreements are elsewhere
(an outcome a scensim judge gave on seats, two errored seats runs).

## Cause: the runs predate issue 130 (not the batch)

The seats walker decided on the ego's **body** pose. Issue 130 (2afc9624, 2026-11-24 01:46)
changed both sides, the seats runner and the batch, to the ego's **entity origin**: the body pose
with the truth's `origin_offset` taken back off. That is (1.387, 0, 0) for this ego, so the
entity origin is 1.387 m behind the body. The walker appears when the ego's time to the crossing
falls to its start gap; at the ego's speed, an ego 1.387 m further from the crossing reaches
that gap 3 frames later. The runs were recorded at 23:08 and 23:09 on 2026-11-23, before the fix.

Evidence: the current seats runner (`scensim.behaviour.seats.Runner`), replayed offline on each
run's own truth stream (gap_trace, the run's seed and parameters, Town01). Probe and output are
on the NAS, `092-replay-survey/139-issue240/`.

| run | recorded on seats (frame) | current runner | current runner, models from frame 1 (pre-163) | current runner, the ego's body pose (pre-130) |
|---|---|---|---|---|
| 036 | appear 76, reject 97, go_after 136 | 79, 97, 139 | 79, 97, 139 | **76, 97, 136** |
| 037 | appear 75, go 96 | 78, 96 | 78, 96 | **75, 96** |

With the body pose the current runner reproduces the recorded decisions exactly. The ego-driven
decisions move by 3 frames; `reject` and `go` follow the walker's own position, which the truth
fixes, and do not move. The current runner's decisions are the batch's (frame = step + S + 1,
S = 14: 79 is the batch's 64). Issue 163's hold (models wait for SSv2's NPC logic) makes no
difference here: the walker's start gap holds it well after S, as issue 163 says of K10's walker.

So the batch at current main agrees with the seats runner at current main, as the cs1_town01_k11c
runs show. The K12 exit set 3 runs are seats evidence of code since corrected on both sides.

## Resolution

No code change. The replay survey counts the two runs as stale seats evidence (seats code before
issue 130, for any scenario with a behaviour model reading the ego), not as a batch
disagreement. A fresh seats run of cs1_town01 at current main would settle it on seats. Its
predictions are written before the run (the decisions at offset 0, the walker within 5 cm).

## Status

Diagnosed 2026-12-02 (139): not a batch fault; the runs predate issue 130.

Open as #159 (2026-12-05): no seats run of cs1_town01 at current main has been recorded since. Under #74's row verdict (2026-12-05), rows 036 and 037 and the K2.3 regression's k12_0908 and k12_0909 read agree=False for this cause; each already recorded the walker's decisions disagreeing.
