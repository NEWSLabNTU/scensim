# 246: a model car's "stopped" comes a step later in the batch than on seats

**Status:** open (243, assigned by 133, 2026-12-02): diagnosed (below); the fix waits on 133's
choice. **Severity:** low. platoon_town01's follower (the IDM model, scensim.behaviour.follower)
decides `stopped` at step 291 on seats and 292 in the batch, in both survey runs, while its
`follow` at 0 agrees and its pose stays within 0.4 m. **Found:** 2026-12-02, scoring issue
175's prediction (its P3, a miss).

## The rule

The follower decides `stopped` when its commanded speed, v + a dt from the speed it observes,
falls below STOP_SPEED (0.05 m/s). Near the stop the speed falls by about 0.015 m/s a step, so
a few mm/s of difference in v moves the crossing by a step.

## What differs (the 03-32-39 run; 09-39-31 identical)

Not the ordering of an evaluation (issues 226, 233, 234): the two sides' poses agree to 1 mm at
every step of the stop. The batch's follower moves faster than seats' by 0.005 m/s at the stop
(seats 0.0616, 0.0467 m/s at steps 291, 292; batch 0.0666, 0.0515), and seats' own measured
velocity, which its model reads, matches its positions (0.0617 at 291). The difference starts at
the hand-over and decays through the run:

| step | seats v | batch v | gap to lead, seats / batch (m) |
|---|---|---|---|
| 1 | 7.960 | 8.039 | 29.602 / 29.998 |
| 3 | 7.916 | 8.113 | 29.609 / 29.989 |
| 20 | 8.488 | 8.630 | 29.408 / 29.645 |
| 80 | 9.152 | 9.178 | 26.520 / 26.541 |
| 160 | 8.796 | 8.796 | 22.492 / 22.482 |
| 280 | 0.293 | 0.301 | 7.532 / 7.536 |

Two things at the hand-over, both on the seats side, both in each run's truth:

- **D1, a frame early.** The follower is at rest through S - 1 and has moved 0.4 m (one frame at
  its Init speed of 8 m/s) at frame S: CARLA's INITIAL_SPEED (issue 204) takes effect in the
  step into S. In the batch it is at its spawn pose at step 0 and first moves at step 1.
- **D2, a coast before the first command.** From S the seats body loses about 0.03 m/s a frame
  (8.0, 7.961, 7.933, 7.917) and first speeds up at S + 4: a COMMANDED body coasts until its
  model's first command lands (issue 175's "Since issue 204"). The batch's follows its model's
  command from step 1 (8.039, 8.076, 8.113).

## Options (for 133)

- **A. Measure first (proposed).** A CPU experiment in the batch alone: start the follower 0.4 m
  ahead (D1), make it coast for 3 steps at the seats run's deceleration (D2), each alone and
  both, and see which reproduces seats' 291 and the speed residual. That says which difference
  matters before anything changes.
- **B. The batch mirrors seats' hand-over** (D1's frame and D2's coast for a model entity with an
  Init speed): faithful to today's CARLA, but it copies a world server's start-up into the batch.
- **C. Seats mirror the batch:** the world server applies INITIAL_SPEED at S and holds it
  kinematically until the first command (scensim_carla_world). Changes seats, needs seats runs.
- **D. Accept it:** a one-step tolerance on a model's event timing in the agreement. Not
  proposed: it would hide an ordering bug of the 226/233/234 kind.
