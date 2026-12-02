# 246: a model car's "stopped" comes a step later in the batch than on seats

**Status:** open (243, assigned by 133, 2026-12-02): explained by experiment (options A, A2 and
A3, below): two differences, D1 and D3. 133 chose the world server's fix for both (scope below);
D is rejected (133). **Severity:** low. platoon_town01's follower (the IDM model, scensim.behaviour.follower)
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
  command from step 1 (8.039, 8.076, 8.113). Option A3 (below) shows this is not a coast: the
  COMMANDED body holds its start speed until the first command. The follower brakes, on the
  lead's measured speed at the start (D3).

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


## Option A's result (2026-12-02; prediction on the NAS before it, 092-replay-survey/243/
prediction-246a.md, sha256 c3ca0863...; rows in exp246/)

The batch alone, the follower's hand-over changed from an experiment script (no repo change),
both runs, which gave identical numbers:

| variant | `stopped` (seats 291) | follower's largest pose error | v at 291, seats / batch |
|---|---|---|---|
| base | 292 | 0.400 m | 0.0616 / 0.0666 |
| D1 (0.4 m ahead at reset) | 291 | 0.305 m | 0.0616 / 0.0596 |
| D2 (the seats coast at steps 1-3) | 292 | 0.400 m | 0.0616 / 0.0746 |
| D1 + D2 | 292 | 0.044 m | 0.0616 / 0.0671 |

Scored as written: 1 (base 292) hit; 2 (D1 + D2 at 291 within 0.05 m) **missed**: within 0.044
m but still 292; 3 (neither alone within 0.05 m) hit. D1 alone lands on 291 only by placing the
follower 0.3 m wrong.

So D1 and D2 are the whole of the pose error (with both, the two sides agree to 0.2 mm through
step 160), and not the stop. A third difference appears as the lead brakes (steps 170 to 240):

- **D3, the leader's velocity.** The seats follower reads the lead's velocity from the truth,
  CARLA's measured velocity of a body SSv2 moves; the batch's reads SSv2's own speed. While the
  lead brakes the measured one runs about 0.01 m/s below SSv2's (step 170: 7.7504 against 7.76;
  200: 3.0656 against 3.0675) and lags it at the stop (220: 0.021 against 0). The follower's IDM
  answer to the closing speed differs with it: the batch decelerates more at 200 (-0.026 m/s)
  and less at 240 (+0.017), and is 0.005 m/s faster from 280 to the stop.

## Option A2's result (2026-12-02; prediction 092-replay-survey/243/prediction-246a2.md, sha256
0f85f071..., before it; rows in exp246/)

Option A's harness with D3: the follower's model reads the lead's speed as seats' did, the
truth's measured velocity at seats frame first + S + k.

| variant | `stopped` (seats 291) | follower's largest pose error | v at 291, seats / batch |
|---|---|---|---|
| D3 | 292 | 0.400 m | 0.0616 / 0.0680 |
| D1 + D2 + D3 | **291** | **0.0053 m** | 0.0616 / 0.0611 |

The prediction (D1 + D2 + D3 at 291 within 0.05 m, both runs) **hit**. The three differences
are the whole of issue 246.

What D3 is: the measured lead velocity is a backward difference of the lead's simulator pose
(within 0.003 m/s over steps 165 to 225), not of SSv2's (up to 0.067 m/s apart). CARLA's body
of the lead, which SSv2 drives, trails the pose SSv2 gives it: at step 220 SSv2's lead has
stopped and the body still moves at 0.0186 m/s. So each side's follower reads its own world's
actual motion; the worlds differ because the world server's body does not land on SSv2's pose.

## The proposal, per difference, both directions (for 133; no code)

| | seats changes (C) | the batch changes (B) |
|---|---|---|
| **D1** INITIAL_SPEED a frame early | scensim_carla_world applies it from S + 1, as SSv2's own NPCs first move (issues 163, 165). Cost: a world server change, its conformance test, seats runs of platoon_town01 (and K13's) | the follower starts a frame ahead. Cost: the batch copies one server's start-up; another server (Isaac, once it has INITIAL_SPEED) may start otherwise |
| **D2** a coast until the first command | the world server holds the Init speed kinematically until the model's first command, and the seats runner sends the reset decision (issue 165) so it lands at S + 1 as in the batch. Cost: world server and seats runner changes, seats runs | the follower coasts for 3 steps at the seats run's deceleration. Cost: copies a latency and a drag that no scenario asks for |
| **D3** the lead's body trails SSv2's pose | the world server lands an SSv2-driven body on SSv2's pose each frame (then measured velocity is SSv2's), or the seats runner gives models SSv2's state for SSv2-driven entities. Cost: a world server change (the first) or a seats runner change that makes models read something other than the world's bodies (the second), seats runs | the batch gives an SSv2-driven entity a lag behind SSv2's pose. Cost: a model of CARLA's body tracking in the batch; it would hold for CARLA only |

On realism (133): a real follower senses the lead's actual motion, and on seats it does. The
trailing body is not the lead's motion as the scenario defines it, though: SSv2 gives the lead
its pose, and the world server's body lags it. So the realistic reading is "measured", and the
fix that keeps it is the world server's (the first D3 seats option), which also makes measured
and SSv2's agree. Recommended: C for all three, as one scensim_carla_world issue (D1, D2 and
D3's body tracking) and a seats-runner part (D2's reset decision), with a seats run plan:
platoon_town01 on CARLA before and after, 10 runs each, predictions first (the follower's
`stopped` step equal to the batch's in every run after, and its largest pose error at most 0.05
m).

## Option A3's result (2026-12-02; prediction 092-replay-survey/243/prediction-246a3.md, sha256
4f9fea15..., before it; rows in exp246/)

Reading scensim_carla_world for the fix, the COMMANDED body already holds its start speed until
the model's first command (commanded.rs: `coast` keeps v, no drag). In the seats truth the lead's
measured velocity at S, S + 1, S + 2 is 0.832, 1.663, 2.495 m/s (7.881 at S + 3), while SSv2 has
it at 8.0 from S + 1: the lead's body starts from rest and trails SSv2's pose, so the follower
brakes on a lead it sees nearly at rest. D2 is D3 at the start. Option A's harness with D1 and
D3, without D2:

| variant | `stopped` (seats 291) | follower's largest pose error | v at 291, seats / batch |
|---|---|---|---|
| D1 + D3 | **291** | **0.0074 m** | 0.0616 / 0.0609 |

Both runs alike. The prediction (291 within 0.05 m, both runs) **hit**.

## The fix (133, 2026-12-02)

D1 and D3, both in scensim_carla_world; no seats-runner change (the reset decision was D2's).

- **D1:** INITIAL_SPEED does not move the COMMANDED body in the step into S; it first moves at
  S + 1, as SSv2's own NPCs.
- **D3:** an SSv2-driven body keeps its physics (roadmap 023's contact response): it starts at
  SSv2's twist at its logic start, and the tracking adds feed-forward, so its measured velocity
  is within 0.01 m/s of SSv2's while braking and at the stop, and its pose within a stated bound
  (the conformance test pins both). A kinematic fallback is not automatic: if the test cannot
  pass with physics, the choice goes back to 133.

Then platoon_town01 on CARLA, 10 runs before and 10 after, and one existing CARLA NPC scenario
(i6) as a regression, predictions on the NAS first.

## D3 measured, and the design (133, 2026-12-02)

The lead's body against SSv2's pose in the seats truth (03-32-39; k = frames after S):

| | k | measured / SSv2 m/s | body behind SSv2's pose |
|---|---|---|---|
| start | 0, 1, 2 | 0.832, 1.663, 2.495 / 8.0 | 0.04, 0.28, 0.55 m (a snap at k = 3) |
| cruise | 10 to 160 | 8.0011 / 8.0 | 0.0006 m |
| braking, 4 m/s2 | 170 to 214 | within 0.002 | 0.0138 m |
| stopped | 216 to 223 | 0.067, 0.049, ... 0.0085 / 0 | 0.0098 to 0.0014 m |

Braking already meets 0.01 m/s; the start and the stop do not. At S SSv2 passes the twist (8 m/s)
while its pose has not moved, so the law's start-of-step target is 0.4 m behind the body, and the
first-frame exemption from the force bound was spent while the body was held: the bound ramps it
from rest. At the stop the position term chases the 0.014 m residual.

133 approved both fixes, physics kept:

- **(a) the logic-start snap.** On a tracked body's first frame with SSv2's twist it is put at
  SSv2's start-of-step pose with the twist (`npc_tracking::start_snap`), a 0.4 m step back at
  8 m/s, so after the tick it is at SSv2's pose and speed. Its velocity pays its wheels' share as
  an INITIAL_SPEED start does (v / (1 - k), k = wheel_share): a snap from rest otherwise reads
  about 2 % low, as the snap at k = 3 did (7.8814, its wheels then at 2.495 m/s). The contact and
  proximity holds still apply: a held start keeps the force-bounded ramp, warns, and is counted
  (`start_held`: the frame's TrackingSample, the contact report's row, the log).
- **(b) the stop deadband.** A body SSv2 has stopped (no twist) within 0.05 m of its pose stands
  (`STOP_DEADBAND_M`). No adaptive feed-forward: it would push harder against a contact, which
  023's finite force forbids.

The conformance check (scensim_world_check, under TRACKS_TARGETS) gains the start-and-stop case:
held, started at 8 m/s, a cruise, a 4 m/s2 stop and standing; the measured speed within
0.01 m/s of SSv2's on every frame from the logic start, the pose within 0.05 m. Both fixes are
the CARLA world server's (133): the deadband is `npc_tracking::stand_when_stopped`, which only it
applies; the law (`command`) and the bridge's own tracking (TRACKED_MOTION servers) are
unchanged.
