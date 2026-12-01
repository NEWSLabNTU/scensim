# 224: what SSv2's conditions see is offset from the trace, by a frame that depends on the condition

**Status:** explained (2026-12-01, step 2): both measurements follow from SSv2's tick order and
the trace's meaning of `ssv2`, as `docs/design/time-and-ticking.md` already describes them; no new
run is needed. What was missing was that our seats comparisons did not apply that pairing.
**Severity:** low once applied: a comparison of a condition's value against the trace must pair
the ego's `ssv2` at T - 0.10 with the other entities' at T - 0.05 (T the context stamp), and an
exit's event at its own time. **Found:** 2026-12-01, 139,
scoring 092's freespace seats check (the scoring is 139's host record; the numbers are
below). Assigned: 139 (133).

## What was measured

The run: `town01_pedestrian` on CARLA 0.9.16, host 118, scensim 0f8650e2. The ego is Autoware
(managed). The run is 2026-12-01T17-09-13_town01_pedestrian_r0.

SSv2's values are its two freespace RelativeDistanceConditions, `pedestrian_in_ego_path`
(lateral) and `ego_within_1m_of_pedestrian_ahead` (longitudinal). Each is a per-frame
`currentEvaluation` value on `/simulation/context`, recorded as a bag (2152 frames with a
scenario time).

The batch's values come from `storyboard.freespace_offset` (job-092-freespace 73640c43), on
poses taken from the run's gap trace: the ego's and the walker's at chosen frames.

SSv2's value stamped at scenario time t matches the batch to within 5e-5 m (longitudinal, the
print's rounding) and 1.1e-4 m (lateral) on all 2150 frames **only** when the frames are:

- the walker: its `ssv2` pose at t - 0.05;
- the ego: its `ssv2` pose at t - 0.10, which is the same as its `sim_pose` (less
  `origin_offset`) at t - 0.15.

| ego source, frame | walker `ssv2`, frame | longitudinal max | lateral max |
|---|---|---|---|
| `ssv2` t - 0.10 | t - 0.05 | 5.0e-5 m | 1.1e-4 m |
| `sim_pose` t - 0.15 | t - 0.05 | 5.0e-5 m | 1.1e-4 m |
| `ssv2` t - 0.10 | t - 0.10 | 1.4 mm | 3.5 cm |
| `ssv2` t - 0.05 | t - 0.05 | 0.21 m | 0.11 m |
| `ssv2` t | t | 0.42 m | 0.19 m |
| `sim_pose` t - 0.10 | t - 0.05 | 0.21 m | 0.11 m |

At the time this looked like one finding, "the managed ego's trace pose lags". Step 1 below
showed that reading is wrong.

The fit was found after the run, and the predictions said "the same frame" (P1 failed as
written). This record is the finding, not a confirmation.

## What may be affected

Everything that pairs the seats ego's trace pose with a frame of the context log or of another
entity:

- `scensim_batch.agreement.ego_states`: the agreement replays' TruthPlayback ego takes the
  ego's `sim_pose` at seats frame S + k for batch step k. This covers 092 K2.4 (agreement and
  rows), K10, K12, K13 and issue 194. Their NPC-pose and trigger agreements were measured with
  this ego. If the offset holds, a condition on the ego in those replays sees an ego that is one
  or more frames off SSv2's. Their reported trigger offsets were 0, so either the S convention
  absorbs it or no trigger there was that close. That is to be found, not assumed.
- `scensim_batch.truth`, `scensim.truth`, `scensim_launch/scripts/gap_trace.py`'s oracle, the
  incident judge, and the closest-gap metrics. They read the trace's poses per frame; for a gap
  between the ego and another entity, a frame of skew at 8 m/s is 0.4 m.
- `k12_walker_replay.py`, `pose_stalls.py`, and scensim's `preroll`, `run`, `drive` and `api`:
  each reads `sim_pose` or `ssv2`, with no known pairing across entities. To be listed one by one
  in the check.

Inside the batch there is one clock. Its freespace condition is computed on the batch's own
poses in its own frame, so the offset does not enter the batch's own result. It enters only
where the batch is judged against seats through the trace, which is the decision below.

## Step 1 (2026-12-01): ego-only conditions on held runs

Predictions were written first (host 139's record). The data: an ego-only ReachPositionCondition
(goal reached, tolerance 5 m) in two held seats runs. The stamp is that event's runningState in
context.jsonl.

| run | ego | stamp | ego `sim_pose` first < 5 m | ego `ssv2` first < 5 m | stamp less crossing (`sim_pose` / `ssv2`) |
|---|---|---|---|---|---|
| K2.4 rows batch 1, `town01_ego_drive` | BasicAgent | 9.20 | 9.10 (4.647; 9.05: 5.025) | 9.15 | 2 / 1 frames |
| 092 freespace, `town01_pedestrian` | Autoware | 107.55 | 107.45 (4.998; 107.40: 5.157) | 107.50 | 2 / 1 frames |

The predictions said 3 and 2 frames: both failed. The same count for both autopilots held. In
both runs the trace's ego `ssv2` at frame f equals its `sim_pose` (less `origin_offset`) at f - 1.

**The contradiction.** Call E the frame SSv2 evaluated in, the stamp less one step (K2.3).

- An ego-only ReachPosition at E sees the ego's `ssv2` at E.
- The freespace RelativeDistanceCondition at E fits only with the ego's `ssv2` at E - 1 and the
  walker's `ssv2` at E.
- The other reading with the same relative offset, the ego at E and the walker at E + 1, does
  not fit: 0.21 m longitudinal.

The bag's `time` and context.jsonl's stamp are one clock: the success event is 107.55 in both.
Both conditions read the entity's `getMapPose()`: freespace through `boundingBoxRelativePose`,
simulator_core.hpp 251-265; ReachPosition through `makeNativeRelativeWorldPosition`, 137-148. So
the difference is not in the conditions' code.

So: an offset exists between what conditions see and the trace, but its direction depends on the
condition, and the cause is undetermined.

## Step 2 (2026-12-01, the code, timeboxed): the freespace pairing explained, ReachPosition not

- **The interpreter's tick** is evaluate, then `SimulatorCore::update()` (updateFrame and the
  clock), then `publishCurrentContext`, whose `time` is the clock after the update
  (openscenario_interpreter.cpp 186-196, 343-358). So a context message stamped T carries the
  evaluation of the tick at T - one step: K2.3's step.
- **updateFrame** first exchanges statuses with the simulator. The ego's pose is set from the
  reply (`setMapPose`); any other entity's whole status comes from the reply too. Only then does
  it move the NPCs and the walker by their behaviour (traffic_simulator api.cpp 198-233, 91-123).
- **The trace's `ssv2` is the bridge's reply, not SSv2's request** (scenario_world_bridge
  `backend/remote/mod.rs` 2563-2598). For the read-back ego it is the simulator's pose, which
  SSv2 sets in that frame's updateFrame. For any other entity it is the echo of what SSv2 sent,
  its pose before that frame's entity update.

So an evaluation in the tick at tau sees:

- the ego as the previous tick's updateFrame set it: trace `ssv2` at tau - one step;
- the walker as the previous tick's entity update moved it, echoed in this tick's request: trace
  `ssv2` at tau.

For freespace values stamped T, that is the ego's `ssv2` at T - 0.10 and the walker's at
T - 0.05: the alignment found, now derived from the code. In this pairing it is the trace's
non-ego `ssv2` that is a frame behind what SSv2 evaluated with, not the ego's.

**ReachPosition, explained.** The success event's action is `exitSuccess`. An exit throws inside
the evaluate, so its storyboard line is published before the step, at the evaluation's own time
(`time-and-ticking.md`: "except an exit's"). Its stamp is therefore the evaluation's time tau,
which sees the ego's `ssv2` at tau - one step: crossing 107.50, stamp 107.55; crossing 9.15, stamp
9.20. That is what step 1 measured in both runs.

**So one pairing explains both:**
- an evaluation at tau sees the read-back ego's trace `ssv2` at tau - one step, and every other
  entity's at tau;
- a context line is stamped tau + one step, or tau for an exit's event.

Step 1's predictions failed because they assumed one offset for everything. Steps 3 and 4 are
not needed.

**What changes:**
- The freespace seats check's alignment is this pairing, read from the code. It is not a fit.
- The gap-trace docs now say what `ssv2` means per entity (`truth-stream.md`).
- The agreement replays (`agreement.ego_states`) take the ego's `sim_pose` at S + k, which is
  its `ssv2` at S + k + 1. Whether S already accounts for that is left to the agreement table's
  owner; their trigger offsets were 0 throughout.

## Check plan (as written before step 1; steps 3 and 4 not needed)

1. **On the data already held (CPU, no new run): done, above.** For each seats run with a managed ego and
   an ego-relative condition in its context log (K2.4 batch 1's `town01_ego_drive` and
   `town01_follow_to_goal`, the k219 runs, K10 and K12's cs1 runs):
   - find the frame at which the ego's trace pose crosses that condition's threshold, from
     `sim_pose` and from `ssv2`;
   - compare it with the context log's transition stamp.
   Prediction to write: the stamp is 3 frames after the `sim_pose` crossing and 2 after the
   `ssv2` one, in every run with a managed ego (Autoware or BasicAgent), and the walker or NPC
   lag is 1 frame.
2. **Read the code path, timeboxed to a few hours (133): done, above (one case open).** When within a frame the managed ego's
   status is replaced (the bridge's UpdateEntityStatus reply against the storyboard's
   evaluation); whether an event's StartTrigger is evaluated in the frame its runningState is
   stamped; what the gap trace's `ssv2` and `sim_pose` are stamped with. If it is still open
   after the timebox, step 3 decides empirically.
3. **The agreement convention.** Re-run one K2.4 row with the ego delayed by 1, 2 and 3 frames
   in `ego_states` and see which trigger offsets and outcomes move. Prediction to write per row.
4. **One new seats run only if 1-3 leave it open.** A scenario with a non-freespace
   RelativeDistanceCondition between the managed ego and a scripted NPC on a constant-speed
   course, with the context bag recorded, so both offsets are measured on one run without a
   walker.

## Decision needed before freespace lands (133)

092's freespace port is judged against seats only through this alignment. Two options:

- **Same frame.** Judge the batch's condition at the frame the trace pairs. Then freespace
  "fails" on seats by 0.2-0.4 m for a reason outside the port.
- **Fitted alignment.** Judge it at the alignment above, which holds to the print's rounding.
  That rests on this issue's finding until step 2 explains it.

Proposed: land freespace with its seats check recorded as "failed as written; within 1e-3 at
the fitted alignment (this issue)". The batch's own computation is the arithmetic the unit tests
pin from SSv2's code. If step 2 finds the cause on SSv2's side, the alignment becomes the
convention; if on the trace's side, the trace is fixed and the check is re-scored.
