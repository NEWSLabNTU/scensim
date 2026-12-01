# 224: the managed ego's trace pose is not the pose SSv2 evaluated with in that frame

**Status:** open (a record and a check plan). **Severity:** medium until checked: every
comparison that takes the seats ego's pose from the gap trace at the context log's frame may be
one to three frames off for the ego and not for the other entities. **Found:** 2026-12-01, 139,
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

Two offsets, then:

1. The context log stamps a frame one step after the frame SSv2 evaluated in. That is K2.3's
   known step, and the walker's `ssv2` pose at t - 0.05 is the one SSv2 used.
2. In that same frame, the ego pose SSv2 used is in the trace one frame earlier (`ssv2`) or two
   frames earlier (`sim_pose`) than the walker's.

For the ego, the trace's `ssv2` field lags its `sim_pose` by one frame. That is consistent with
SSv2 learning a managed ego's pose from the simulator a frame after the simulator has it. Why
SSv2 evaluated with a pose one frame older still is not known. Neither part is read in code yet.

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

## Check plan (predictions to be written before each step runs)

1. **On the data already held (CPU, no new run).** For each seats run with a managed ego and
   an ego-relative condition in its context log (K2.4 batch 1's `town01_ego_drive` and
   `town01_follow_to_goal`, the k219 runs, K10 and K12's cs1 runs):
   - find the frame at which the ego's trace pose crosses that condition's threshold, from
     `sim_pose` and from `ssv2`;
   - compare it with the context log's transition stamp.
   Prediction to write: the stamp is 3 frames after the `sim_pose` crossing and 2 after the
   `ssv2` one, in every run with a managed ego (Autoware or BasicAgent), and the walker or NPC
   lag is 1 frame.
2. **Read the code path.** How SSv2 receives a managed ego's pose and in which frame its
   conditions read it (the bridge's UpdateEntityStatus for the ego, SSv2's `onUpdate` order),
   and what the gap trace's `ssv2` and `sim_pose` fields are stamped with. This should explain
   the two offsets. A cause found here, not in step 1, decides the fix.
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
