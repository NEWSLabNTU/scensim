# 226: agreement_run and K2.3's tests read a completeState stamp a step apart

**Status:** fixed (step 3). **Severity:** low: a completion tick compared one step off on one
side can hide or invent a one-step disagreement. **Found:** 2026-12-01, 243, on issue 225's
regression; recorded by 139 (133). Assigned: 139, queued after 092's freespace lands.

## What was seen

The freespace seats run (`town01_pedestrian`, host 118, 2026-12-01T17-09-13) logs `walk_across`
(the walker's FollowTrajectoryAction) completing at 106.15 in context.jsonl. Three readings:

| | the completion's step |
|---|---|
| `agreement_run.py` reads the log's 106.15 as step | 2122 (the log time less one step) |
| main's batch completes it at | 2103 (issue 225's early walker) |
| 243's 225 fix completes it at | 2123 |

So `agreement_run` counts a completeState at the log time less one step (K2.3's rule: a context
line carries the evaluation a step earlier). K2.3's completion tests are reported to compare with
the log time itself. One of the two is off by one step. Which tests, and that they do so, are to be
checked first: `test_speed_dimension.py` compares `seen` with `done - DT`, the same rule as
agreement_run.

## To do

1. Find the K2.3 test(s) that compare a completion with the log's stamp unshifted, and confirm
   it.
2. Decide from SSv2's stamping which side is right. `time-and-ticking.md` says a storyboard line
   is stamped a step after the evaluation that made the change, except an exit's (issue 224).
   Check whether a completeState line, as distinct from a runningState, follows that rule. A
   FollowTrajectoryAction completes in the entity's update, not in the storyboard's evaluate, so
   it may not.
3. Fix that side, with a test whose expectation comes from SSv2's stamping.

## Step 1 (139, 2026-12-01): confirmed

`test_follow_trajectory_executor.py`'s `test_each_action_completes_on_seats_tick` and
`test_the_walker_holds_seats_every_frame`, and `test_follow_trajectory.py`'s `replay`, compare the
batch's completion with the log's time unshifted. `test_speed_profile_executor.py` and
`test_speed_dimension.py` compare with the log's time less one step, as agreement_run does.

## Step 2 (139, 2026-12-02): SSv2's stamping, and the prediction (written before any change)

From SSv2's code (bacd9865):

- The interpreter's frame evaluates the storyboard, then updates the entities, then publishes
  the context (openscenario_interpreter.cpp 186-196). A line made by evaluation m is published
  after update m, stamped a step later. FollowTrajectoryAction's completeState is made in an
  evaluation too: `accomplished()` runs in the storyboard's evaluate
  (follow_trajectory_action.cpp 35-68). So it follows the same rule as a runningState, and
  agreement_run's reading (the log time less one step) is right for it.
- The entity's FollowPolylineTrajectory node returns SUCCESS in the update where
  makeUpdatedStatus returns nullopt (vehicle and pedestrian
  follow_polyline_trajectory_action.cpp). SUCCESS does not change the current action
  (transition_event.cpp, `updateCurrentAction` skips SUCCESS). ResetRequestEvent sets the request
  to NONE. The root's SUCCESS does not name it "root" either, so `update` ticks no more
  (behavior_tree.cpp, `while (getCurrentAction() == "root")`). The entity still reads
  `follow_polyline_trajectory` after that update.
- So with nullopt in update k: evaluation k+1 still reads the action running; update k+1 ticks
  the tree with no request (the current action becomes another node); evaluation k+2 completes
  it. That evaluation's line is stamped at k+3.
- The batch's step updates the entities, then evaluates the storyboard at the new time
  (core.py `after_physics`). Its tick at the time of SSv2's evaluation k+1 is the step that
  produced nullopt. The completion is therefore one batch step after nullopt, not two:
  `follow_trajectory.COMPLETION_STEPS = 2` counted SSv2's two evaluations as two steps after the
  nullopt step. That step is itself SSv2's evaluation k+1.

Prediction: with each test's expectation set to the log time less one step (SSv2's stamping, as
above), the three FollowTrajectory completion tests fail with the batch one step (0.05 s) late
(the tracker 9.95 s and walker 16.65 s of K2.3, walk_across 106.15 s). With COMPLETION_STEPS = 1
they pass, and no pose test moves (the pose after nullopt holds in either case). agreement_run
then reads walk_across at 2122 on both sides.

## Step 3 (139, 2026-12-02): the fix, as predicted

With the three tests' expectations set to the log time less one step, all four completion
assertions failed by exactly 0.05 s, with the batch late: the tracker and walker of K2.3, in the
unit replay (16.65 against 16.60, 9.95 against 9.90) and in the batch (the same), and walk_across
(106.15 against 106.10). With `COMPLETION_STEPS = 1` they pass. Every pose test passes unchanged,
and so does the rest of scensim_batch (423 passed, the 3 known xfails). walk_across now completes
at 106.10, step 2122, which is what agreement_run reads from the seats log.

What it does not explain: issue 225's residual on the walker's slow legs. The fix moves only the
completion tick. Every pose is the same before and after it, and the 78.50 s lateral flip
(`test_the_lateral_flip_at_78_50_issue_225s_leg_residual`, a pose 3 mm behind against a 2.7 mm
margin) stays an expected failure with the fix. That residual is 225's to explain: 243's lead is
the bounding box in SSv2's pedestrian distance_along_lanelet.
