# 226: agreement_run and K2.3's tests read a completeState stamp a step apart

**Status:** open (a record). **Severity:** low: a completion tick compared one step off on one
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
