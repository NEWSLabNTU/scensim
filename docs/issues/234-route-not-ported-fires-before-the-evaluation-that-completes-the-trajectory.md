# 234: batch: ROUTE_NOT_PORTED fires in the update before the evaluation that completes the trajectory

Found 2026-12-02 by 139, scoring the i6 replay at scensim main c0fc7fba (issue 233's fix) against
118's seats run 2026-12-02T09-17-27 (092 section 13 in `docs/design/batch-executor.md`). Assigned
to 139 by 133.

## What happens

With issue 233 fixed, the batch rides i6's cyclist on seats' line to 1.1e-6 m for all 363 frames
(718-1080). It then ends in an error at 1081:

    i6_cyclist: lane following on the FollowTrajectoryAction's route (SSv2 drives a vehicle on at
    its target speed once its trajectory ends; not ported)

1081 is the step whose evaluation completes i6_ride, and in the same evaluation i6_end deletes the
cyclist (seats: i6_ride completeState, i6_ride_done, i6_end and delete_i6_cyclist all at 1081).
Seats passed.

## Why

`trajectories.Trajectories.update` moves a FollowTrajectory from `active` to `finished` in the
update where it becomes `done`, and the same update's loop over `finished` refuses any default
vehicle whose target speed is not 0 (ROUTE_NOT_PORTED). The batch's step updates, then evaluates
(issue 226). So the refusal fires in 1081's update, before 1081's evaluation sees the completion
and runs the delete.

SSv2's frame evaluates, then updates. The update after the nullopt one ticks the vehicle's tree
with the request reset. The evaluation after that completes the action (issue 226), and there
i6_end deletes the cyclist. The next update has no cyclist. No frame has the cyclist present,
its trajectory done, and lane following observed. The batch refuses what SSv2 never shows.

The loop over `finished` also takes no account of presence: a vehicle deleted after its
trajectory ended would be refused in the next update too.

## Fix

SSv2's order. A finished trajectory is refused only in an update after the evaluation that sees
its completion, and only for an entity still present then. The update where it becomes done holds
its pose, as now, without the check. From the next update on, the check applies if the entity is
present. An absent entity is neither written nor checked. A vehicle that outlives its trajectory
at a target speed is still refused, one update later than before. That is the first update in
which SSv2 would move it with the action complete.

Red test (test_add_delete_entity.py): bob rides an untimed trajectory at 5 m/s, and an event on
the ride's completeState deletes him. Before the fix the slot ends in ROUTE_NOT_PORTED at the
completion. After it the run succeeds, and bob is absent from the completion's step.

## Status

Fixed 2026-12-02 (a59589c1, the stacked gate ok on 50891f0a). The i6 replay against the 09-17-27
seats run then agrees end to end: the outcome passed on both sides, every transition at offset 0,
and the cyclist within 1.1e-6 m (batch-executor.md section 13).
