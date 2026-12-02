# 233: batch: an entity added in a step is not visible to private actions starting in that step

Found 2026-12-02 by 139, scoring i6's J7-J9 at scensim main 98e2d00e (issue 230's fix), with
agreement_run --ego-from-truth against 118's seats run 2026-12-02T09-17-27 (092 section 13 in
`docs/design/batch-executor.md`; issue 230). Assigned to 139 by 133.

## What happens

i6 adds its cyclist and starts the cyclist's ride in the same step (718 from S: `add_i6_cyclist`
completes and `i6_ride` starts running at 718, on seats and in the batch). The batch then ends
one step later (719) in SSv2's ControllerError:

    i6_cyclist: controller operation problem encountered. No acceleration found, speed: 7.5,
    acceleration: 0.0, remaining_time: no specified, remaining_distance: nan. ...

A probe wrapping the batch's distance shows the ride's first evaluation measuring from the
cyclist's position (nan, nan, 0.0) to the ride's first vertex (332.81, -145.84, 0.0). The
FollowTrajectory was built from a NaN pose.

## Why

`BatchRun.spawn` (core.py, called by `storyboard.AddEntity`) writes the added entity's pose into
the storyboard's view (`ctx.obs`) only, so that a condition later in the tick reads it. The
private actions that start in the same tick read the entity's own pose from `BatchRun.obs`, the
step's observation:

- `trajectories.Trajectories.start` (FollowTrajectoryAction);
- `storyboard.AcquirePositionAction._turns_off`.

In `BatchRun.obs` an absent entity's frames are NaN (`comes_and_goes`), and the add does not
change them until the next step's observation. So an action started in the add's tick sees NaN.

SSv2 has no such gap. AddEntityAction::operator() (add_entity_action.cpp 48-183) spawns the
entity and teleports it to the add position at once. Every action after it in the same
storyboard evaluation, private actions included, reads that status.

The same gap is why the batch's observation of an added entity begins one step after `present`
(section 13's I4 note on the first i6 run: present from 715, observed from 716). Seats' gap trace
has the entity's frame at the add's step (flag `spawn`).

## Fix

At the add, the entity's status is its add pose, at rest, everywhere the batch keeps it:
`BatchRun.spawn` writes the pose into `BatchRun.obs` as well as into the storyboard's view. The
red test (test_add_delete_entity.py) starts a FollowTrajectoryAction on `bob` in the tick that
adds him. Before the fix the ride errors on a NaN distance; after it, the ride starts from the
add pose, and bob's observation at the add's step is that pose.

## Status

Fixed 2026-12-02 (c0fc7fba, gate ok on 64f5517b). On i6's replay against the 09-17-27 seats run,
the cyclist's ride now runs from the add's step: 363 frames match seats to 1.1e-6 m. The replay
then stops at the ride's end on another refusal (batch-executor.md section 13).
