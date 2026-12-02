# 230: the batch's lanelet_distance refuses a route with a lane change, so i6 errors

**Status:** fixed 2026-12-02 (243; "Cause and fix" below). **Severity:** medium. A FollowTrajectory
leg whose lanelet route needs a lane change ends its batch slot in an error, while SSv2 rides it.
i6 cannot be replayed past the ride's start. **Found:** 2026-12-02, 139, scoring the i6 seats
check (roadmap 092 section 13).

## What happens

The i6 seats run (118, scensim main 37faabd3, CARLA 0.9.16, passed), replayed in the batch with
the ego from truth (agreement_run --ego-from-truth, S 384), ends in an error at step 716, one
step after the event i6_ride starts its FollowTrajectoryAction:

    i6_cyclist: the lanelet route 39718 -> 29044 needs a lane change (SSv2's longitudinalDistance
    across one is not ported)

`follow_trajectory.lanelet_distance` raises NotPorted (follow_trajectory.py 145) for the leg to
the ride's second vertex, (332.79, -185.65). On seats SSv2 rode that leg at 7.5 m/s and reached
the vertex at step 822.

## To do

Port SSv2's distance_along_lanelet across a lane change (its longitudinalDistance with lane
changes allowed), with a red test whose expectation is SSv2's arithmetic. Rescore i6 after issue
231 is understood: SSv2's cyclist jumps 231 m at the next vertex.

## Cause and fix (243, 2026-12-02)

The refusal was wrong for i6, and Town01 has no lane change to port. Three facts, from SSv2's
code (bacd9865) and the map export:

- The ride's start (332.81, -145.84) matches 29044 at s 2.17 in the batch, the lanelet SSv2
  rides. The second vertex (332.79, -185.65) lies 2.5 mm past 29044's end along its end tangent,
  so 29044's spline does not match it (SSv2's CatmullRomSpline::getSValue neither: the normal
  through it misses the last curve). It matches 39718 backward (s 236.3, relative yaw 3.09, which
  toLaneletPose's yaw window admits). The error's route, 39718 -> 29044, was the backward one.
- lanelet2's routing graph changes lanes only to `left()`/`right()`. Town01's export has none:
  its 61 neighbours are `adjacentLeft()`/`adjacentRight()`, beside but not changeable. The
  batch's reachability check also walked those, so it called the route a lane change.
- With no route either way, SSv2's longitudinalDistance is none and distance_along_lanelet takes
  the Euclidean distance (follow_trajectory.cpp 195-207).

The port (scensim_batch `follow_trajectory.lanelet_distance`): the route is lanelet2's shortest
path with lane changes (FollowTrajectory's `allow_lane_change` is true, cpp 125): a follower
costs the mean of the two lengths, a change to `left()`/`right()` costs 10 (lanelet2's
RoutingCostDistance defaults). At a lane change the longitudinal distance adds lanelet_wrapper's
step (the lanelets' mutual s at their starts, else at half the shorter length) and the lateral
distance adds the next origin's offset on the current lanelet, else minus the reverse. Tests
(test_follow_trajectory.py LaneletDistance): a lane change on a synthetic world against SSv2's
arithmetic by hand, hypot(20, 3.5); a lanelet only beside, not changeable, is no route
(Euclidean); i6's leg on Town01 is Euclidean. All three were red first (NotPorted). The
lengths stay the centre lines', not lanelet2's approximatedLength2d, as before.

i6's rescore still waits for issue 231's fork fix (SSv2's jump at 29044's end).

**i6's J7-J9, scored (139, 2026-12-02).** The replay was agreement_run with the ego from truth
at 98e2d00e, against 118's seats run on the fixed fork (2026-12-02T09-17-27). The predictions
were fixed before the replay. The refusal is gone, and the port's distances on the ride's legs
are finite (39.810 m and 83.510 m, the path's 123.32 m). But the batch still ends one step after
the ride starts (719), now with SSv2's ControllerError, "remaining_distance: nan". The ride's
first evaluation measures from the cyclist's position (nan, nan, 0.0): the cyclist is added in
the step the ride starts (718), and its pose is not set yet when FollowTrajectory reads it.
That is the same pre-tick NaN as section 13's I4 note in batch-executor.md. On SSv2 the add
spawns and teleports at once, so the ride's first step sees the pose. The refusal had masked
this. J7-J9 failed as written. Every transition both sides have is at offset 0, and the one
shared frame (719) agrees to 3.6e-5 m. The scores are in batch-executor.md section 13.
