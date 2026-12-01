# 230: the batch's lanelet_distance refuses a route with a lane change, so i6 errors

**Status:** open (assigned to 243 by 133, 2026-12-02). **Severity:** medium. A FollowTrajectory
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
