# 231: SSv2's i6 cyclist jumps 231 m at its FollowTrajectory's leg switch

**Status:** open (assigned to 139 by 133, 2026-12-02). **Severity:** medium. On seats the i6
incident does not happen as written. A batch port that matches SSv2 would match the jump. i6
is not rescored until this is understood. **Found:** 2026-12-02, 139, scoring the i6 seats check
(roadmap 092 section 13).

## What was seen

Seats run 118, 2026-12-02T02-02-30_town01_i6_cyclist_inside_r0 (scensim main 37faabd3, CARLA
0.9.16). Its gap trace has the cyclist `i6_cyclist` from step 715 (from S 384; flag spawn) at the
add point (332.81, -145.84). It rides south at 7.5 m/s toward the ride's second vertex (332.79,
-185.65); at step 821 it is at (332.79, -185.59), 6 cm short. At step 822, the leg to the third
vertex (332.74, -269.16) next, its
SSv2 pose (`ssv2`) jumps to (101.74, -190.69), 231 m away. It then moves east about 0.355 m a step
(7.1 m/s) with yaw -1.571. That is perpendicular to its yaw, and CARLA's measured velocity is 0
from then on. At step 1300 it is at (271.46, -248.35). It never reaches the third vertex, so
i6_ride never completes and i6_end never runs. The ego reached its goal at step 1301, and the run
passed.

## To do

Find, from SSv2's code and this run's logs (CPU only), why the pose jumps at the leg switch.
Write a hypothesis before any new run. Then decide what a batch port should match.
