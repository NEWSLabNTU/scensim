# 231: SSv2's i6 cyclist jumps 231 m at its FollowTrajectory's leg switch

**Status:** fixed 2026-12-02 on seats (the SSv2 pin b544a870, refining onto successors only;
the i6 rerun on the fixed pin scored in feed4e71); the batch's side of i6 is issue 230. The cause
was found by 139 (2026-12-02; from SSv2's code and the run's trace, no new run). **Severity:** medium. On seats the i6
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

## Cause (139, 2026-12-02): SSv2 moves the cyclist onto a lanelet that does not follow its own

This was read from SSv2's code (bacd9865, traffic_simulator) and checked against the run's trace,
on the CPU, with no new run.

- Each step, FollowTrajectory's `update_entity_status` (follow_trajectory.cpp 512-562) moves
  the entity by `step_displacement_vector` in the map frame. It then calls
  `refine_position_for_lanelet_transition` (482-509, defined at 485). That function matches the moved pose to a
  lanelet (`toCanonicalizedLaneletPose(updated_pose, ...)`) and hands that lanelet's id to
  `pose::updatePositionForLaneletTransition` (pose.cpp). When the step goes past the end of the
  entity's current lanelet, that function puts the entity at s = the overshoot on the matched
  lanelet, with the same offset. It never checks that the matched lanelet follows the current
  one.
- The cyclist rides south on lanelet 29044 (length 41.980 m), which ends at the ride's second
  vertex. At step 821 it is at s 41.922, 0.058 m from the end, with offset +0.152 m (left). The
  step is 7.5 m/s x 0.05 s = 0.375 m, so it overshoots by 0.317 m. Just past 29044's end, the
  nearest lanelet is 39718 (0.38 m from the vertex). 39718 is 278.3 m long and starts at (101.42,
  -190.84), at the other end of the map. The function places the cyclist at s 0.317, offset
  0.152 on 39718. Computed from the map export: (101.739, -190.692). The trace's `ssv2` pose at
  step 822: (101.739, -190.692).
- After that the polyline carries on from the new position. The cyclist heads for the third
  vertex (332.74, -269.16) at -18.76 degrees and 0.375 m a step. The trace from step 870 to 888
  shows -18.76 degrees and 0.375 m a step. The orientation stays the leg's direction (-1.571):
  `previous_target_waypoint_direction`, which is why the motion is sideways to its yaw. 245 m at
  0.375 m a step would reach the vertex at about step 1473. The ego's goal ended the run at 1301,
  so the ride never completed.
- CARLA's measured velocity of 0 after the jump is the bridge's teleports, not the cause. It is
  left as seen.

So this is an SSv2 defect. A lanelet transition that does not check succession sends an entity
anywhere a nearby lanelet starts. It needs only a polyline that leaves a lanelet's end where
another lanelet, not its successor, passes nearer.

## What follows

- A batch port should not match the teleport. i6 as written does not exercise its incident on
  seats.
- The options, for 133 and the user (an SSv2 change goes on our fork, with the user's yes):
  1. Fix SSv2 on our fork: refine only when the matched lanelet is a successor of the current
     one (or route-connected). Then rerun i6 on seats, with predictions first.
  2. Move i6's ride so that it ends inside 29044, or so that the leg does not cross 29044's end.
     That is a scenario change, and the incident then happens on seats as written.
- Issue 230 (the batch's lane-change refusal) is a separate matter. The batch matched the ride's
  start to 39718, the same lanelet SSv2 jumps onto. It should be checked against SSv2's matching
  when 230 is ported.

## Decision and plan (2026-12-02; the user's decision, relayed by 133)

Both: fix the fork and reroute i6.

1. Fork fix, on scenario_simulator_v2's `managed-ego-unforked`. The lanelet-transition refinement
   moves an entity only onto a lanelet that follows its current one (a successor, or connected
   along the route). Otherwise the pose stays where the map-frame step put it. A red test comes
   first, reproducing this issue's numbers: the end of 29044, an overshoot of 0.317 m, no jump to
   39718. Then the scensim pin bump (and any component `deps/` pin of SSv2), one gate, and a
   push only after 133's go.
2. (Dropped the same day, below: i6 keeps its route.)
3. Then i6 rerun on seats on the fixed pin. Its predictions go to the NAS before the run, and
   it is scored as written. One prediction names the step past 29044's end: no jump, and the
   pose stays continuous.

**i6 keeps its route (the user's choice, 2026-12-02, relayed by 133).** Town01's routing graph
(the lanelets' shared bound nodes) gives 29044 no successor at all: it is a dead end, and the
ride's second vertex (`cyclist_turn`, scripts/demo_town01_sites.yaml) is its end, at the
junction's entry. Every straight-through leg therefore crosses that end. The two reroutes:

- (a) End the ride before 29044's end. The cyclist then stops at the junction's entry, in the
  ego's right-turn path. That changes the incident: i6 is the pass on the ego's inside
  (roadmaps 042 and 077).
- (b) Move the line into the ego's lane 28958, which has a straight successor (39961). The
  margin to the ego falls to about 0.1 m, the overlap roadmap 077 moved the line to avoid.

With the fork fix, a step past 29044's end stays in the map frame, so the route is safe as it
is.

**The fork fix and what it changes (139, 2026-12-02).** On the fork, `updatePositionForLaneletTransition`
refines only onto a successor of the current lanelet, which is stricter than "or connected
along the route" (accepted by 133). So wherever a FollowTrajectory step crosses a lanelet's end
onto a lanelet that is not its successor (an adjacent lane, say), the pose now stays where the
map-frame step put it, instead of snapping onto that lanelet at the overshoot. Any other scenario
that relied on the snap would show in the pin bump's gate, the T3 compare and the i6 rerun. The
fork's traffic_simulator tests reproduce this issue on a synthetic map of the same geometry (not
the Town01 map, which is LGPL): before the fix, the step was refined to (101.737, -190.688).

**The i6 rerun, scored (2026-12-02).** On scensim main b544a870, with the SSv2 fork at b57db6cd,
118 reran i6 on seats, and it passed. The cyclist's SSv2 step is at most 0.375 m for the whole
ride, the step past 29044's end included. There the pose is 0.0002 m off the leg's line, 231 m
from 39718's start. The ride reaches its last vertex, and i6_ride's completion, i6_end and the
delete run. The predictions were written before the run (J1, J3 and J4 held; J2 missed its
step count by 3 because the stop took longer than allowed). Their scores are in
batch-executor.md section 13. This issue is fixed on seats; the batch's side of i6 is issue 230.
