# 225: the batch's FollowTrajectory on a pedestrian reaches speed faster than SSv2's

**Status:** the start fixed in 1f44b239 (243, 2026-12-01): SSv2 starts the action from the
walker's stale status time, not a faster speed-up, and the batch now does the same. Open: on
the slow legs the batch's walker runs about one step behind SSv2's (3 mm at 78.50 s, below),
which still moves freespace's lateral flip at 78.50 by one step. Recorded, not covered: a
vehicle idling off every lanelet (below).
**Severity:** medium: a walker on a timed trajectory is up to a second ahead of SSv2's in the
batch, so any condition on it can fire early. **Found:** 2026-12-01, 139, checking 092's
freespace replay pairing (133). Assigned: 243 (from 139, 2026-12-01).

## What was measured

The run: `town01_pedestrian` on CARLA 0.9.16, host 118, scensim 0f8650e2,
2026-12-01T17-09-13_town01_pedestrian_r0. It was replayed in the batch with the seats ego
(`agreement_run.py --ego-from-truth`, S 249) at job-092-freespace 73640c43.

The walker `pedestrian_0` runs a FollowTrajectoryAction, `cross_north`: following mode
`position`, timing relative, vertices at times 0, 12, 40 and 52 s. The first leg is 8 m in 12 s,
0.667 m/s. It starts at SimulationTime > 1.

| | seats | batch |
|---|---|---|
| first step the walker moves | 23 | 21 (2 steps early) |
| lead over seats | - | grows to 0.693 m, then holds (about 1 s at 0.667 m/s) |
| by 77 s | - | 0.064 m |

Agreement over the run: max 0.693 m, rms 0.232 m. The ego and the two barriers are 0.0.

A 2-step early start alone would be 0.07 m. The rest of the 0.693 m comes from how fast the walker
gets up to the leg's speed: the batch's walker gets there sooner.

## Scope

092 K2.3 built and checked the FollowTrajectoryAction port against seats on vehicles only
(k23_follow_trajectory). The pedestrian's dynamics and its start, which tick and whether a
first-frame step, were not compared. SSv2 drives a pedestrian through its own behaviour tree,
with the pedestrian's behaviour parameters, not a vehicle's.

## Effect so far

092's freespace seats check. Of the five truth-value flips of its two freespace conditions,
three are on SSv2's documented pairing (224). The two that come from the walker's lateral position,
lateral < 0.3 at 13.10 and 78.50, are about 1 s early in the batch. Freespace's test keeps those
two as expected failures citing this issue; they come off when it is fixed.

After the fix (1f44b239, 2026-12-01; 139 measured, 243 the walker): the flip at 13.10 matches
seats, and its mark is off. The flip at 78.50 is still one step late. SSv2's lateral distance at
the 78.50 stamp is 0.302745 m (0.299373 at 78.45), rising 3.37 mm a step. The batch's walker is
3.0 mm behind SSv2's there (dy -3.13 to -2.91 mm over 77.8 to 79.4 s, dx 0; it walks at
0.0675 m/s, so about one step), and stays under 0.3 for one step more. Freespace keeps 78.50 as
an expected failure citing the residual (`test_the_lateral_flip_at_78_50_issue_225s_leg_residual`).
Whoever fixes the residual removes that mark in the same commit.

The residual's cause is open. It is within 0.5 mm on the first leg, peaks at 12.2 mm on the
second (22.2 s) and 6.2 mm on the third (54.9 s), and changes sign three times. It is the same
with Euclidean distance and the batch's lanelet distance, and z is offset alike on both sides.
An unchecked hypothesis: the timed controller lands one step late on a slow leg (the third is
3.5 m in 52 s). That would also fit walk_across's completion one step late
([issue 226](226-agreement-run-and-k23s-tests-read-a-completestate-stamp-a-step-apart.md)).

### The residual, located and parked (243, 2026-12-01; timeboxed, CPU only)

Where it starts. The port and SSv2 agree step for step, acceleration to 1e-3 m/s^2, until two
steps: 15.20 s on the second leg and 54.50 s on the third. At each, the port's controller picks
the acceleration one candidate below SSv2's (-0.112 against +0.038 m/s^2, and -0.225 against
-0.075). That one pick is the step of lag that moves freespace's 78.50 flip. Before each, the
only difference is about 0.2 mm in position and 0.0003 m/s in speed. On these slow legs the
candidate search is a near-tie, which a difference of about 1e-4 m/s flips.

Where that difference comes from. It is there from the first step of the first timed leg
(2.05 s): SSv2's first displacement is 0.0295 mm larger, a residual speed of about 0.0006 m/s
entering the leg. That speed is left by the one-second wait on the first vertex (1.05 to 2.00
s). SSv2's walker moves about 0.2 mm around the vertex it stands on in that second (its first
step +0.1875 mm in x, the direction of a zero vector), while the port's holds still. K2.3's
tracker showed the same, recorded then as unported and within tolerance.

What the controller saw. SSv2's first wait step is the top candidate, 0.15 m/s^2. The port's
controller (FollowWaypointController, checked branch for branch against
`follow_waypoint_controller.cpp` 413-505) picks 0 for any remaining distance under 0.5 mm with
about 1 s left, and needs at least 7.5 mm to pick 0.15. The untimed branch picks 0 as well.
The walker's published pose is on the vertex to 1e-6 m. So the distance SSv2 computed to the
vertex it stands on was at least 7.5 mm. The source is upstream of the controller, in
`distance_along_lanelet` for a pedestrian (`follow_trajectory.cpp` 172-216). It matches both
ends with the entity's bounding box and crosswalks included, along the direction of a zero
vector, then takes a longitudinal distance with adjacent and opposite lanelets. The port's
`lanelet_distance` leaves the bounding box out (a named difference). A start offset from the
spawn, the other candidate, does not fit: K2.3's tracker had the same 1.4e-8 m offset on both
sides and still only SSv2's moved.

Tried. Injecting the inferred residual speed (0.00058 to 0.0006 m/s) into the port at 2.05
moves the slow legs' peaks (5.5 to 15 mm) but does not remove them: the near-tie needs SSv2's
state to well under 1e-4 m/s.

Parked: matching it means SSv2's pedestrian distance chain run end to end (its bounding-box
matching on Town01's crosswalks), not one deterministic offset. Freespace's 78.50 flip stays an
expected failure (`test_the_lateral_flip_at_78_50_issue_225s_leg_residual`) for this reason:
the slow legs' near-tie, flipped by the wait's dither, whose distance source is unported.

## To do

1. Read SSv2's pedestrian path: the FollowTrajectory on a pedestrian, its behaviour parameters,
   the start tick. Predict the walker's first frames and its speed-up from that reading, then
   compare with this run's trace.
2. Port the difference. The test is this run's walker trace, within 5 cm every frame, and
   freespace's two marked flips passing.

## Taken over (243, 2026-12-01): the cause is SSv2's stale status time, not acceleration

### Predictions, before the replay

Sent to 133 before the CPU replay, between 17:35 (the replay's dump copied) and 17:38:50
(`replay.py` written), 2026-12-01 +08:00, as written. The replay runs follow_trajectory.py alone
on the cross_north vertices from (240, -138.5, yaw 1.5708) at speed 0, base 1.05, against
SSv2's "ssv2" y in the 118 gap trace over scenario time 1.05 to 20 s:

- P1: with status time 0.0, max |dy| < 1e-3 m, and the first step with |dy0| > 1e-3 m at scenario
  time 2.15 +- 0.05.
- P2: with status time 1.05 (the port as it stands), max |dy| = 0.693 +- 0.002 m.
- P3: no claim on matching SSv2's 0.2 mm x dither.

### Scored, strictly as written

- P1 **failed**: 0.0698 m, first move 2.25. My replay's base was 1.05, but the batch already
  starts the action at SSv2's evaluation time, 1.0000000000000142 (below), and I labelled each
  pose a step late.
- P2 **failed**: 0.659 m, from the same late labels. With the batch's labels the port gives
  0.693294 m, which is 139's measurement.
- P3: no claim.

Re-run after the scoring with the values the source gives (base 1.0000000000000142, status time
0.0, the batch's labels; post hoc, not a prediction): the first move is at 2.15 s, as SSv2's,
and max |dy| per leg is 0.0005 m (to the vertex at 14.0 s), 0.0122 m and 0.0062 m, against
0.693, 0.317 and 0.067 m with today's port. The residual on the two slow legs is for the red
test to settle.

### What SSv2 does (scenario_simulator_v2 bacd9865)

The two ramps are the same step for step; SSv2's starts 20 steps (1.0 s) later. In the gap
trace SSv2's walker dithers by about 0.2 mm from 1.05 s, closes linearly onto (240, -138.5) at
2.00 s and ramps from 2.05 s: the action drives the leg to the first vertex (relative time 0),
where the walker already stands, as if it had 1.0 s left.

- `API::startNpcLogic` starts the clock, then stamps every entity's status time with the
  scenario time, 0.0 (`api.cpp` 57-64, `entity_manager.cpp` 45-51).
- With no request a pedestrian runs FollowLane. Off every lanelet that is `stopEntity`
  (`pedestrian/follow_lane_action.cpp` 180-184), which sets the twist, the acceleration and
  the jerk, and no time (`action_node.cpp` 145-150). Neither `PedestrianEntity::onUpdate` nor
  `EntityBase::onUpdate` writes it (`pedestrian_entity.cpp` 295-312, `entity_base.cpp`
  141-149). The walker's status time is still 0.0 when its action starts.
- The action's remaining time to a vertex is `base_time + vertex.time - status.time`
  (`follow_trajectory.cpp` 269-270), with `base_time` the time the storyboard started it. Each
  update moves the status time by one step (560), and on reaching a timed vertex `base_time`
  becomes the status time (723-724), so the whole trajectory runs 1.0 s behind.
- The storyboard started it at 1.0000000000000142: SSv2's scenario time is a sum of 0.05 s
  steps less the sum at startNpcLogic, and `SimulationTime > 1` passes on the twentieth step.
  The context log reports each transition a step after its evaluation (1.050000000000015, and
  0.10000000000000142 for the Act's `> 0`); both values reproduce exactly. The batch copies this
  clock already (core.py, `clock - clock0`).

The batch builds the action's status with `time = start_time` (follow_trajectory.py,
FollowTrajectory; trajectories.py, start), so its remaining time to the first vertex is
DBL_EPSILON, it discards the vertex at once, and it leads SSv2 by 1.0 s, 0.693 m at 0.693 m/s.

Who else gets a stale time, by the writers of a status time (every one found):

| writer | time written | entities |
|---|---|---|
| spawn | the scenario time | all |
| `startNpcLogic` | the scenario time then, 0.0 | all |
| `calculateUpdatedEntityStatus` and `...InWorldFrame` (`action_node.cpp` 432, 524) | current + step | a pedestrian on a lanelet (FollowLane), WalkStraight, a vehicle's lane-following nodes |
| FollowTrajectory (`follow_trajectory.cpp` 560) | status + step | an entity on its trajectory |
| a simulator-driven entity, the ego (`entity_base.cpp` 736-739) | the current time | not NPCs |

Nothing else writes it: `stopEntity`, `stopAtCurrentPosition` (`entity_base.cpp` 729-734),
a teleport (`setStatus` copies the status, 591-599) and a step SpeedAction's velocity keep the
old time. So a pedestrian and a vehicle off every lanelet (the vehicle's FollowLane holds them
the same way, `vehicle/follow_lane_sequence/follow_lane_action.cpp` 90-95) keep the time of
their last writer, and an entity whose trajectory ended keeps the trajectory's last time. A
pedestrian on a lanelet is not stale, and in the batch it ends its slot as not ported.

**A known gap: a vehicle idling off every lanelet.** By the source it starts its action from a
stale time too. The batch does not model it: a default vehicle always starts from the start
time, and no test or regression row covers the case (none of 139's 12 regression rows has such
a vehicle before an action).

### The design (approved by 133)

- `FollowTrajectory` takes `status_time` apart from `start_time`: the status starts at
  `status_time` and `base_time` is still the start time. `step(t)` checks `t` against the
  action's own frame clock, not the status time.
- `Trajectories` keeps a status time per slot and entity for the entities it drives: 0.0 at
  startNpcLogic (BatchRun's reset), current + step on each step a writer above runs (a default
  vehicle lane-following on a lanelet), the action's last status time when a trajectory ends,
  and unchanged while an entity holds (a pedestrian off every lanelet, a default vehicle at
  rest off one). An action starts with `status_time` from it.
- Red tests, on branch 225-ped-fta (1d1c3b88), from `test/data/seats_225_pedestrian_stale_start.json`
  (the 118 run, 1.05 to 106.15 s):
  `test_follow_trajectory.StaleStatusTimeAgainstSSv2` (the scalar port: leg 1 within 1 mm, the
  first move on SSv2's frame, the whole crossing within 5 cm) and
  `test_follow_trajectory_executor.Issue225TheWalkersStaleStart` (BatchRun on the scenario:
  the same, and complete on SSv2's tick, 106.15 s). Both fail today, the second 2.4 mm off at
  1.15 s, where SSv2's walker has not moved.
- Copying this quirk, and raising it on our fork or not (the user's decision), is a row in 092's
  "SSv2 quirks copied for parity".

### The fix and its regression (1f44b239, 2026-12-01; gated as 518839ec)

Predicted before the runs (to 133): R1, 139's 12 regression rows "same" on every entity,
outcome and trigger; R2, the freespace run's walker "toward" (max 0.6933 to at most 0.013 m,
rms 0.2323 to at most 0.006 m), its other entities, outcome and triggers the same on main
62ee86e5 and the branch. Scored as written: R1 **held**. R2 **failed** on its triggers clause:
the walker went to max 0.0122 and rms 0.0047 m as predicted, but walk_across's completeState
moved from 19 steps early (main) to one step late (2123 against seats' 2122, agreement_run's
count). That step is [issue 226](226-agreement-run-and-k23s-tests-read-a-completestate-stamp-a-step-apart.md);
the tests here stay as they are until 226 decides.

The "2 steps early" above was SSv2's 0.2 mm dither while it reached the first vertex, read as a
start: the batch's walker starts 20 steps early, and the two ramps are the same.

