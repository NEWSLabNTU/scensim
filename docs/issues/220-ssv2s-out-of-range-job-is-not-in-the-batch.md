# 220: SSv2's out-of-range job on every spawned vehicle is not in the batch

> The testing-framework studies named here (`scenarios/projects/k219_speed_dimension`) are in
> [NEWSLabNTU/2026-scensim-testing-studies](https://github.com/NEWSLabNTU/2026-scensim-testing-studies)
> (private) since #134, at the same paths.

**Status:** fixed in the batch, confirmed on seats (2026-12-01): the port ends a slot on the same
check, value and frame as SSv2 in all three runs of a forcing set. **Severity:** medium: it can turn
any default vehicle's run into an error, so the batch's verdict differs from SSv2's where it fires;
today it fires on none of our seats rows (below). **Found:** 2026-12-01, 139, reading isBlind's
scenarios (SSv2 bacd986517a1729e31d7542cef6dcf48209da742). Assigned: 139.

## What SSv2 does (as read)

An entity an Init TeleportAction spawns goes through AddEntityAction (openscenario_interpreter
`teleport_action.cpp` 55-56), which arms `activateOutOfRangeJob` (`add_entity_action.cpp` 96,
`simulator_core.hpp` 671-682) with the vehicle's Performance and its controller's `minJerk` and
`maxJerk` (lowest and highest double when absent). Every POST_UPDATE the job checks, in this
order and each within 0.01 (traffic_simulator `entity_base.cpp` 687-726): the speed
(`getCurrentTwist().linear.x`) in [-maxSpeed, maxSpeed], the acceleration
(`getCurrentAccel().linear.x`) in [-maxDeceleration, maxAcceleration], the jerk (the status's
`getLinearJerk()`) in [minJerk, maxJerk]. A violation throws a SpecificationViolation, which the
interpreter does not catch by name: its last handler (`std::exception`) makes it a junit Error,
"InternalError" (`openscenario_interpreter.hpp`).

## The batch

Nothing of it, for any vehicle. The port (`BatchRun._out_of_range`) runs it on every default
vehicle on the planner's speed, acceleration and jerk, ends the slot as an error naming the
entity, the quantity, the value and the range, on the tick SSv2 would throw; on a device's lazy
tick it sets the outcome on the device and writes the message at the next eager one (no host
sync added). Compile takes `minJerk` and `maxJerk` on a default vehicle's controller.

## Where it fires

The twelve seats runs with truth (K2.4, K13, K10, K12) replay identically with and without the
port: it fires on none of them. The planner clamps the speed and acceleration to the Performance
(batch-executor.md section 2), so in practice only a jerk range, or a step SpeedAction beyond
maxSpeed, can fire it.

## On seats (2026-12-01, host 118, scensim 0f8650e2, CARLA 0.9.16)

**The first pair did not fire, and could not.** `tim` with `maxJerk` 1.5, and a control with 100:
both passed, and their poses were identical to the 219 run.

- The status jerk is the planner's: behavior_tree_plugin `action_node.cpp` 422-435 and 517-530
  write it from `longitudinal_speed_planning.cpp` 101-105, `timeDerivative` after the clamp. The
  batch's `veh.jerk` is the same quantity (`npc.dynamic_states`).
- That jerk is never positive on this trace. It is 0 at 1.00 (the SpeedAction's
  `setLinearAcceleration` bypasses the planner), -20 at 1.05, then -40 and -20 at 2.70 and 2.75.
- So an upper bound could not fire: the -20 reading above stands, and the case picked the wrong
  bound.

**The forcing set** (predictions written first) did fire. Each file is in
`scenarios/projects/k219_speed_dimension/scenarios/`:

| file | SSv2 (junit) | frame |
|---|---|---|
| `k220_tim_minjerk_m1p5.xosc` (minJerk -1.5) | jerk -20 out of [-1.5, max] | tim_speed's start |
| `k220_tim_maxjerk_m1.xosc` (maxJerk -1) | jerk 0 out of [-max, -1] | the first update, before any timed transition |
| `k220_tim_maxspeed_4_step.xosc` (Performance maxSpeed 4, a step SpeedAction to 5) | acceleration -20 out of [-8, 3] (line 712), not the speed | the step's frame |

A step SpeedAction sets the velocity directly (`entity_base.cpp` 262-264, no Performance clamp).
The planner then takes it to the Performance's 4 m/s in one step, so the acceleration check fires
and the speed check passes.

The batch matches all three in check, value and frame. `test_out_of_range.py`'s
TheForcingSetAsSeats asserts it against the seats messages (`data/seats_k220_forcing.json`). With
the port disabled, all three tests fail.

## To do

AddEntityAction (092 section 13) arms this job for an entity it adds. Add's commit lands after
this one, or states the dependency.
