# 220: SSv2's out-of-range job on every spawned vehicle is not in the batch

**Status:** open; the batch's port is built and held (branch job-220-out-of-range) until a seats
run confirms SSv2 errors as read (133, 2026-12-01). **Severity:** medium: it can turn any default
vehicle's run into an error, so the batch's verdict differs from SSv2's where it fires; today it
fires on none of our seats rows (below). **Found:** 2026-12-01, 139, reading isBlind's scenarios
(SSv2 bacd986517a1729e31d7542cef6dcf48209da742). Assigned: 139.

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

## To do

1. A seats run (Isaac or CARLA, GPU) of k219_speed_dimension's `tim` with `maxJerk` 1.5 (its
   linear SpeedAction sets the acceleration to 4, the planner clamps it to the Performance's 3 in
   the same update: a status jerk of -20 m/s^3), predicted first: SSv2 errors (InternalError) on
   that tick. A control in range (maxJerk 100) must not error.
2. The port's test asserts that erroring tick from the seats run (speed, acceleration, jerk
   order; 0.01; POST_UPDATE timing), then it lands.
