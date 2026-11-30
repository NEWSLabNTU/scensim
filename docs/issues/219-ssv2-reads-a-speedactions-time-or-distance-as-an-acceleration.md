# 219: SSv2 maps a SpeedAction's dynamicsDimension time/distance to LONGITUDINAL_ACCELERATION; the batch differs

**Status:** open, suspected: read from SSv2's code, not yet checked on seats (filed by 139; number
from 133, 2026-11-30). Its seats check, then the batch's fix or the reading's correction, follow
092 K2.3's SpeedProfileAction. **Severity:** low today: no scenario in our projects has a
non-step SpeedAction with a time or distance dimension. **Found:** 2026-11-30, 139, reading SSv2
(bacd986517a1729e31d7542cef6dcf48209da742) for the SpeedProfileAction port.

## What SSv2 does (as read)

A SpeedAction hands its dynamics to the entity as a `traffic_simulator::speed_change::Constraint`
(openscenario_interpreter `src/syntax/speed_action.cpp` 122-140:
`static_cast<traffic_simulator::speed_change::Constraint>(speed_action_dynamics)`). That cast
(`include/openscenario_interpreter/syntax/transition_dynamics.hpp` 47-52) takes the type from
`DynamicsDimension` and the value from the dynamics' `value`. `DynamicsDimension`'s conversion
(`include/openscenario_interpreter/syntax/dynamics_dimension.hpp` 61-69) maps only `rate` to
`LONGITUDINAL_ACCELERATION`; `time` and `distance` fall to `default: return {};`, which
value-initializes the enum to its first member, and that member is `LONGITUDINAL_ACCELERATION`
(traffic_simulator `include/traffic_simulator/data_type/speed_change.hpp` 36-41: the order is
`LONGITUDINAL_ACCELERATION`, `TIME`, `NONE`).

So a SpeedAction with `dynamicsShape="linear" dynamicsDimension="time" value="6"` reaches the
entity as a constant acceleration of 6 m/s^2, not as a change over 6 s; one with
`dynamicsDimension="distance" value="20"` as 20 m/s^2. The interpreter's SpeedProfileAction does
not go through this cast: it builds its `TIME`, `LONGITUDINAL_ACCELERATION` or `NONE` constraint
itself (`src/syntax/speed_profile_action.cpp` 64-90), which is how a time-constrained ramp exists
in SSv2 at all.

## What the batch does

`scensim_batch.storyboard.SpeedAction` (storyboard.py 652 on; its module docstring says the same)
takes a time dimension as a change over that time, rate `(target - v) / time` (684-691), and a
distance dimension as `Constraint::Type::NONE`, the target only (681). Both differ from the reading
above for a non-step shape.

## Who is affected

A step SpeedAction is not: STEP sets the speed and the target at once whatever the constraint's
value (traffic_simulator `entity_base.cpp`, the STEP branches of
`requestSpeedChangeWithConstantAcceleration`), and the absolute target is continuous
(speed_action.cpp 128), so it holds; the batch's step does the same. That is why K2.4's lead holds
its 4 m/s on both sides. In our projects every SpeedAction with a time or distance dimension is a
step (27 uses in 18 scenarios, all `dynamicsShape="step" dynamicsDimension="time"`, most of them
`value="0"`), so no current scenario reaches the difference. A sampled or hand-written scenario
with a linear, cubic or sinusoidal time or distance SpeedAction would.

## To do

1. A seats run (CARLA, a default vehicle, a linear SpeedAction with a time dimension, and one with
   a distance dimension) whose speed trace says which reading holds, with the prediction written
   before the run.
2. Then the batch copies what seats shows (parity, even where SSv2 looks wrong), with a test
   against that run, or this file records why the reading was wrong.
3. Whether to raise it against our SSv2 fork is the user's decision, with the SpeedProfileAction
   epsilon quirk (092's K2.3).
