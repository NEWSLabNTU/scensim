# 219: SSv2 maps a SpeedAction's dynamicsDimension time/distance to LONGITUDINAL_ACCELERATION; the batch differs

**Status:** confirmed on seats and copied by the batch, 2026-11-30 (139): SSv2 takes a time or
distance dimension's value as an acceleration. Raising it on our SSv2 fork is open (the user's
decision, with 092 K2.3's SpeedProfileAction epsilon quirk). **Severity:** low today: no scenario in our projects has a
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

## The seats check (2026-11-30, 139)

`scenarios/projects/k219_speed_dimension`: three default vehicles at rest (Performance
maxAcceleration 3), each given at 1 s a linear SpeedAction to 5 m/s: `tim` time 4, `dis` distance
1, `rat` rate 1 (the control). Predictions were written before the run with both readings' exact
batch traces (NAS `219-speed-dimension/139`: PREDICTIONS_prerun.md, SCORED.md, the run).
Seats run 2026-11-30T21-52-48_k219_speed_dimension_r0, every frame (397):

| vehicle | the reading above, max | the batch's old reading, max | completeState |
|---|---|---|---|
| tim (time 4) | 0.000 cm | 583 cm | 2.75 s (4 m/s^2 clamped to 3: 5 m/s in 1.7 s, not 4 s) |
| dis (distance 1) | 0.001 cm | 608 cm | 6.10 s (1 m/s^2, as `rat`) |
| rat (rate 1) | 0.000 cm | 0.000 cm | 6.10 s |

The reading holds. The batch now takes every dimension's value as the rate
(`storyboard.SpeedAction`), held to that run by `test_speed_dimension` (data/
seats_k219_speed_dimension.json): every frame within 5 cm and 0.01 rad, each completion on
seats' tick. A step SpeedAction is unchanged in effect (the step sets the speed whatever the
value); one with a distance dimension now also sets the speed, as SSv2's STEP does, where the
batch set only the target.

## Left open

Whether to raise it against our SSv2 fork is the user's decision, with the SpeedProfileAction
epsilon quirk (092's K2.3).
