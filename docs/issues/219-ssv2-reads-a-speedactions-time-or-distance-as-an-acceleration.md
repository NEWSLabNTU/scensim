# 219: SSv2 maps a SpeedAction's dynamicsDimension time/distance to LONGITUDINAL_ACCELERATION; the batch differs

> The testing-framework studies named here (`scenarios/projects/k219_speed_dimension`) are in
> [NEWSLabNTU/2026-scensim-testing-studies](https://github.com/NEWSLabNTU/2026-scensim-testing-studies)
> (private) since #134, at the same paths.

**Status:** fixed in our SSv2 fork, the batch following it (139, 2026-12-03): scenario_simulator_v2
f8f3a1a4 (branch issue-219-speed-dimension, one commit on managed-ego-unforked b0fc6569) maps
`time` to TIME, takes `continuous` on the time path, and refuses a non-step SpeedAction over a
distance; the user sends the upstream pull request (that commit). Found and confirmed on seats
2026-11-30 (139): SSv2 took a time or distance dimension's value as an acceleration.
**Severity:** low: no generated or hand-written scenario of ours has a non-step SpeedAction over
a time or distance but k219/k220 (below). **Found:** 2026-11-30, 139, reading SSv2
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

## The fix (2026-12-03, 139; the user's decision through 133)

### The fork: scenario_simulator_v2 f8f3a1a4

One commit on managed-ego-unforked b0fc6569, which fast-forwards to it when this lands; it is
the commit for the user's upstream pull request.

- `DynamicsDimension` maps `time` to `speed_change::Constraint::Type::TIME`.
- `TransitionDynamics` refuses a non-step SpeedAction over a distance with a SyntaxError when
  the scenario is read (`SpeedAction`'s constructor converts it): "SpeedAction with
  dynamicsShape linear and dynamicsDimension distance is not supported: traffic_simulator has no
  speed change over a distance. Use dynamicsDimension rate or time." traffic_simulator has no
  distance constraint (its `@todo Add DISTANCE constraint type`); a constant rate
  (v_t^2 - v_0^2) / 2d is one reading of OpenSCENARIO's linear-over-distance and speed linear in
  the distance travelled another, so the fork does not pick one. A step over a distance is still
  a step (a step reaches its target at once; it goes to the entity as TIME 0).
- `EntityBase`'s time path takes `continuous` as the acceleration path does. Mapping `time` to
  TIME alone was not safe: the time path dropped `continuous`, so an absolute target (a
  SpeedAction's is continuous) was released once reached, after which a default vehicle drives
  at its lane's speed limit, and a continuous relative target was refused ("continuous = true
  is not allowed with time constraint"). This repository's scenarios (every .xosc and .yaml,
  the SSv2 submodule's included) have 277 step SpeedActions over a time to an absolute target
  and two to a continuous relative one (scensim_study_scenarios gap/town01_truck_pass, SSv2's
  relative_target_speed.yaml): all would have changed or failed. Now a step over a time is the same
  as a step at a rate (upstream's own cpp_mock_scenarios `request_speed_change_step` runs the
  two side by side with continuous true and expects the same), a linear change over a time is
  the constant-acceleration change at (target - speed) / time from the speed at its start and
  holds its target, a continuous relative step over a time is taken, and a continuous relative
  AUTO change over a time is still refused. SpeedProfileAction passes continuous false with a
  time, so it is unchanged.

Tests, red first: `test_transition_dynamics` (openscenario_interpreter: time is TIME, a
non-step distance is a SyntaxError, a step over a distance is a step) failed 2 of 4 on
b0fc6569; `test_speed_change_constraint` (traffic_simulator: a step over a time holds a
continuous target and releases an ordinary one, a linear change over a time holds its target, a
continuous relative step over a time is taken, the AUTO one refused) failed 3 of 5. All pass on
f8f3a1a4, with traffic_simulator's other gtest binaries; built CPU-only on 139
(`--packages-up-to openscenario_interpreter traffic_simulator`).

### The batch

`storyboard.SpeedAction` follows the fork's three rules: a linear (or cubic, LINEAR in SSv2)
change over a time is the rate change at (target - speed) / time, per slot from the speed at the
action's start, a time at most machine epsilon is a step; a non-step change over a distance is
refused when compiled, with SSv2's text; a step over a distance is a step.
`test_speed_dimension_fork` holds these on copies of the scenarios (tim over 4 s equals tim at
1.25 m/s^2 every frame; over no time equals a step; the refusal; a step over a distance equals
a step over no time); 3 of its 4 failed before the port.

### What changes behaviour

Only non-step SpeedActions over a time or a distance (steps are byte-identical by the
continuous rule above). Ours: the k219_speed_dimension project; SSv2's own example
`openscenario_interpreter/example/lane_change.xosc` (two linear SpeedActions over time 0: they
were accelerations of 0, so the vehicle never accelerated; now each is a step) and its
test_runner scenarios `Event.Priority.skip`, `.parallel` and `.override` (linear over time 2,
3 and 10). No generator of ours writes a time or distance dimension other than step over time 0.

### The scenarios, and which records ran on the old reading

Do not compare a k219/k220 record from before the fix with one after it.

- `k219_speed_dimension.xosc` keeps `tim` (linear over time 4: now 1.25 m/s^2, before 4 clamped
  to 3) and `rat` (rate 1); `dis` moved out. Its seats run 2026-11-30T21-52-48_k219_speed_dimension_r0
  (139, SSv2 bacd9865; `data/seats_k219_speed_dimension.json`, NAS `219-speed-dimension/139`)
  ran on the old reading: its tim and dis are no reference for the fork, its rat still is
  (`test_speed_dimension` holds only rat to it now).
- `k219_speed_distance.xosc` (new) is `dis` alone, an expected refusal: the fork's SyntaxError,
  and the batch's CompileError with the same text (`test_speed_dimension`).
- The k220 variants (issue 220's forcing set; seats runs on 118, SSv2 bacd9865,
  2026-12-01T17-13-37_k220_tim_minjerk_m1p5_r0, 2026-12-01T17-13-56_k220_tim_maxjerk_m1_r0,
  2026-12-01T17-14-12_k220_tim_maxspeed_4_step_r0; `data/seats_k220_forcing.json`) drop `dis`,
  and `tim`'s linear SpeedAction in maxjerk and minjerk is now rate 4: it was time 4, which that
  SSv2 read as acceleration 4, so the records stay valid references (their xosc_sha256 is of
  the files as run). `test_out_of_range`'s jerk test makes the same swap in its copy of k219.

## Left open

- The k219_speed_dimension seats run on the fork, for `tim` over 4 s on seats (the batch holds
  it to its rate equivalent until then); it waits for a free GPU.
- The SpeedProfileAction epsilon quirk (092's K2.3) is not part of this fix.
