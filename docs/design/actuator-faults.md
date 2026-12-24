# Actuator faults: `scensim.fault` for the drive unit, the brakes and the steering (built)

**Ruling (the user, 2026-12-07): scope A** (section 7): all five kinds on Isaac and the batch, and
on CARLA all but per-axle and per-wheel brake loss, at the control and named approximations. An
implementation plan, approved by 133, is [actuator-faults-plan.md](actuator-faults-plan.md).

Issue #196, the follow-up to [sensor faults](sensor-faults.md) (#198, built). The user deferred it
on 2026-12-06 ("later") and chose its scope on 2026-12-07. This document lays out the faults, where
each one acts on each simulator, and the scope options the user chose from.

A sensor fault holds back a measurement. An actuator fault changes what the car does with a
command: the drive unit gives less torque or will not let go, a brake circuit loses pressure, the
steering stops following. The path into the car is the sensor faults' path, unchanged up to the
vehicle side:

```
SSv2 CustomCommandAction scensim.fault ─> scensim.fault ─> relay ─> agent ─> /scensim/vehicle/fault
                                                                              (Fault.srv)
   CARLA: acb's FaultGate, on the control acb sends CARLA
   Isaac: aib's FaultGate, into sim_vehicle_ecu's step
   batch: scensim_batch.faults, into sim_vehicle_ecu's step_batch
```

## 1. What exists today (read at scensim main e528f385, ECU f9c3dac5, aib c18db9b6, acb 7d035623)

| Where | What it has |
|---|---|
| sim_vehicle_ecu `Ecu.step` (`ecu.py` 43-69) | per physics step: the steering (`actuators.steer`: clamp, lag, rate limit), the estimator, ESC, then the powertrain's `torques`, which returns `Actuation(drive[4] N m, brake[4] N m, tire_angle rad)`. A `Degraded(tc_off, abs_off)` (`powertrain.py` 137) turns TC, ABS and ESC off for a missing sensor (#198). No actuator failure, derating or stuck state anywhere |
| its EV powertrain (`powertrain.py` 269-385) | the motor request clamped to its envelope, a torque lag, `delivered *= esc.motor_factor`, TC, the friction brake's dead time and per-axle pressure lag, per-wheel ABS, `brake = min(pressure * factor, max_brake_torque)` |
| its batch (`ev_batch.py` 376-675) | the same per slot; returns `{"drive": [N,4], "brake": [N,4], "tire_angle": [N]}`; the degraded flags in `debug` |
| aib (`isaac/vehicle.py` 438-480) | `apply` runs the ECU (`step_ecu`), `actuate` writes per-wheel drive, brake and steer to PhysX. The FaultGate (`fault.py`) masks the ECU's sensors (`ecu_mask`) |
| acb (`vehicle_control.rs` 1568-1799, 2070-2093) | does not run the ECU: CARLA's physics drives the car. Autoware's command becomes CARLA's `VehicleControl` (throttle, brake, steer, hand brake, gear) through the pedal map, the steering dynamics and the pedal lag, sent by `send_control` (synchronously under lockstep). No per-wheel torque reaches CARLA |
| CARLA's physics control | per-wheel `max_brake_torque`, the engine's `torque_curve`, `max_steer_angle`, written by acb's `vehicle_physics` and **re-applied every frame by its Keeper**, whose drift check ends the run (exit 4) on any difference from the spec |
| Fault.srv (`sim_vehicle_interfaces`) | `id`, `kind`, `sensor`, `duration_s` → `applied`, `reason`, `onset_sim_ns`, `end_sim_ns`. No value field; both gates take `sensor_dropout` only |
| scensim_batch (`core.py` 611-640) | `component.step_batch(commands, sensors, dt)` then `backend.apply(act)`; `SlotFaults` holds per-slot windows |

## 2. The faults

Each is asked for as sensor faults are, for a duration, from the frame it is asked on: it covers
what is applied in (t, t + d].

| Kind | Target | Parameter | What it does |
|---|---|---|---|
| `drive_loss` | `drive` | `remaining` ∈ [0, 1), default 0 | the drive unit delivers `remaining` of the torque it would (both drive and regen): a motor or inverter fault |
| `drive_stuck` | `drive` | none | the drive request holds the value it had at onset (a stuck accelerator): drive torque keeps coming whatever the command says, braking still works |
| `brake_loss` | `brake` (all), `brake.front`, `brake.rear` (an axle circuit), or `brake.<fl\|fr\|rl\|rr>` | `remaining` ∈ [0, 1), default 0 | that circuit's brake torque is `remaining` of what it would be |
| `steer_stuck` | `steering` | none | the tire angle holds its value at onset |
| `steer_assist_loss` | `steering` | `rate` ∈ (0, 1), default 0.2 | the steering follows at `rate` of its rate limit. **Invented**: our steering tracks an angle and has no torque model, so a lost assist can only be a slower actuator; the default is ours, not measured |

A value that a kind does not take, or one out of range, is refused by name. A second fault on a
target already faulted is refused, as for sensors.

**The ECU's answer (Isaac and the batch).** The brake module knows when a circuit loses pressure,
as it knows a sensor is missing (#198's degraded mode). Following that:

- `brake_loss` on any circuit: ESC off (it cannot brake a wheel it has lost), ABS kept on the healthy
  channels. `debug["degraded"]` gains `brake_loss`.
- `drive_loss` and `drive_stuck`: TC off (it acts through the motor), ESC kept (it brakes). Gains
  `drive_loss` / `drive_stuck`.
- steering faults: ESC kept; gains `steer_fault`.

These are the plan's choices, chosen to mirror #198's rule (a function off whose actuator or sensor it
lacks). They are not taken from a real brake module, and the design says so where it is used.

## 3. Where each one acts

**Isaac and the batch: in the ECU.** `Ecu.step` and `step_batch` take an `ActuatorFaults` input
beside the sensors (per slot in the batch): `drive_factor`, `drive_hold` (with the held request),
`brake_factor[4]`, `steer_hold` (with the held angle), `steer_rate_factor`. The powertrain applies
them where each actuator is modelled (the delivered torque, the per-axle pressure, the steering's
rate limit), so the ECU's own controllers see the fault and its degraded mode follows, and the
scalar and batch forms stay one model (the #198 rule). Alternative, not recommended: mask aib's
`Actuation` after the ECU (`vehicle.py` 463-471). Cheaper, but the ECU would keep controlling a
wheel it no longer has, and the batch would need its own copy.

- aib: the FaultGate learns the actuator targets when the car runs the shipped ECU (as `ecu.*`), and
  hands their window per step to `step_ecu`. `affected` counts ECU steps (240 Hz).
- batch: `scensim_batch.faults` gains the kinds, the storyboard's `SensorFaultAction` becomes a
  `FaultAction`, and `core.before_physics` passes the slot's `ActuatorFaults` to `step_batch`.
  `affected` counts steps. The point mass sums per-wheel torque (`pointmass.py` 56-63), so a
  per-wheel brake loss there is a whole-car loss; the articulation and PhysX engines keep it per wheel.
  As built (PR 6): `SlotFaults` keeps a window per (kind, target) and slot, with its value per
  slot (a `$parameter` may differ between slots; the kind, target and entity may not). A step
  is applied at the time it steps to, ctx.t + dt, as aib's gate counts its ECU steps, so the
  window covers the steps in (onset, onset + duration], the first after the tick that started
  the action; a test checks the batch against aib's gate step for step. A step no slot's window
  holds gets no faults dict, and a component whose `step_batch` (or a LoopBatch's `step`) takes
  no `faults=` is refused by name at the start of a run whose scenario has an actuator fault.
  Two windows on one wheel or field at once take the smaller factor (seats refuses the second).

**CARLA: on the control acb sends.** CARLA has one throttle, one brake and one steer, and acb's
Keeper re-applies the spec's physics every frame and ends the run on drift, so a fault cannot change
the physics control without teaching the Keeper that a fault is expected. On the control, in
`apply_control_command` before `send_control` (so both the free and the lockstep paths):

| Kind | On CARLA |
|---|---|
| `drive_loss` | throttle × `remaining` (CARLA's engine torque follows the throttle; regen does not exist there) |
| `drive_stuck` | throttle held at its onset value |
| `brake_loss` on `brake` | brake × `remaining` |
| `brake_loss` on an axle or a wheel | **refused by name on CARLA** in option A; option C below implements it through the physics control |
| `steer_stuck` | steer held at its onset value |
| `steer_assist_loss` | acb's steering dynamics (`SteerDynamics`) at `rate` of its rate |

`affected` counts the window's frames by sim time, frames acb's main loop skipped included (#370). The CARLA forms are approximations of the same faults, named as such in
the record (`faults[i].approximation`), and an acceptance compares the two simulators qualitatively,
not frame for frame.

What CARLA ran trails the window by one frame (#370): CARLA runs a control in the tick after acb
sends it, so in the truth's `control` a fault shows over the window moved one step later,
(onset + step, end + step]. The world pauses while a fault is asked and then catches up faster
than real time, so Autoware's command for the window's first frame can arrive after acb has
taken the next one. acb then sends the last control again through the gate after that frame's
spin, and does the same at the window's end. Before that fix the fault showed from the window's
third frame.

## 4. Interfaces

- **Fault.srv** gains `float64 value` (NaN when the kind takes none) and its `sensor` field is read as
  the target. A kind without a value (`sensor_dropout`, `drive_stuck`, `steer_stuck`) ignores
  `value` on the wire: an agent that sends none leaves ROS's 0.0 there, and both gates take the
  fault as asked. The line refuses it instead (`remaining=`, `rate=` or `value=` on those kinds,
  `rate=` on `drive_loss`, `remaining=` on `steer_assist_loss`), so nothing a user writes is
  silently ignored. That changes the service's type: every pin that carries sim_vehicle_interfaces moves at
  once (autoware_sim_vehicle, acb, aib, scensim_carla_world, scensim_isaac_world, scensim), as #198's did.
- **The line** (`scensim_sampler.fault_line`, one parser): `drive_loss entity=ego target=drive
  remaining=0.3 duration=2`, `steer_stuck entity=ego target=steering duration=1`. `sensor=` stays
  the sensor faults' key; actuator kinds take `target=`. A parameter is `key=$name` only, as for
  sensor faults ([sensor-faults.md](sensor-faults.md) section 2, scensim #253): the kind cannot
  be a parameter, and one parameter cannot stand for several words.
- **The record**: result.json's `faults` entries gain `value` and, on CARLA, `approximation`;
  `fault_refused` as today.
- **The protocol, the relay and the agent**: unchanged apart from the arguments they pass through.
  As built (PR 6): the agent protocol's `sensor_fault` keeps its name and gains `value`, a
  finite number or `null` (JSON has no NaN; `scensim.fault`'s NaN goes out as `null`, and the
  agent sets NaN in Fault.srv for it). An `on_sensor_fault` hook without `value=` (an agent
  written for #198) is refused a fault with a value, by name, rather than apply it without its
  parameter. The vehicle side's done record (acb's adds `kind`, `value` and `approximation`)
  comes back through the agent's `sensor_faults_done` into the relay's ledger, and result.json's
  `faults` entries all have `value` and `approximation`, `null` where they do not apply
  (`docs/reference/results-and-logs.md`).

## 5. Acceptance (a sketch; predictions are written when the scope is chosen)

Per kind, on a straight Town01 run under lockstep, as #198's runs: the fault is applied; its window
is exact in frames (CARLA) or ECU steps (Isaac); its effect shows in the truth (deceleration with a
brake loss against the same run without, the tire angle held, the speed held up with a stuck
drive); it repeats over three runs; a refused kind or target is `fault_refused` with the reason. On
the batch: the per-slot factors over exactly the window's steps, and parity of onset with seats.
Isaac's degraded flags show in the ECU's debug for the window.

## 6. Repositories and size (rough)

| Repo | Work |
|---|---|
| sim_vehicle_ecu | `ActuatorFaults`, the powertrain's and steering's use of it, scalar and batch, the degraded flags; ~250 lines + tests |
| autoware_sim_vehicle | `Fault.srv` `value`; ~10 |
| aib | the gate's targets, the window into `step_ecu`; ~120 + tests |
| acb | the gate's targets, the control-level faults, the record's approximation; ~250 Rust + tests |
| scensim | the line, the batch's `FaultAction` and `ActuatorFaults`, the record, docs; ~300 + tests |

## 7. Scope options

**A. The ECU's faults on all three, CARLA at the control.** All five kinds on Isaac and the batch;
on CARLA all but per-axle and per-wheel brake loss (refused by name). About five PRs and one pin move
in each repository, roughly as #198 (3-4 days of work, then the acceptance under the GPU rule).

**B. Isaac and the batch only.** The ECU's faults where the ECU drives; CARLA refuses every actuator
fault by name. Smaller (no acb work), and nothing approximated; the campaigns that run on CARLA get none.

**C. A, plus per-wheel brake loss on CARLA.** Through the physics control: the fault writes the
wheel's `max_brake_torque` × `remaining` for its window, and the Keeper takes the faulted spec as
expected for that window (its drift check otherwise ends the run). Adds the Keeper change and its
tests to acb (about a day); the only kind that changes CARLA's physics mid-run.

## 8. Risks

- The ECU's degraded answers in section 2 are ours, not a real module's. A campaign that depends on
  them should say so.
- `steer_assist_loss` is a slower actuator, not a heavier steering wheel; without a driver model there
  is nothing heavier to feel.
- On CARLA, throttle × `remaining` is not torque × `remaining` (the engine's curve and gear sit in
  between); the record names it an approximation.
- Fault.srv's change moves pins in six repositories at once, as #198's did; the order is the same
  (components first, pins after, check_pins exact).
