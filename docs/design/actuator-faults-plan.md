# Actuator faults: the implementation plan (#196)

For [actuator-faults.md](actuator-faults.md), scope A (the user, 2026-12-07). 133 approved this plan
on 2026-12-07 with four changes, folded in below: the landing route (section 1, as corrected), `value` as null in
result.json (R3), the held values' edges (E1, C2) and the no-fault twin's seed (section 3).

Every task is red first: the failing test lands before the change that makes it pass.

## 1. Landing route

#198's route. 133 first proposed #237's same-SHA fast-forward, then corrected it: component mains
sit behind merge queues that rebase, so a landed SHA is never the branch's.

1. Each component PR goes through its own merge queue, bottom-up: autoware_sim_vehicle,
   sim_vehicle_ecu, autoware_isaac_bridge, autoware_carla_bridge.
2. As each one lands, its dependants' `deps/` move to the landed SHA:
   - autoware_isaac_bridge and autoware_carla_bridge follow autoware_sim_vehicle and
     sim_vehicle_ecu;
   - scensim_isaac_world and scensim_carla_world follow them in turn, as pin-only PRs through
     their own queues.
3. scensim's branch pins every landed SHA.
4. A check_pins replica runs over every component's `deps/` against scensim's pins. #237 found that
   scensim_isaac_world's `deps/autoware_isaac_bridge` needed a move too.
5. The stack gate (`just gate`) runs on scensim's head, then scensim's PR goes into its queue.

## 2. Pull requests

**PR 1, autoware_sim_vehicle.** `Fault.srv` gains `float64 value`: the kind's parameter, NaN when the
kind takes none. For actuator kinds, `sensor` names the target. The red test is the contract test of
its fields.

**PR 2, sim_vehicle_ecu.**
- **E1 (red).** `ActuatorFaults` in signals, and `Ecu.step(..., faults)`. One test per kind:
  - `drive_loss` scales the delivered drive and the regen;
  - `drive_stuck` holds the request;
  - `brake_loss` scales a circuit's or a wheel's brake torque;
  - `steer_stuck` holds the tire angle;
  - `steer_assist_loss` scales the rate limit.

  For both holds, "held" is the value at the window's first step, and the hold is released exactly at
  its first step outside the window. A test changes the input inside the window and checks both edges.
  Values out of range are refused by name. With no fault, the output is bit-identical to today's.
- **E2 (red).** The degraded flags:
  - a brake loss turns ESC off and keeps ABS on the healthy channels;
  - a drive fault turns TC off;
  - a steering fault turns nothing off.

  They are tested alone and combined with a sensor fault.
- **E3 (red).** Batch parity: `step_batch(..., faults)` per slot, in EvBatch and LoopBatch, equals the
  scalar ECU to 1e-12, with windows that start and end on different steps in different slots.
- Green.

**PR 3, autoware_isaac_bridge.**
- **I1 (red).** The FaultGate takes the actuator kinds and targets when the car runs the shipped ECU,
  and refuses them by name otherwise.
- **I2 (red).** The window reaches `step_ecu` on each 240 Hz step, and `affected` counts ECU steps.
- Green, then deps move to PRs 1 and 2.

**PR 4, autoware_carla_bridge.**
- **C1 (red).** The FaultGate takes the kinds and targets. `brake.<axle|wheel>` is refused by name on
  CARLA.
- **C2 (red).** In `apply_control_command`, before `send_control`, on both the free and the lockstep
  paths:
  - the throttle is multiplied by `remaining`, or held;
  - the brake is multiplied by `remaining`;
  - the steer is held;
  - SteerDynamics runs at the scaled rate.

  The held values follow the same edges as E1. The window counts frames.
- **C3 (red).** The done record carries `approximation`.
- Green, then deps move to PR 1.

**PR 5, scensim_isaac_world and scensim_carla_world.** Only their deps move, to the branch SHAs.

**PR 6, scensim.**
- **R1 (red).** `fault_line` accepts the actuator kinds, with `target=` and their parameters, and
  refuses anything else by name. `scensim.fault` passes `value`.
- **R2 (red).** The protocol, the relay and the agent pass `value` through.
- **R3 (red).** result.json's `faults` gains `value` and `approximation`. A NaN `value` is written as
  `null`, never NaN, which is not JSON; a test parses the file with a strict JSON reader.
- **R4 (red).** The batch:
  - the storyboard's `FaultAction`, which generalises `SensorFaultAction`;
  - `SlotFaults`' actuator windows;
  - `core.before_physics` passes `ActuatorFaults` to `step_batch` for exactly the window's steps.
- Green.
- Docs: results-and-logs, and actuator-faults.md marked built.
- All pins, then the gate (section 1).

## 3. Acceptance, with predictions

The predictions are fixed on the NAS, with their sha256, before any run, under
`testing-framework/118/actuator-faults/`. The runs follow the GPU rule.

- **Per kind, on CARLA and on Isaac.** On Town01, lockstep, three runs each:
  - the fault is applied;
  - its window is exact (frames on CARLA, ECU steps on Isaac);
  - it repeats.
- **The effect, against a no-fault twin.** The twin has the same scenario, parameters and seed, and
  the predictions name that seed. The effect is checked in the truth:
  - a lower deceleration under a brake loss;
  - the tire angle held;
  - the speed kept up under a stuck drive.
- **Refusals.** CARLA's per-wheel brake loss, an unknown kind and an unknown target each give
  `fault_refused`.
- **Isaac.** The degraded flags show in the ECU's debug for the window.
- **Batch.** The per-slot factors cover exactly the window's steps, and the onset matches seats.
