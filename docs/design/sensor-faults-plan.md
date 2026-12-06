# Sensor faults: the implementation plan (scope B)

The plan for `sensor-faults.md` as ruled: `sensor_dropout` on CARLA, on Isaac and in the
batch, with background-AV faults in the acceptance. Every task is red first: the test that
shows the gap lands before, or in the same PR as, the code that closes it, and the PR shows the
test failing on its base. Every PR is gated (`just gate` for code, check_docs and check_pins
for docs). Pins move in lockstep, and a component's PR lands on its own main before scensim
pins it.

## 0. One decision first: where the service type lives

acb and aib do not depend on scensim, so `Fault.srv` cannot live in `scensim_interfaces`. Both
depend on `autoware_sim_vehicle` (their `deps/`), so the type goes there, as a new rosidl
package `sim_vehicle_interfaces` (`srv/Fault.srv`).

- **Task 0 (spike, half a day).** Build that package in acb's own workspace and in aib's, and
  have a Rust test in acb and a Python test in aib that use the type. If either workspace
  cannot build a rosidl package from `deps/`, the fallback is a request/answer pair of
  `std_msgs/String` topics carrying JSON (`/scensim/vehicle/fault`,
  `/scensim/vehicle/fault_answer`), matched by a request id. That fallback needs no new
  package, but it is weaker typing. The spike decides between them and is recorded in this
  section before task S1.

**Spike result (2026-12-06): the rosidl package works in both workspaces. No fallback.**

- acb: `sim_vehicle_interfaces` was placed in `deps/autoware_sim_vehicle`, and acb_bridge
  gained `sim_vehicle_interfaces = "*"` and a `<depend>`. acb's `just build` from a clean
  environment built all 23 packages in 2 min 23 s, and colcon-cargo-ros2 generated the crate.
  A test that uses `sim_vehicle_interfaces::srv::fault::{Fault_Request, Fault_Response}` and
  `rclrs::Service<sim_vehicle_interfaces::srv::Fault>` compiled and passed.
- aib: colcon built the package in aib's workspace, and the system Python 3.10 imports
  `Fault`. aib's node runs in Isaac's Python 3.12, so the bindings must also be rebuilt by
  `scripts/build_msgs.sh`, as vesc_msgs is. That failed at first:
  `fatal error: sim_vehicle_interfaces/srv/detail/fault__struct.h: No such file or directory`.
  The script adds only `$PREFIX/include/*_msgs` to the include path. With `*_interfaces`
  added as well, it built. In Isaac 3.12.14 with its bundled rclpy, a service server and a
  client then completed a real round trip (`applied True`, end - onset = 1.5 s).
- So PR 4 (aib) gains task **I0**: `build_msgs.sh` includes `$PREFIX/include/*_interfaces`,
  and aib's Isaac setup builds `sim_vehicle_interfaces` for Isaac's Python next to
  Autoware's message packages, so that `isaac_vehicle` can import it.
- S1 also sets `cmake_minimum_required(VERSION 3.10)`: 3.8 draws a CMake deprecation
  warning.

`Fault.srv`:

```
string id            # the relay's fault id, echoed in the record
string kind          # sensor_dropout (scope B)
string sensor        # a spec sensor id, velocity, steering, ecu.wheel_speed.<w>, ecu.imu
float64 duration_s   # sim seconds, > 0
---
bool applied
string reason        # why not, when not applied
int64 onset_sim_ns   # the first affected measurement's sim time
int64 end_sim_ns
```

The end-of-fault count (`affected`) is not in the answer, because it is known only later.
The vehicle side publishes it on `/scensim/vehicle/fault_done` (`std_msgs/String`, JSON
`{id, affected}`), and the agent forwards it to the relay as an event.

## 1. Tasks per repository

### autoware_sim_vehicle (PR 1)

- **S1.** `sim_vehicle_interfaces` with `Fault.srv`, as in section 0. Red: none possible
  before the package exists. The task-0 tests in acb and aib are its tests, and they land
  with those PRs.

### sim_vehicle_ecu (PR 2)

- **E1. Red:** a batch test where `valid_wheels[:, 0]` is False for one slot. The estimator
  must treat wheel fl as missing in that slot only; today the key is ignored and the slot
  reads fl. A matching scalar test passes `wheel_speeds` with `None` at index 0.
- **E2. Red:** `valid_imu` False for a slot. Yaw rate and accelerations are read as missing
  there; the wheels are still read.
- **E3. Green:** `ev_batch.py` 398-403 and the scalar estimator honour the per-channel
  flags. Absent keys mean today's behaviour, and the existing tests stay green unchanged.
  `batch.py`'s docstring gains the two keys.

### autoware_carla_bridge (PR 3, after PR 1 is on its main; acb's pin of autoware_sim_vehicle moves here)

- **C1. Red:** a unit test of a new `FaultGate` (`bridge/fault_gate.rs`). With a dropout on
  `top` from sim time t0 for 1.5 s, at 20 Hz, it drops exactly the 30 measurements with
  stamps in [t0, t0 + 1.5 s) and passes the next one. A second fault on `top` while one is
  active is refused with reason `already faulted`. An unknown sensor is refused with the list
  of known ids. `ecu.*` is refused on CARLA with reason `the ECU does not drive the car on
  CARLA`.
- **C2. Green:** `FaultGate`. Onset is the first measurement whose sim time is after the
  sim time of the frame in which the service call arrived. The end is onset + duration.
- **C3. Red, then green:** the gate wired into each `listen` closure before `publish_*`
  (`sensor_bridge.rs` 298, 342, 381, 417, 467) and before `publish_status`
  (`vehicle_control.rs` 2044). Test: a sensor bridge driven by synthetic measurements
  publishes nothing for `top` during the fault and everything for `imu`.
- **C4.** The `Fault` service on acb's node, and `fault_done` when a fault ends. Test: a
  service call against the gate answers `applied` with `onset_sim_ns`.
- **C5.** acb's README lists the service and its refusals.

### autoware_isaac_bridge (PR 4, after PRs 1 and 2; aib's pins of autoware_sim_vehicle and sim_vehicle_ecu move here)

- **I0.** `scripts/build_msgs.sh` adds `$PREFIX/include/*_interfaces` to its include path,
  and the Isaac setup builds `sim_vehicle_interfaces` for Isaac's Python (spike, section 0).
  Red: building it fails on the missing header.
- **I1. Red:** a test of `aib.fault.FaultGate`, the same behaviour as C1. Here `ecu.*` is
  accepted.
- **I2. Green:** the gate in `Ego.publish` (`isaac/ego.py` 128-146) around `publish_status`
  and each `s.publish`. `ecu.wheel_speed.<w>` and `ecu.imu` clear the matching per-channel
  valid in the ECU's inputs (`ecu_inputs.py`). Red test: an Ego with fake sensors
  publishes no `top` during a fault, and the ECU input for fl is missing for exactly the
  fault's steps.
- **I3.** The `Fault` service on `isaac_vehicle`'s node, and `fault_done`. Test as C4.

### scensim_isaac_world (PR 5)

- Only its `deps/autoware_isaac_bridge` pin moves to PR 4's commit, so check_pins holds.

### scensim (PR 6, seats; PR 7, batch)

PR 6 moves the pins of autoware_sim_vehicle, sim_vehicle_ecu, acb, aib and
scensim_isaac_world together.

- **R1. Red:** `scensim.fault` argument parsing. `sensor_dropout entity=ego sensor=top
  duration=1.5` is accepted. A missing `duration`, a duration that is not positive, an
  unknown kind, a space in a value and an unknown key are each refused by name. Red because
  there is no module.
- **R2. Red:** the agent protocol gains the optional command `fault` and the event
  `fault_done`. An agent without the capability answers `unsupported`. Tests are in
  `scensim_agent/test`.
- **R3. Red:** the relay forwards `fault` from a commander to the entity's agent. It writes
  one `faults.jsonl` line per fault, refused or applied, and completes the line on
  `fault_done`. The test uses a fake agent, as the relay's other tests do.
- **R4. Red:** the vehicle agent forwards `fault` to the `Fault` service and `fault_done`
  to the relay, against a fake service.
- **R5. Green:** R1-R4, plus the console script `scensim.fault` (setup.py entry point, on
  the scenario stack's `PATH`) and `SCENSIM_RELAY` in the scenario launch's environment.
  Red test: the scenario launch's environment has it.
- **R6. Red, then green:** the run record.
  - `result.json` gains `faults`, read from `faults.jsonl`.
  - A fault with status `refused` makes the run an error of kind `fault_refused`, in
    `ERROR_KINDS`.
  - A scenario that contains a `scensim.fault` action and produced no record line is also
    `fault_refused`, with reason `the command never reached the relay`. That is today's
    silent case.
  - Tests are in `test_run.py` and `test_results.py`, on synthetic run directories.
- **R7.** CS4's example uses `top`, and the sampler's subset test still passes on it.
- **R8.** Docs: `sensor-faults.md` marks seats as built, `results-and-logs.md` gets the
  `faults` field, and `scenario-description.md`'s CS4 gets its compiled row.

PR 7, the batch:

- **B1. Red:** `scensim_batch` compiles CS4. Today it refuses with "scensim.fault: batch
  executor pending".
- **B2. Red:** `sensor_ok["top"]` is False for exactly the steps [onset,
  onset + round(1.5 / dt)) in the faulted slots, and True elsewhere. Onset is the step the
  storyboard starts the action on.
- **B3. Red:** `AebTtc` declares `sensors = ("top",)`. While `sensor_ok["top"]` is False it
  keeps its braking latch and starts no new brake. A policy that does not declare `top` is
  refused at compile time for a scenario that faults `top`, by name.
- **B4. Red:** `ecu.*` faults set `valid_wheels` and `valid_imu` in `core.py`'s `_sensors`
  (536) for the slot and the steps.
- **B5. Green:** B1-B4. `scensim.fault` moves from `EXECUTOR_PENDING` to `IMPLEMENTED`,
  and the `Rows` test checks the partition.

**PR 7 as built.** Tests in `scensim_batch/test/test_sensor_fault.py` and
`scensim_sampler/test/test_fault_line.py`. Where it departs from B1-B4:

- B1: the line's parser moved to `scensim_sampler.fault_line`; `scensim.fault` imports it, so
  seats and the batch refuse a line in the same words. CS4 compiles only on a world adapter
  with `lane_st` (its cut-in trigger is in lane coordinates); the tests give test_core's
  straight world one.
- B2: the window is seats' (onset, onset + duration] in integer nanoseconds, onset the time of
  the tick that starts the action. The masked steps are [onset step + 1, onset step + 1 +
  round(1.5 / dt)): the observation of the start step itself is stamped at the onset and not
  covered. 30 at dt 0.05, 90 at dt 1/60.
- B3: the refusal of a policy that does not declare a faulted sensor is at bind time
  (`scensim_batch.faults.check_policy`, called by `AebTtc.__init__`): the compile does not
  know the policy. `velocity`, `steering` and `ecu.*` need no declaration.
- B4: the ECU reading taken before physics step j is the state of step j - 1, so its masked
  steps are one later than the observation's, the same stamps. With sim_vehicle_ecu's ev ECU,
  `degraded_abs_off_0` and `degraded_esc_off` follow an `ecu.wheel_speed.fl` fault exactly.
- P9 (batch parity with seats' `onset_frame`) needs a seats run of CS4 and is not part of
  PR 7's CPU work.

## 2. PR order and pins

```
PR 1 autoware_sim_vehicle ──┬──> PR 3 acb ───────────────────────────┐
                            └──> PR 4 aib ──> PR 5 scensim_isaac_world ──┤
PR 2 sim_vehicle_ecu ───────────> PR 4                                    ├──> PR 6 scensim (seats, all pins)
                                                                          │      └──> PR 7 scensim (batch)
```

- PRs 1 and 2 are independent and can land on the same day.
- PR 3 and PR 4 each move their own `deps/` pins to PR 1's commit, and PR 4 also to PR 2's.
- PR 5 moves scensim_isaac_world's `deps/autoware_isaac_bridge` to PR 4's commit.
- PR 6 moves all five pins in scensim at once. check_pins then holds, because every
  `deps/` pin equals scensim's.
- PR 7 needs no pin change.
- Each component PR is pushed to its own remote and merged first. Only then is scensim's pin
  moved (`scripts/land_pin.sh`, `--dry-run` first).
- Seats acceptance (section 3) runs on PR 6's gated tree before PR 6 is queued. Batch item 7
  runs on PR 7's tree.

Size: as in the design, about 2000 lines and 7-9 days. The spike, PRs 1-2 and PR 3 take about
3 days, PR 4 with 5 about 2, PR 6 with the seats runs about 2-3, and PR 7 about 1-2.

## 3. Seats acceptance, with predictions

The predictions are copied to the NAS as `testing-framework/118/sensor-faults/PREDICTIONS_v1.md`
and checksummed before the first run. They are never edited after that; a change is v2. GPU
runs follow the GPU rule: GPU0 only, after 10 free minutes.

Setup:
- CARLA 0.9.16 at Epic, Town01, lockstep at 20 Hz, PR 6's tree.
- Scenario: CS4 with sensor `top`, duration 1.5 s.
- Recording: a bag of the ego's lidar, IMU and GNSS topics and `/vehicle/status/velocity_status`.

| # | Prediction | Pass when |
|---|---|---|
| P1 | the fault is applied | `result.json` `faults` has 1 entry, `status: applied`; the run is not an error run |
| P2 | the onset is the cut-in's start | `onset_frame` is the frame of the cut-in action's `startTransition` or the next one (from the gap trace and the interpreter's log) |
| P3 | the gap is exact | the bag has no `top` message stamped in `[onset_sim_ns, end_sim_ns)`; `top` runs at 20 Hz (`rotation_frequency` 20, `sensor_tick` 0), so `affected` = 30, and a `top` message is stamped at `end_sim_ns` or the next frame |
| P4 | nothing else is touched | IMU, GNSS and velocity_status have no gap longer than their own period in the window |
| P5 | it repeats | 3 runs give the same `onset_frame` and `affected` = 30 |
| P6 | refusals are loud | an unknown sensor (`lidar_top`) gives `fault_refused`, whose reason lists `top`, `camera6`, `imu` and `gnss`. A fault on an entity without an agent also gives `fault_refused`. Each takes 1 run |
| P7 | Isaac | P1, P3 and P5 on Isaac's Town01 (run on 139, which holds that world): 3 runs, plus one `ecu.wheel_speed.fl` dropout whose ECU telemetry shows fl invalid for exactly 360 steps (aib's ECU steps at 240 Hz, so 1.5 s is 360 of its steps, not 30 lidar frames) |
| P8 | background AV | in `town01_two_av` with a `top` dropout on the AV: P1, P3 and P5 hold on the AV's topics (its domain), and the ego's `top` has no gap |
| P9 | batch parity | for 3 samples of CS4 run on both, `sensor_ok["top"]` turns False on the step equal to the `onset_frame` seats gives that sample |

A miss is reported as a miss with its numbers. A fix and its rerun go under v2 predictions.

## 4. Risks

- **The service type (section 0).** If the spike fails, the topic fallback adds a request-id
  match on both sides, about half a day.
- **`fork_exec` waiting in SSv2.** The relay's reply time is now inside SSv2's step. A
  commander timeout of 5 s keeps a missing agent from hanging the run, and the run is still
  marked `fault_refused`. Measured on PR 6: the step's wall time with a fault against
  without, reported but not gated.
- **CARLA's lidar callback thread.** The gate runs on CARLA's sensor thread, so it must take
  its lock briefly and never wait for the service. C3's test covers it with concurrent calls.
- **GPU0 is shared.** The seats runs wait for it. The CPU work (PRs 1-7 up to their gates)
  does not.
