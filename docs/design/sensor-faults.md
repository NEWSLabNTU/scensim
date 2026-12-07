# Sensor faults: `scensim.fault` (built on seats and in the batch)

**Ruling (the user, 2026-12-06, through 133):** scope B, dropout on CARLA, Isaac and the
batch (section 7). Background-AV faults are in the acceptance (section 5, item 8). Actuator
faults are a follow-up (section 8, #196). The implementation plan follows in
`sensor-faults-plan.md`.

**Built (#198).** On seats, `sensor_dropout` runs end to end on CARLA (acb) and Isaac (aib,
with the ECU's own sensors through sim_vehicle_ecu's degraded mode); the record is
`result.json`'s `faults` ([results and logs](../reference/results-and-logs.md#resultjson)).
In the batch (PR 7) it is a per-slot mask (section 4). Where the build departs from this
design:

- No `faults.jsonl` from the relay. `scensim.fault` appends each call to
  `scensim_fault.jsonl` in the run directory, the relay keeps a ledger in memory (the last 256
  per entity), and the run queries it after SSv2 ends. A call the relay never saw is found by
  comparing the two.
- No `onset_frame` and no `params`: the record has `onset_sim_ns` and `end_sim_ns`, from which
  the frame follows at the world's step, and `duration_s`.
- The sensor names are the spec's ids, which carla_sensors.yaml now carries as `id`
  (sim_vehicle_spec #5), so acb reads the same names aib does.
- The batch's window is seats': the readings stamped in (onset, onset + duration], onset the
  time of the tick that started the action, compared in integer nanoseconds. The first masked
  step is the one after the start step, and there are round(duration / dt) of them. An
  `ecu.*` fault covers the ECU readings of the same stamps, which the component takes one step
  later (before the next physics step).
- A policy that does not declare a faulted sensor is refused when it is bound to the run
  (`scensim_batch.faults.check_policy`, from `AebTtc.__init__`), not at compile time: the
  compile does not know the policy. `velocity`, `steering` and the `ecu.*` channels need no
  declaration.
- The batch faults the ego only (the only entity with sensors there), with one sensor per
  action in every slot; a second fault on a sensor replaces the first.
- CS4's cut-in trigger is a RelativeDistanceCondition in lane coordinates, which compiles only
  on a world adapter with `lane_st`; the tests run it on a straight test world that has one.

A scenario can say that one of the ego's sensors fails for a while: CS4 in
`scenario-description.md` drops the top lidar for 1.5 s as a car cuts in. Today nothing
happens. The sampler and the compilable subset accept the command, SSv2 runs it as a
subprocess, and there is no `scensim.fault` to run: `execvp` fails in the child, which prints
the error and exits 1, SSv2 ignores the exit status, and the run goes on with every sensor
working. The batch refused it by name ("scensim.fault: batch executor pending"). This
document specifies what the feature would be, so the scope can be chosen before any code.

## 1. What exists today

| Piece | State |
|---|---|
| SSv2 (`custom_command_action.cpp` 339 and `makeCustomCommand`'s fallback; `posix/fork_exec.cpp`) | a `CustomCommandAction` whose type is not a built-in is run by `fork_exec(type + " " + content)`: the content is split on whitespace into argv, and the interpreter **waits** for the child (`waitpid`) before it goes on. Its exit status is dropped |
| SSv2's own `FaultInjectionAction` | a different thing: it publishes `tier4_simulation_msgs/SimulationEvents` on `/simulation/events` for Autoware's diagnostics. It does not touch a sensor. Not used here |
| The sampler (`scensim_sampler/subset.py` 131-156) | `scensim.fault` is an accepted command, batch-pending |
| The batch (`scensim_batch/storyboard.py` 45, 1359-1372) | refuses it at compile time |
| The relay (`scenario_agent_relay/server.py` 508-545) | a commander can send `command_for` to the agent of an entity and gets its reply. No fault command exists |
| The agent protocol (`scensim_agent/protocol.py` 46-62) | no fault command. `state.fault` is the agent's MRM status, not an injected fault |
| acb (`acb_bridge/src/bridge/sensor_bridge.rs`) | one `listen` closure per sensor publishes each measurement (camera 298, lidar 342/381, IMU 417, GNSS 467), with the measurement's sim time at hand. `VelocityReport` and `SteeringReport` come from `vehicle_control.rs` 2044. `disabled_sensors` is spawn-time only. No runtime input for faults |
| aib (`aib/isaac/ego.py` 128-146) | one loop publishes the status and then every sensor, with `sim_time` at hand. No runtime input for faults |
| sim_vehicle_ecu (`batch.py` 14, `ev_batch.py` 398-403) | the ECU reads only wheel speeds, yaw rate and accelerations. The batch form has one `valid` per slot for all of them; the scalar form has `sensors=None` for "no reading". Nothing is per channel |
| Sensor names | the spec's ids: `top` (lidar), `camera6`, `imu`, `gnss` for `tesla_model3` (`sim_vehicle_spec/vehicles/tesla_model3.yaml` 225-324). acb and aib use the same names. CS4's example says `lidar_top`, which exists nowhere |

## 2. The fault spec

A fault is one line of `CustomCommandAction` content, as CS4 already writes it:

```xml
<CustomCommandAction type="scensim.fault">
  sensor_dropout entity=ego sensor=$fault_sensor duration=$fault_duration
</CustomCommandAction>
```

The first word is the kind; then `key=value` pairs, no spaces in a value (SSv2 splits on
whitespace). Onset is when the action starts: the scenario's trigger decides it, as for any
action. There is no onset parameter.

A value may be a scenario parameter, written `key=$name` and only so (scensim #253). SSv2 does
not substitute parameters in a command's text: it runs it as written. So `scensim run` gives
`scensim.fault` the run's values (the scenario's declared defaults with the run's `--param` or
suite overrides; none for a distribution, whose values SSv2 picks), and `scensim.fault`
substitutes them; the batch substitutes its slots' values the same way. Any other `$` word (a
bare `$name`, the kind, an expression `${...}`, a `$` inside a value) and a name the scenario
does not declare are refused by name, and the run is `fault_refused` (#251).

| Kind | Parameters | Effect on the sensor's output |
|---|---|---|
| `sensor_dropout` | `entity`, `sensor`, `duration` (s, sim time, > 0) | no message for the duration; afterwards it resumes on its own schedule |
| `sensor_freeze` | same | the last message before onset is published again at the sensor's rate, with new stamps and the old data (a stuck driver) |
| `sensor_noise` | same, plus `sigma` (the sensor's unit: m for a lidar's ranges, m/s^2 and rad/s for an IMU, m for GNSS) and `seed` (optional, default the run seed) | Gaussian noise added to every value, seeded so a repeat is identical |

- `entity` names a `ScenarioObject` with an agent: the ego, or a background AV.
- `sensor` is a sensor id from the car's spec (`top`, `camera6`, `imu`, `gnss`), or one of
  the reports the vehicle side publishes: `velocity` (VelocityReport) and `steering`
  (SteeringReport). For the ECU's own sensors, `ecu.wheel_speed.<fl|fr|rl|rr>` and `ecu.imu`
  (yaw rate and accelerations), which reach the ECU and not Autoware.
- Anything else is refused by name, listing the ids the car has. CS4's example changes
  `lidar_top` to `top`.
- A second fault on a sensor already faulted is refused. Faults on different sensors overlap
  freely.

**The record.** Each fault becomes one entry in the run's `result.json` under `faults`, and one
line in the relay's `faults.jsonl` in the run directory:

| Field | Meaning |
|---|---|
| `kind`, `entity`, `sensor`, `params` | as written in the scenario |
| `status` | `applied`, or `refused` with `reason` (unknown sensor, no agent for the entity, the vehicle side lacks the feature, already faulted, timed out) |
| `onset_sim_ns`, `end_sim_ns` | the sim time of the first measurement it affected and the end of its duration, from the vehicle side |
| `onset_frame` | the world frame at onset |
| `affected` | messages dropped, repeated or perturbed, reported by the vehicle side when the fault ends |

A run with a refused fault is an error run of a new kind, `fault_refused`: its scenario did not
happen as written, so its verdict must not count. This is the same rule as `command_foreign`
(#178).

## 3. The path on seats

```
SSv2 interpreter ── fork_exec, waits ──> scensim.fault (scensim, a console script)
                                              │ commander, command_for(entity, "fault", args)
                                              v
                                         relay ── fault ──> the entity's agent
                                                                 │ ROS service, ego domain
                                                                 v
                                          acb_bridge / aib: the fault gate, per sensor
                                                                 │ (aib: ECU channels too)
                                                                 v
                                                      sim_vehicle_ecu, per-channel valid
```

1. **`scensim.fault`** is a console script in the `scensim` package, installed where the
   scenario stack's `PATH` finds it. It parses the line, checks the kind and parameters, and
   connects to the relay as a commander. The relay's address comes from the environment
   scensim gives the scenario launch (`SCENSIM_RELAY`, set from the host settings). It sends
   `command_for(entity, "fault", {kind, sensor, params})` and waits for the reply, at most 5 s.
   It exits 0 on `applied` and 1 otherwise, and in both cases the relay has recorded it.
2. **Waiting is what makes the onset exact.** SSv2 does not step while `fork_exec` waits. In
   lockstep nothing in the world moves until the reply has come back, so the vehicle side
   applies the fault from its next measurement, and a repeat of the run gets the same onset
   frame. A command that returned before the fault was in place would give a different onset
   on every run, which is the problem 241's task 6 r3b analysis found with the pilot's timing.
3. **The relay** adds `fault` to the commands it forwards, unchanged otherwise, and writes the
   record line for every fault, refused ones included.
4. **The agent protocol** gains `fault` as an optional command (a capability, like
   `cooperate`). An agent without it answers `unsupported`, and the fault is refused. The
   vehicle agent forwards it to a ROS service, `/scensim/vehicle/fault`
   (`scensim_interfaces/srv/Fault.srv`), in the ego's domain, and returns the service's answer.
5. **The vehicle side** serves the service:
   - **acb**: a gate in each sensor's `listen` closure and before `publish_status`. The gate
     holds the active faults by sensor id and decides, from the measurement's sim time, whether
     to drop, repeat or perturb. The onset is the first measurement after the reply, and the end
     is `onset + duration` in sim time, never wall time.
   - **aib**: the same gate in `Ego.publish`, around `publish_status` and each `s.publish`.
     Faults on `ecu.*` go to the ECU's inputs instead of a topic.
   - **sim_vehicle_ecu**: the sensors gain per-channel validity: `valid_wheels` [N, 4] and
     `valid_imu` [N] in the batch dict, and `None` per channel in the scalar `Sensors`. Both
     are optional, and when absent the slot's `valid` applies as today. The ECU treats an
     invalid channel as it treats a missing reading now. On CARLA the ECU does not drive the
     car (CARLA's own physics does), so `ecu.*` faults are refused there.
6. When the duration ends, the vehicle side logs the count it affected, and the agent sends it
   to the relay as an event that completes the record.

**Why not the world protocol.** The world server already has a channel to acb (the
sensor-release sockets), and it knows the frame. But the sensors are the vehicle side's, not
the world's. The world protocol is simulator-agnostic and holds no sensors (roadmap 051), and
a fault must reach aib and a background AV the same way. The relay and agent path is the one
CS4 named and reaches every pilot that registers.

## 4. The batch mask

The batch has no sensor streams: a batched policy reads the slot's observation, which is the
world's true geometry. So a batch fault masks what the policy is allowed to see.

- The observation gains `sensor_ok`: `{sensor id: [N] bool}`, False in a slot while that
  sensor is faulted. Onset is the step the storyboard starts the action on, and the end is
  `onset + round(duration / dt)` steps.
- A batched policy declares the sensors it perceives through. aeb_ttc perceives the walker
  through `top`: while `sensor_ok["top"]` is False it does not see the walker, keeps its last
  decision (its `braking` latch) and starts no new one.
- A scenario that faults a sensor the policy does not declare is refused at compile time, by
  name. Otherwise the fault would silently change nothing.
- `ecu.*` faults set the ECU's per-channel valid for the slot (section 3, step 5).
- `sensor_freeze` holds the policy's view of that sensor's entities at their onset values.
  `sensor_noise` adds seeded noise to them.
- The row moves from `EXECUTOR_PENDING` to `IMPLEMENTED`. The `Rows` test checks the
  partition.

## 5. Seats acceptance

On CARLA, with CS4's scenario (sensor `top`, 1.5 s):

1. The run's `faults` holds one entry, `applied`. Its `onset_frame` is the frame the cut-in
   action started on, or the next one.
2. A bag of `/sensing/lidar/top/pointcloud_before_sync` shows no message with a stamp in
   `[onset_sim_ns, end_sim_ns)`. It shows one at most one lidar period after `end_sim_ns`. The
   other sensors' topics show no gap.
3. Three repeats give the same `onset_frame` and the same `affected` count.
4. Refusals each give the error kind `fault_refused`, with the reason in the record and in
   `scensim run`'s output:
   - an unknown sensor (`lidar_top`), whose reason lists `top`, `camera6`, `imu`, `gnss`;
   - a fault on an entity without an agent;
   - an agent without the capability.
5. `sensor_freeze` and `sensor_noise` on `imu`: a bag shows the repeated message, or the noise
   with the seed's values. They are identical over two repeats.
6. Isaac, when aib is in scope: items 1-3 on the same scenario, and an `ecu.wheel_speed.fl`
   dropout that shows in the ECU's telemetry as an invalid channel for exactly its steps.
7. Batch, when in scope: the compiled CS4 runs. `sensor_ok["top"]` is False for exactly the
   steps from onset to end, and the onset step matches seats' `onset_frame` on the same sample.

8. A background AV (an entity with its own agent and acb, `just bg-av`): items 1-3 for a
   `top` dropout on it, in a scenario that has both the ego and the AV. The ego's sensors show
   no gap, and the record names the AV.

What Autoware does with a lost lidar (its diagnostics, an MRM) is what a campaign measures. It
is not part of acceptance.

## 6. Repositories and size

| Repo | Work | Size (rough) |
|---|---|---|
| scensim | `scensim.fault` CLI, `SCENSIM_RELAY`, the record in `result.json`, error kind `fault_refused`, CS4's example fixed, docs | ~400 lines + tests |
| scenario_agent_relay (in scensim) | forward `fault`, write `faults.jsonl` | ~100 + tests |
| scensim_agent (in scensim) | `fault` command and capability, the vehicle agent's forwarding to the service | ~150 + tests |
| scensim_interfaces (in scensim) | `Fault.srv` | ~20 |
| autoware_carla_bridge | the service, the per-sensor gate in the `listen` closures and `publish_status` | ~350 Rust + tests |
| autoware_isaac_bridge | the service and the gate in `Ego.publish`, `ecu.*` to the ECU | ~200 + tests |
| sim_vehicle_ecu | per-channel valid, scalar and batch | ~120 + tests |
| scensim_batch, scensim_sampler (in scensim) | `sensor_ok`, the policy's declared sensors, the row moved | ~300 + tests |
| scenario_simulator_v2 (fork) | none: `fork_exec` already runs the command and waits | 0 |

All of it touches at most three repositories outside scensim (acb, aib, ecu), and each of
those moves its pin in scensim once.

## 7. Scope options

**A. Dropout on CARLA.** `sensor_dropout` only, on the spec's sensors and the two reports,
through scensim, the relay, the agent and acb. No aib, no ECU, no batch; the batch keeps
refusing. Acceptance items 1-4. About 1000 lines over scensim and acb, two PRs, roughly 3-4
days with gates and the seats runs. It answers CS4 on the simulator the campaigns use.

**B. Dropout on both simulators and the batch (my pick; ruled).** A, plus aib's gate, the ECU's
per-channel valid with `ecu.*` faults, and the batch mask with declared sensors. Acceptance
items 1-4 and 6-8. About 2000 lines over scensim, acb, aib and ecu, four or five PRs, roughly
7-9 days. CS4's own claim, the same fault on seats and in the batch, holds only from B. And
the batch mask is where a fault becomes something a search can sample over thousands of
slots. One kind, done everywhere, is worth more than three kinds on one simulator.

**C. B plus freeze and noise.** All three kinds on every target, acceptance items 1-7. About
2800 lines, roughly 11-13 days. Freeze and noise are cheap once the gate exists, but each
needs its own acceptance runs, and nothing asks for them yet. They are better as a follow-up
when a campaign does.

## 8. Ruled questions

- Background AVs: the path works for any entity with an agent. Acceptance covers a fault on
  one (section 5, item 8).
- Actuator faults (a stuck throttle, a brake losing pressure) would follow the same path to
  the ECU. They are a follow-up, outside scope B: #196, designed in [actuator-faults.md](actuator-faults.md).
