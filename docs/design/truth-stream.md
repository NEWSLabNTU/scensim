# The truth stream (roadmap 092 S4)

Ground truth for every step of a run, which any block can read: judges, the coverage report's
failure definition, a bird's-eye renderer, an attachment such as a network simulator. It is
the world as the simulator holds it, never as a stack perceives it. Design 092
(`ml-training-interface.md`, section 3's truth stream and section 9's question 5) asked for
it; this is its specification. K4 implements it.

## 1. Where it comes from

The bridge already holds all of it, so the world protocol gains no message:

- every `StepReply` carries each entity's pose and velocity (`states`, sent when the bridge
  sets `want_states`), the step's contacts, the frame and `sim_time_ns`;
- `Spawn` and `Body` give each entity's name, role, subtype, declared box, origin offset and
  simulator id;
- the bridge sets the signal states (`SetSignals`), so it knows each change.

The bridge asks for states on every step whenever truth is recorded or published. It stays
simulator-agnostic: CARLA's and Isaac's world servers answer the same messages.

## 2. Two forms, one content

- **The per-run file.** The gap trace's JSON Lines file, schema 4: one file per episode, in the
  run's `gap_trace/` directory (`results-and-logs.md`), written by the bridge's writer thread.
  The gap trace is the run's truth file; it keeps its name, which judges use. It is recorded by
  default (`logging.gap_trace` defaults to true from K4), and follows the run's keep levels
  like any other episode file, so a suite can drop it for passed runs.
- **The live topic.** `/scensim/truth` in the scenario domain, `scensim_interfaces/msg/
  TruthFrame`, reliable, keep last 10, one message per SSv2 step. The bridge publishes it when
  the testbench asks (`logging.truth_topic: true`; the bridge's `truth_topic:=true`), for
  readers that act during the run: an attachment's mobility model, a live judge, a renderer.
  An attachment will turn it on too, once attachments are built.

A frame carries the world after SSv2 step `k`'s tick. The file writes frame `k`'s line one
request later, when it pairs SSv2's intent with the world (the gap trace's staging); the
topic publishes the same world state as soon as the step's reply arrives. Their content for a
frame is the same.

## 3. Records (the file)

Every line is one JSON object with a `type`. Units are SI; poses are in the map frame (the
world frame moved by `map_origin`) as `[x, y, z, roll, pitch, yaw]`, metres and radians.

| type | when | fields (schema 4) |
|---|---|---|
| `episode` | first line | `schema` (4), `episode`, `start_unix`, `npc_motion`, `map` (the map directory's name), `step_time` (s); the world's identity (the stage's hashes on Isaac) is the run's `result.json` `provenance`, beside the file |
| `entity` | at each spawn | `frame`, `name`, `index` (stable per episode, see 5), `role` (`ego`, `scenario`, `autopilot`, `agent` or `model`: who drives it), `kind`, `subtype` (SSv2's: car, truck, pedestrian, ...), `declared {center, dimensions}`, `origin_offset [x, y, yaw]`, `sim_id`, `asset`, `asset_box` |
| `frame` | each SSv2 step | `frame`, `sim_time`, `sim_time_ns` (the time SSv2 is told: the world server's, else the bridge's), `sim_frame`, `wall_ns` (the bridge's monotonic clock when the world's state arrived, ns since the episode began; the paced clock's lag, `time-and-ticking.md`), `npc_logic_started` (SSv2's, in the entity status that staged the frame: the frames before the first true one are S, the frames before `startNpcLogic`, which a batch replay takes as `start_frames`; `scensim.truth.start_frames`), `commands` (schema 3, from a world server that commands bodies: `unknown_entity`, `gate_misses`, `malformed`, `stale`, its counts since the world's last load, roadmap 092 K12; `stale` was added within schema 3 and reads as 0 where a file lacks it; only a server that offers `COMMANDS` sends counts, CARLA's today: Isaac's world server offers none, so its truth has no `commands` at all, never a measured 0, and a commanded entity is refused there), `entities {name: state}` |
| `contact` | each contact | `frame`, `sim_frame`, `sim_time`, `ego_id`, `subject`, `other_id`, `name`, `other_type`, `other_kind`, `impulse` |
| `signal` | each change | `frame`, `sim_time_ns`, `opendrive_id`, `colour` (`off`, `red`, `amber`, `green`: what the bridge set) |
| `knob` | each frame, per knob profile | `frame`, `sim_time_ns`, `knob`, `commanded` (the profile's value), `applied` (the world's last read-back; null before the first), `sent` (the bridge sent it this frame), and `after_step: true` when `applied` was read back after a step's tick (`READBACK_AFTER_STEP`, issue 161; absent otherwise, so a frame that sends shows the send's own reply until the next step's); a `time` profile runs on SSv2's scenario time (roadmap 092 K9) |
| `road_condition` | each road condition the bridge sends, and its read-back after the next step | schema 4 (roadmap 092 K9f-a): `frame`, `sim_time_ns`, `sent` (`friction_scale_factor`, `wetness`, `properties`: the condition's `scensim.*` properties), `applied` (the world's read-back from a server that offers `ROAD_CONDITION_APPLIED`: `friction_scale_factor`, `wetness`, `zones {id: {surface_class, wetness, water_depth, mu}}`, and `surface_map`, the named surface map in use, `""` for the map's own, only from a server that also offers `SURFACE_MAP_APPLIED` (scensim #30); null otherwise), and `after_step: true` on the second line, the read-back taken after the step's tick (`READBACK_AFTER_STEP`); the first line holds the send's own reply. Isaac's world server offers all three; a zone knob is judged from the first `after_step` line, a surface-map knob from the first that names a map |
| `end` | last line | `frame`, `sim_time`, `frames`, `dropped_frames`, `complete` |

An entity's state in a frame: `ssv2` (SSv2's pose), `sim_pose` (the simulator's pose: the
truth), `velocity [vx, vy, vz]`, `angular_velocity [wx, wy, wz]`, `velocity_source`
(`measured` when the world server sent it, `derived` when the bridge differenced two poses,
for a kinematic body on a server that does not measure it), and `flags` (`spawn`,
`contact_hold`, `kinematic`). An ego whose vehicle interface the world server runs (Isaac:
aib's) also has `command`, the vehicle command it ran in the step that ended at this frame
(roadmap 092 K2.4; absent elsewhere and before the first command): `stamp_ns` (the command's
header stamp), `acceleration`, `velocity`, `tire_angle`, `gear`, and `arrived`, how many
commands arrived by the step's start. The latest wins, as on a car's vehicle interface:
`arrived` above 1 means the others were superseded unrun, 0 that an older one ran again. A
frame's delivery delay is the frames between the step's start (the previous frame's
`sim_time_ns`) and `stamp_ns`, for a sender that stamps a command with the clock it answers
(scensim_agent's replay_pilot does). `scensim_batch.agreement.delivery` counts them.
Superseded commands are expected whenever the stack's control rate exceeds the frame rate
(Autoware's control at 30 Hz against 20 frames a second): the latest wins, as on a real
vehicle interface.

`ssv2` is the bridge's reply to SSv2's status exchange, so it means different things per entity
(issue 224). For a read-back entity (the managed ego) it is the simulator's pose, which SSv2 sets
in that frame and evaluates with in the next tick: at frame f it is `sim_pose` at f - 1. For any
other entity it echoes the pose SSv2 sent, which is what SSv2 evaluated with in that frame's
tick. A storyboard condition logged at T so pairs the ego's `ssv2` at T - 2 steps with the
others' at T - 1 step; an exit's event is logged a step earlier, so one step less each (`time-and-ticking.md`).

An entity of role `model` (controller `model`: a pedestrian the world server moves on a
behaviour model's kinematic commands, roadmap 092 K12) also has `cmd_frame`: the world's frame
(a truth frame's `sim_frame`, as the tick gate's `DONE` names it) whose command moved it in the
step that ended at this frame, 0 before its first command. Its command lag is this frame's
number minus that of the truth frame whose `sim_frame` is `cmd_frame`: 1 under lockstep, by
construction (`scensim.truth.commands`).

A vehicle the simulator moves by its physics may also have `control` (schema 3, optional;
scensim issue 135): the actuator control the simulator held for it in the step that ended at
this frame, raw, in the simulator's units: `throttle` and `brake` 0..1, `steer` -1..1 (CARLA's
sign, right positive), `hand_brake`, `reverse`, `manual_gear_shift` and `gear` (on CARLA, under the automatic transmission, the gear engaged, not the 0 a pilot sends). It is not an
Autoware command (that is `command`): CARLA's throttle and brake do not map back to an
acceleration without the car's pedal map, so none is made up. The CARLA world server reports it
for the ego and for every vehicle it moves by physics (a tracked NPC vehicle, an autopilot or
agent one), from the tick's snapshot (`Vehicle::GetControl`, LibCarla's copy of the tick, no
RPC); not for a kinematic or commanded body or a walker. The snapshot holds the control CARLA
ran in that tick, and the tick's frame is the snapshot's frame: checked with a control applied
just before each of 4400 ticks, by a synchronous batch and by `apply_control` alike, none held a
tick late (`scensim_launch/scripts/carla_control_alignment.py`, issue 135). So `control` at
frame k is what the vehicle ran in tick k; a pilot's control sent for tick k (acb's, from its
own client) and not seen there landed late, which is what issue 135 measures. Isaac's world
server leaves it unset, as it sends no `commands`: no `control` in an Isaac truth, never a
zero one. A file without it reads as before.

A frame may also have `tick_mono_ns` and `tick_return_mono_ns` (schema 3, optional; issue 135
step 3): `CLOCK_MONOTONIC` on the world server's host, in ns, just before its tick call for the
step and when that call returned (with substeps, the last substep's: the tick that ends at
`sim_frame`). The server begins the tick up to one RPC send after the first stamp, so a message
another process sent before it may still reach the simulator after the tick began; the return
stamp bounds that window from above. The `episode` line then has `world_boot_id`, the host's
boot id (`/proc/sys/kernel/random/boot_id`): `CLOCK_MONOTONIC` compares only between processes
under one boot, so a reader comparing these stamps with another process's (acb's apply trace)
refuses unless both name the same boot id. The CARLA world server stamps; Isaac's does not, and
its truth has neither field.

Schema 2 names the simulator's values neutrally. Schema 1 (CARLA only) named them `carla`
(`sim_pose`), `carla_frame` (`sim_frame`), `actor_id` (`sim_id`), `blueprint` (`asset`) and
`blueprint_box` (`asset_box`), and lacked `index`, `role`, `subtype`, `sim_time_ns`,
`angular_velocity`, `velocity_source`, the `episode` line's map fields and the `signal` lines.
Schema 3 (roadmap 092 K12) adds the role `model`, its entities' `cmd_frame` and the frame's
`commands`, and (within it, optional, issue 135) a physics vehicle's `control`, the frame's
tick stamps and the episode's `world_boot_id`; nothing else
changes. A reader takes the names of the file's `schema`: versioned reading of a versioned
format.

Signals are events, not repeated every frame: a reader keeps the last state per signal.

## 4. The topic

`TruthFrame` carries one frame: `episode`, `frame`, `sim_time_ns`, `sim_frame`,
`npc_logic_started` (SSv2's for the frame, as the file's; a model on seats waits for it, issue
163), and one row per
entity alive, in spawn order: `index` (its slot), `names`, `present` (the simulator had the body),
and flat row-major arrays `poses` (six values a row, as the file's), `velocities` and
`angular_velocities` (three a row), `velocity_measured`; then the contacts and signal changes
since the previous frame (`TruthContact`, `TruthSignal`). Flat arrays reshape into an `[N, 6]` or
`[N, 3]` tensor without a copy per row. Entity metadata (role, class, boxes, ids) does not repeat per frame: it is
latched on `/scensim/truth/entities` (`TruthEntities`, transient local), republished at each
spawn and despawn, with the episode's map and step time. A reader that joins late gets the
current entities at once.

The topic's messages (`scensim_interfaces`) carry no version of their own: the file's `schema`
is the truth's versioned format. Any change to a message, an added field included, changes its
ROS type hash, so a reader or recording built against the old definition does not match the new
one. Such a change lands with every reader in this workspace (the bridge publishes;
`scensim.behaviour.seats` and scensim_isaac_world's `course/ego_trace.py` subscribe) and is
named in the issue that makes it. For a testbench attachment it is a breaking change: an
attachment built against an earlier scensim_interfaces must be rebuilt; the release notes name
every message change. Nothing here records the topic to a bag (the file is the record). Issue
163 is the first such change (`TruthFrame.npc_logic_started`); the file's schema does not change
with it, since the file already had the field.

## 5. Shaped for tensors

The batch path (092 K2, Isaac Lab) carries truth as tensors per slot, so every per-entity
field has a fixed shape and a fixed name, usable as a tensor key: `pose [6]`, `velocity [3]`,
`angular_velocity [3]`, `velocity_source` as a boolean, the box `[3]`. An entity's `index` is
its slot: assigned at spawn, never reused in an episode, so a despawned entity's slot stays
empty rather than shifting the others. No per-entity free-form map is part of the schema;
`flags`, `role` and `velocity_source` are closed sets, which a batch reads as booleans or small integers.

## 6. Absent by design

These are named so a reader knows they are missing on purpose, not by fault:

- **Route progress.** SSv2 owns the route; the bridge never sees it. A judge derives it after
  the run from the truth, the Lanelet2 map and the scenario's route (scensim_agent's router
  does lanelet routing). A later capability may publish it.
- **Occlusion.** Visibility between an observer and a target needs scene queries in the world
  server: cheap on Isaac (batched PhysX raycasts), costly on CARLA (a raycast per pair over
  RPC). A later world-server capability, `OCCLUSION`, will report it where a server offers it.
- **Lanes.** The map is static, and every reader has it.

## 7. Rate and cost

One frame per SSv2 step: 20 Hz at the usual 0.05 s step, on both simulators. About 150 bytes of
JSON per entity: twenty entities make about 60 KB/s, 216 MB per hour of simulated driving,
before compression. The bridge's writer thread takes the disk off the step's path: a frame
that does not fit its bounded channel is dropped and counted in `end`.

The cost on the simulator side is the states on every step. CARLA's world server reads every
actor from the world snapshot it takes each tick anyway; Isaac's reads the PhysX views it
already updates. K4's exit measures `tick_seconds` with and without truth at twenty NPCs on
both simulators; the budget is 1 ms per step.

## 8. Readers

`scensim_launch/scripts/gap_trace.py` reads every schema, by the `episode` line's `schema`:
schema 1's names in a schema 1 file, schema 2's in a schema 2 or 3 file, schema 2's additions
as unknown in a schema 1 file, `cmd_frame` as unknown before schema 3 (the role `model` is
refused there), and `road_condition` as unknown before schema 4. Its record types are a closed
set per schema: a reader refuses a file of a schema it does not know, by the number, at its
first line, so a reader of schemas 1 to 3 refuses a schema 4 file rather than skip its new
records. The gap oracle, `incident_judge` and `scensim.truth` read through it, so they
read every schema; the oracle finds a `model` entity read back from its poses, as any other.
`scensim_batch` writes schema 2. The topic's readers subscribe in the scenario domain with
the stack's DDS settings (`domains-and-dds.md`).
