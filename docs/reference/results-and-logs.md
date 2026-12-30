# Results and logs

What a run leaves, where, and what each file holds. The verdicts are explained in
[Verdicts](../explanation/verdicts.md); the commands that read them are `scensim runs
list|show|why|summary|prune` ([Commands](commands.md#scensim-runs)).

## Where

```
<logs>/<project name>/
  stacks/<stack id>/   stack.json  events.jsonl  proc/<group>/...   one per stack
  seat-<n>-current  -> stacks/<stack id>          the live stack on seat n
  runs/<run id>/       one per run (below)
  suites/<suite>[_shard-i-of-n]/   links to its runs, summary.csv, rollouts.csv, ...
  suites/rollouts-<scenario>/      the same, for a scenario run more than once
<project>/runs  -> <logs>/<project name>/runs
```

`<logs>` is the host settings' `logs:` (default `~/.local/state/scensim/logs`); keep it on a
fast disk, since every process of a stack writes there. A stack id is
`<time>_seat<n>`; a run id `<time>_<scenario>[_<name>-<value>...]_r<k>`.

`stack.json` is the stack's record: its fingerprint (hashes of `testbench.yaml` and `scensim.lock`,
the pilots, the workspace's build commits), seat, domains and ports, processes, maps, its
current map, each pilot's entity, kind, domain and readiness, and `state` (`ready` once
every stack pilot is). A run refuses a stack whose fingerprint is not the testbench's.

## A run's directory

| File | Level | Holds |
|---|---|---|
| `result.json` | result | the verdict and its first cause, the scenario, events, metrics, pilots, provenance (below) |
| `resolved.yaml` | result | everything the run was given, after defaults |
| `junit.xml` | result | SSv2's verdict as JUnit |
| `scenario.xosc` | result | with a layout or zone knob bound: the run's copy of the scenario with the layout's props and the zones' `scensim.zone.<id>.<field>` properties, the file SSv2 ran (`resolved.yaml`'s `scenario.copy` names it and its sha256, and lists the zones it set) |
| `timeline.jsonl` | result | one event per line, by wall time (below) |
| `scensim_fault.jsonl` | result | with a `scensim.fault` action: one line per call, as `scensim.fault` saw it (`id`, `entity`, `kind`, `sensor`, `duration_s`, `value`, `exit`, `message`); `faults` below reads it |
| `judges/<name>.json` | result | each judge's record |
| `attachments/<name>/` | standard | each attachment's console and what it wrote ([attachments](project-file.md#attachments)) |
| `contacts/` | result | the bridge's contact report for each ego run of the scenario, unless `world.contact_report_dir` is set: `contacts`, what the ego's collision sensor saw, and `npc_contacts`, what each tracked NPC's own sensor saw (on CARLA 1.0 a strike on the ego's open door is only there; see [Doors](#doors-and-contacts)) |
| `gap_trace/` | standard | unless `logging.gap_trace: false`: the run's truth file, the bridge's gap trace for each episode of the run (SSv2's world and the simulator's, frame by frame; [the truth stream](../design/truth-stream.md)), and the gap judges' findings beside it |
| `ecu_inputs/` | standard | with `isaac.record_ecu_inputs: true`: each ego's onboard-computer inputs, one file per ego spawn, `<UTC time>_<ego>.jsonl`. Each file has a `start` line, the warm-up's steps (`warm_up`), a `frame` row per world step with its physics steps in `ecu_in` (`t`: the sim time at the frame's end, s), and an `end` line. Every `ecu_in` step of a file, in order, replays through a fresh `sim_vehicle_ecu.Ecu` (`ecu.step(*aib.ecu_inputs.from_json(step))`) bit for bit; a step inside an actuator fault's window carries `actuator_faults` |
| `context.jsonl` | standard | with a judge that `needs: [context]`: SSv2's storyboard state changes, one per line (`sim`, `element`, `from`, `to`) |
| `cores/` | result | only when a process crashed during the run and left a core in apport's directory: copies of the cores (host setting `cores`: at most 2, none that would leave under 20 GB free), each crashed process's ROS file log (`*_<pid>_*.log`) in `ros-<pid>/`, and `cores.json` listing every core found, its pid, executable, size, and whether it was kept or why not |
| `logs/<group>/` | standard | every stack process's log for the time of the run (a slice), SSv2's own logs (`logs/ssv2/`), `lifetime: run` pilots' logs |
| `record/<entity>/` | full | a rosbag (sqlite3, not mcap) of the pilot's key topics, from the moment every pilot is ready until SSv2 ends |
| `host.json` | full | samples of the host's load |
| `record/scenario/` | debug | every topic of the scenario domain (and every topic of each pilot domain in `record/<entity>/`) |

Groups: `simulator`, `bridge`, `relay`, `pilot-<entity>`, `scenario`, `judge`. The key
topics at `full`: the ego's state, the control command, the vehicle status, the detected
objects, the trajectory, and `/scensim/wheels` on Isaac; `logging.topics` replaces the list.
Any other file in the run directory (a pilot's or a judge's own output) is kept at `debug`, or
at `standard` and up when a judge names it in `reads`.

A run's `capture` sets what it records; `keep` reduces it per verdict once the verdict is
known ([The testbench file](project-file.md#logging)). A run that failed or ended in error, a
run a judge found `failed` or `error`, and a run with a contact of the ego in `contacts/` keep
everything, whatever `keep` says. That contact is one in a report's `contacts` list: a strike
that shows only in `npc_contacts` (an open door's, on CARLA 1.0) does not keep the run.

## `result.json`

Schema `swb.result/1`:

```json
{
  "schema": "swb.result/1",
  "run_id": "2026-11-14T10-21-07_cut_in_gap6_yield_r2",
  "verdict": "passed | failed | error",
  "reason": "first cause, one line",
  "scenario": {"file": "...", "sha256": "...", "parameters": {}, "repetition": 2,
               "seed": 1002},
  "ssv2": {"junit": "junit.xml", "failures": 0, "errors": 0, "message": "..."},
  "events": [{"t_sim": 18.4, "t_wall": "...", "type": "collision.vehicle",
              "entity": "ego", "other": "cut_in"}],
  "metrics": {"duration_s": 24.0, "route_completion": 0.62},
  "pilots": {"ego": {"kind": "autoware", "vehicle": "tesla_model3",
                     "inputs": ["sensors"], "version": "..."}},
  "provenance": {"scensim": "<commit>", "submodules": {}, "simulator": "carla",
                 "swb_lock": "sha256:...", "spec_hash": {"ego": "..."},
                 "host": "...", "gpu": "...", "stack_id": "...",
                 "launcher": "play_launch | ros2",
                 "carla": {"owner": "started", "version": "0.9.16", "argv": ["..."],
                           "quality": "epic", "args": [], "applied": true}}
}
```

`provenance.swb` is the commit the install was built from (`+dirty` when the checkout had
uncommitted changes then) and `provenance.built` when; `provenance.checkout` is the
checkout's commit at run time, present only when it differs. An install built without the
workspace's build recipe (a plain `colcon build`) records the checkout's commit at run time
as `scensim`.

`provenance.launcher` is the launcher the stack ran its launches with (the host setting
`launcher`, resolved), so runs under play_launch and `ros2 launch` can be told apart.

`provenance.carla` is the CARLA the run ran on (CARLA only). It holds:
- `owner`: `started` by the stack, or `external`;
- `version`;
- `argv`: the command line it was started with;
- `quality` and `args`: the effective [`carla:` settings](project-file.md#carla);
- `applied`: false when the stack did not start that CARLA, so they did not apply.

`provenance.isaac` is the lag of the Isaac lidar behind its pose that the run's physics rate
implies (Isaac only). The RTX lidar casts from the pose before a frame's first physics substep,
while its scan is stamped at the frame end ([issue 196](../issues/196-a-lidar-scan-on-isaac-is-stamped-about-30-ms-after-the-pose-it-was-rendered-from.md)).
It holds `physics_hz`, `substeps_per_frame` (each SSv2 frame split into steps no longer than
one over the rate), `lidar_lag_s`, which is (substeps a frame - 1) / `physics_hz`, and `basis`.
The lag is computed, not measured: the formula matched the lag measured at 20, 40 and 60 Hz
under 20 Hz frames within 1 ms, and `basis` says "extrapolated" for any other rate or frame. At the default 60 Hz and 20 frames a second it is 33.3 ms, about 0.37 m at 40 km/h.
A result that compares lidar points with the truth should allow for it.

`provenance.not_applied` is, per car, what its spec says that the simulator did not apply
(roadmap 091 W24), from the car's generated CARLA file. On CARLA, that is a `body.contact`,
because CARLA has no per-actor physics material. On CARLA 1.0 it is also what Chaos keeps from
the blueprint's asset. It is absent when nothing was left out.

`world_seed` is the seed the world ran with (scensim #29). Before the scenario starts, every
run hands the bridge its record's `seeds.world`, or no seed for a run without a record, so no
run inherits another's. `sent` is that seed (`null`: none); `applied`, the seed the world
server used; `source`, where it came from: `run` (the one sent), `config` (none was sent and
the world server's configured seed applied), `none` (the world has no randomness a seed
drives, Isaac today; `applied` is then 0); `""` from a world server older than the seed, and
`unknown: ...` when the bridge did not answer the read-back. A bridge that refuses the seed,
or does not answer, is an `infra` error (`stack`).

Two other seeds are not the record's. SSv2's own IMU noise seed stays fixed at 0
(`openscenario_interpreter` sends it with `AttachImuSensor`), and it reaches no scensim run:
the bridge refuses SSv2's sensors, and the vehicle bridges publish the ego's (#29).

`gnss_seeds` is the seed each CARLA stack pilot's GNSS receiver ran with (#148). A stack pilot
outlives the runs it serves, and its acb builds the receiver's noise at each spawn of its car
from `gnss_noise_seed` as it holds then. So before the scenario starts, every run sets that
parameter on the pilot's `acb_bridge` (in the pilot's domain) to its record's
`seeds.pilots.<entity>`, else the run's own seed, and a run and its replay see the same noise
while two draws of a claim see different noise. Per entity, `sent` is the seed set and `applied`
the one the receiver logged at the spawn (`GNSS <frame>: ... seed N` in acb_bridge's `out`). A
refusal, a receiver that logged none, or one that took another seed is an `infra` error
(`stack`). It is absent when the run set none: a run's own pilot (`lifetime: run`) and a pilot
without a vehicle side. On Isaac the receiver is aib's, built in the world server at each spawn
of the ego: the run sets the same parameter on the world server's ego node (`/isaac_vehicle`,
in the ego pilot's domain), and `applied` is the seed the server logged for it
(`GNSS <rig>: ... seed N (gnss_noise_seed)`). An Isaac stack has one pilot with the vehicle
side, so one seed per world server; a receiver with no error (`gnss_noise_enabled: false`)
takes none. A seed that reached the receiver is the pilot's in `sample.pilot_seeds`; a stack
pilot whose kind uses no seed and whose GNSS took none says so in `sample.unbound`.

Event types: `collision.vehicle`, `collision.pedestrian`, `collision.static`, `red_light`,
`off_lane`, `stuck`, `route_complete`, `pilot.restart`, `stack.error`.

Metrics: `duration_s` (from SSv2's start to its end), and the bridge's frame budget for the
run. The bridge reports its time per frame every 200 frames (10 s at 20 Hz); a run's
metrics are those reports':

| Metric | |
|---|---|
| `frame_windows`, `frame_count` | the reports, and the frames they cover |
| `frame_p50_ms` | the bridge's own time per frame: the median of the reports' medians, weighted by frames |
| `frame_p95_ms`, `frame_max_ms` | the largest report's 95th percentile and maximum: never below the run's own |
| `tick_p50_ms`, `tick_p95_ms`, `tick_max_ms` | the same for the simulator's step |
| `frames_over_budget`, `ticks_over_budget` | frames over 25 ms of the bridge's time, steps over 100 ms |

The last frames of a run, fewer than 200, are in no report, so a run shorter than one
report has no frame metrics (they are absent, not zero).

`error` is present on an error run only: `{"kind": ..., "message": ...}`, the first cause as a
class a report can count (`scensim runs coverage` lists the error runs by kind). The kinds:

| `kind` | the run is an error run because |
|---|---|
| `stack` | the stack's side failed: a world server or bridge error |
| `pilot` | a pilot never became ready, or was lost during the run |
| `ssv2` | SSv2 did not start or end, reported an error, or wrote no usable JUnit |
| `scenario` | the scenario cannot be read or run here |
| `knob_refused`, `knob_mismatch` | a bound knob the world cannot honour, or whose read-back differs (a `weather:` read-back on CARLA is recorded, not judged: issue 171; a zone knob is judged from the truth's first `road_condition` record read back after a step, in `knobs.<knob>.zones`: per zone `sent`, `expected`, `read`, `frame`, `ok`, and `off`, the fields that differ; no such record is a mismatch too; a knob's `surface_map` is judged from the first such record that names a map, in `knobs.<knob>.surface_map`: `sent`, `read`, `frame`, and stays `read: unverified` when none does: scensim #30) |
| `attachment` | a required attachment failed |
| `clock_lag` | a paced run fell behind wall time by more than its budget |
| `command_lag` | under lockstep, a commanded entity's commands were not the previous frame's at every frame (`commands` below) |
| `command_foreign` | under lockstep, a process other than the run's attachments sent commands for a commanded entity, or an entity passed to another sender: a leftover attachment, say (`commands` below; scensim #178) |
| `pilot_lag` | a pilot in lockstep missed a frame: its control was not applied before the frame was answered, or it was computed on late inputs (`pilots.<entity>.lockstep`: `frames`, `misses`, `not_started` (frames before the pilot's first command, not misses), `input_misses`, `wait_ms` p50/p95/max; scensim #201) |
| `knob_profile` | a knob profile the world did not follow within its tolerance, or whose read-back the gap trace lacks |
| `fault_refused` | a sensor or actuator fault the scenario asked for did not happen: the vehicle side or the relay refused it, `scensim.fault` refused its line, or the call never reached the relay (`faults` below; scensim #198, #196, #251) |
| `door_refused` | a door the scenario opened or closed with `scensim.door` did not move: the world server offers no doors, the car's model has none, the entity is unknown, the bridge refused the request or was not reached, or `scensim.door` refused its line (`doors` below; scensim #387) |

`debug` is present on a debug run only: the debug options its stack had, today
`["direct_localization"]` (the autopilot was given the true pose). Its verdict is judged as any
run's, but the run never counts as an evaluation: its line ends with `[debug:
direct_localization; not an evaluation]`, `scensim runs` lists it as `passed (debug)` (or
`failed (debug)`), and `scensim run` exits 4 whatever the verdict.

`clock` is the run's clock ([`clock:`](project-file.md#the-clock)): its `mode`, the frames
measured, and their lag behind wall time in seconds, `lag_s: {max, p50, p99, final}`, with
`frames_over` (frames beyond `max_lag_s`) and `ok`, and the run's `global_real_time_factor`
when it is not 1. A lockstep run records its lag and is
always `ok`; a paced run over its budget is not, and is an error run (`clock_lag`). It is
absent when the truth file has no wall stamps (`logging.gap_trace: false`).

`commands` is present when the run commands entities (an attachment with `commands:`, such as
a behaviour model on seats): its `mode` (`lockstep` or `free`), and per commanded entity
`commanded_frames` (frames a command moved it), `held_frames` (frames before SSv2 started its
NPCs, which carry no command: a model waits for them, as SSv2's own NPCs do),
`uncommanded_frames` (other frames before its first command), `lost_frames` (frames after its
first command with none), `unmatched_frames` (commands answering a frame the truth does not
have) and `lag_frames: {p50, p95, max}`, the frames from the truth frame a command answered to
the frame it moved the entity in. Then the world server's counts since the world loaded:
`unknown_entity`, `gate_misses`, `malformed`, `stale` (commands dropped as older than the
entity's body or the run; a record, never a failure), `foreign` (commands refused because
another sender owns the entity) and `owner_changes` (times an entity passed to another sender).
An entity's owner is the sender whose `HELLO` came last, normally the run's own attachment. The
world server's log names every refused sender. `ok` holds under lockstep when every
frame after an entity's first command has lag 1, with at most one uncommanded frame and no lost
or unmatched frame, and nothing is foreign and no entity changed owner. Otherwise the run is an
error run: `command_foreign` for a foreign sender or an owner change, else `command_lag`. An
attachment that legitimately restarts mid-run also changes the owner (its new process says
`HELLO` from a new port), so it ends the run this way too, visibly rather than silently. Free
running, these are a record and `ok` is true.

`faults` is present when the scenario ran a `scensim.fault` action
([sensor faults](../design/sensor-faults.md), [actuator faults](../design/actuator-faults.md)):
one entry per call, in order, with the call's `id` (`<run_id>-<8 hex>`), `entity`, `kind`,
`sensor` and `duration_s`, its `status` (`applied` or `refused`, with `reason`), and for an
applied one the window the vehicle side gave, `onset_sim_ns` and `end_sim_ns`: what is stamped
(a sensor's measurements) or applied (an actuator's commands) in `(onset, end]` was faulted.
On CARLA an actuator window's end has half a frame of tolerance, `(onset, end + step/2]`:
CARLA's frame stamps gain about 1 ns a frame, and without it the window's last frame fell
just outside (scensim #363). An actuator window covers round(duration / step) frames there.
`affected`, the count, comes when the vehicle side reports the fault over, one second of sim
time past its end; a fault that ends within that second of the scenario's end has none. It
counts the measurements held back for a sensor fault, and for an actuator fault the frames
covered on CARLA or the ECU steps on Isaac.

A call whose line `scensim.fault` refused is recorded in the words the line resolved to, its
`$parameters` given the run's values (scensim #362). Its `duration_s` is `null` when the line
names no usable duration; only a refused entry may have a `null` one.

For an actuator fault `sensor` holds its target (`drive`, `brake`, `brake.front`, `brake.fl`,
`steering`, ...), the field the vehicle side reads it from. Every entry also has two keys,
present and `null` where they do not apply, a sensor fault's both:

| Key | What |
|---|---|
| `value` | the kind's parameter as the vehicle side ran it (its record's), else as asked: `remaining` for `drive_loss` and `brake_loss` (the kind's default 0 when the line gave none), `rate` for `steer_assist_loss` (default 0.2); `null` for a kind without one. Never NaN: result.json is strict JSON |
| `approximation` | what the simulator does in the fault's place, where the vehicle side names it: CARLA's, which acts on its one throttle, brake and steer (`throttle x remaining`, ...); `null` on Isaac, where the fault acts in the car's ECU |

The run reads the calls from `scensim_fault.jsonl` and their outcome from the relay's ledger. A
refused fault, a call the relay never saw (`scensim.fault` could not reach it, say), or a line
`scensim.fault` itself refused (an unknown kind or target, a value out of range, a parameter on
a kind that takes none: its entry's `reason` is `its line was refused: ...`, with the kind,
entity and target as far as the line gave them, else `""`, and `duration_s` `null` when the line
gave none; scensim #251) makes the run an error run, `fault_refused`: the scenario did not
happen as written.

`doors` lists the scenario's door commands in the order they ran (scensim #387), and is absent
from a run that gave none. A scenario opens or closes a car's door with a
`CustomCommandAction`, which SSv2 runs as the command `scensim.door`:

```xml
<CustomCommandAction type="scensim.door">parked FL open</CustomCommandAction>
```

The words are the entity, the door (`FL`, `FR`, `RL`, `RR` or `ALL`) and `open` or `close`.
The command calls the bridge's `~/set_door`, which sends the world protocol's `SetDoor`, and
SSv2 waits for it, so the door moves from the next tick, on the same frame in every repeat.
Each entry holds:

| Key | What |
|---|---|
| `sim_time` | the bridge's simulation time, s, when the world server answered, on the stack's clock (1000 s plus the time since the episode began, as every scensim stamp): a door opened 1.3 s in reads 1001.3; `null` when the bridge was not reached |
| `entity`, `door`, `open` | what the line asked; `open` is `null` for a line `scensim.door` could not read |
| `result` | `APPLIED`, `UNSUPPORTED_SIMULATOR` (the world server offers no doors), `UNSUPPORTED_VEHICLE` (the car's model has none), `UNKNOWN_ENTITY`, `REFUSED` (the bridge or the world server refused the request), `NO_BRIDGE` (not reached) or `UNREADABLE` (the line) |
| `detail` | why, when it was not applied |

The run reads the calls from `scensim_door.jsonl`. Any result other than `APPLIED` makes the
run an error run, `door_refused`, because the scenario did not happen as written. SSv2 itself
ignores the command's exit status.

Which cars have doors depends on the simulator. CARLA has no blueprint attribute for doors, so
the CARLA world server keeps a measured list per CARLA version (scensim_carla_world's README,
"Doors"). An open door is a collision body, and lidar sees it, but the car's bounding box does
not grow, so anything that works from bounding boxes does not see the door, SSv2's collision
condition among them. The Isaac world server offers no doors.

### Doors and contacts

On CARLA 1.0 the ego's own collision sensor does not report a strike on its open door either
(scensim #403). An open door is a body of its own whose hits CARLA does not report to the
ego, so the ego's `contacts` list stays empty. The other party's sensor does see it:
the strike shows in the contact report's `npc_contacts`, from the NPC's side, with `name` the
ego. Judge a door strike from `npc_contacts` entries whose `name` is the ego, as well as from
`contacts`. Its blind spot is anything without a collision sensor of its own. Only tracked
NPC vehicles carry one (bicycles among them), and only while the CARLA world server's
`npc_contact_sensors` is on (the default). So a pedestrian, an NPC the bridge does not track,
and a prop or other static object struck by the open door appear in neither list. A closed
door is part of the car's body, so a strike on it should show in `contacts` as usual (not yet
measured). CARLA 0.9.16 has not been measured either.

## The timeline

`timeline.jsonl`: one JSON object per line, `{t_wall, t_sim, group, event, ...}`, ordered
by wall time: the run's start and end, each pilot's readiness, SSv2's milestones, judge
events, and every log line at WARN or above in any slice. `scensim runs show <id>`
prints it as a table; `runs why <id>` prints its first WARN or ERROR and its group.

A call scensim makes to the bridge's services (`set_run_seed`, `get_run_seed`, the knob
profiles, the weather) that fails or times out adds a `ros_call.failed` event: the
`service`, the `argv`, the scenario `domain`, `timeout_s`, `elapsed_s`, `timed_out`, `exit`,
the last 4000 characters of the CLI's `stdout` and `stderr`, and `stage`, how far
`ros2 service call` got ("printed nothing", "the service never became available", or "the
request was sent and not answered"). The run's reason names the stage too (issue 392).

A slice holds what the launcher wrote, and the two launchers lay it out differently.
play_launch writes `<time>/node/<name>/out` and `err` per process (`load_node/<name>/` for
a component in a process of its own), and its own lines to `console.log`. `ros2 launch`
writes everything a process prints (its standard output and error) to `console.log`,
each line led by `[<name>-<n>]`; beside it are rcl's `<executable>_<pid>_<ms>.log` files
and its own `<time>-<host>-<pid>/launch.log`, which hold copies of the console's lines.
The timeline reads each line once: from play_launch's node files and console, and from
the `ros2 launch` console, taking rcl's files and `launch.log` only where no `console.log` is beside
them. A process has the same name under either launcher: without the `-<n>`, the
`_<pid>_<ms>` or a `.py`, and a component in a `component_container` takes its node's
name, as play_launch names its process.

## A suite's table

`summary.csv` has one row per run: `run_id`, `scenario`, `params`, `repetition`, `seed`,
`verdict`, `reason`, `duration`, `judges`, `path`, `overload` (a run of `run --seats` during
which the host was overloaded, and why; empty otherwise), `seats` (how many seats were taking
work when the run started; 1 for a run without `--seats`). The merged `junit.xml` holds one test
suite per run with SSv2's testcases, plus a testcase standing for an `error` (or a
failure) SSv2 did not report.

`rollouts.csv` groups the runs per scenario and parameter set: `scenario`, `params`, `runs`,
`passed`, `failed`, `error`, `pass_rate`, `seeds` (as ranges), `duration_mean`,
`duration_sd`, `duration_min`, `duration_max`, `overloaded` (how many), `seats` (the seat
counts its runs ran at). Simulated durations grow with the seats sharing a host (a few
seconds per run at two seats, more in each seat's first run), so compare them only at one
seat count; a group whose runs ran at different counts lists them all (`1 2`), and the
summary prints a note naming it. `rollout_metrics.csv`
has one row per group and numeric metric of `result.json`: `metric`, `n`, `mean`, `sd`,
`min`, `max`. A scenario run more than once (`--repeat`, `--seeds`, a `--param` list) gets
the same files under `suites/rollouts-<scenario>/`.
