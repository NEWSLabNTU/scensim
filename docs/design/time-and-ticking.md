# Time and Ticking

How simulation time advances and is observed across CARLA, the scenario bridge (`scenario_world_bridge`), the
Autoware bridge (acb) and SSv2. Authoritative for the clock and the tick; other design
docs point here. History and measurements: roadmap
[015](../roadmap/015-carla-as-time-and-signal-source.md).

## One source of time

Simulation time is CARLA's `WorldSnapshot.timestamp.elapsed_seconds` plus a constant, in
integer nanoseconds (roadmap 051):

```
sim_time_ns = nanos(elapsed_seconds) + BASE_NS     # BASE_NS = 1000 s
nanos(s)    = round-half-away-from-zero(s * 1e9)
```

`BASE_NS` and `nanos` are one definition per language -- `scensim_core::sim_time` (Rust),
`scensim_world_server.protocol` (Python), acb's `clock.rs`, aib's `sim_time.py` -- and
`scripts/test_sim_time.py` (in `just test`) checks that all four agree on the constant and on
a table of rounding cases. `BASE_NS` keeps ROS time away from 0 (ROS's "no clock yet") and
from the small values for which `now() - duration` goes negative in tf2 and Autoware's
monitors.

- **acb** publishes `/clock` from it in every ROS domain, and stamps every message it
  publishes (sensors, odometry, vehicle status, ground-truth objects, traffic signals) with
  the time of the CARLA frame the message was computed from. acb depends on CARLA and
  nothing else: no scensim, no SSv2.
- **The world server** reports it in `LoadWorldReply.sim_time_ns` and `StepReply.sim_time`,
  and **scensim** passes it to SSv2 as `simulation_time_ns` on every `InitializeResponse` and
  `UpdateFrameResponse`.
- **SSv2** (fork, `clock_source:=simulator`) takes its ROS time from that field and
  publishes no `/clock`.

Nothing learns an offset, and nothing is shared, stored or sent: every process computes the
same integer from the frame it holds, so a restarted scensim, world server or vehicle bridge needs
no state to agree. Measured (roadmap 051, K4): with the world server and the bridge just
restarted under a running stack, all 235 distinct stamps of SSv2's V2I signal message equal a
`/clock` value acb published, bit for bit.

## One ticker

CARLA runs **synchronous from scensim's first `Initialize` on, and scensim is the only process that
ticks it.** Nothing else ever advances the world:

| Phase | Ticks |
|---|---|
| Scenario running | scensim, `N = round(step_time / carla_tick_seconds)` ticks per SSv2 frame |
| Initialize → ego spawn | the spawn's own tick (the bridge's), nothing else |
| Between scenarios | none: the world, and `/clock`, are **paused** |
| Map load | CARLA's `LoadEpisode` (see Episode change) |

Idle is a pause, not free-running. A long-lived Autoware sees the gap between two scenarios
as stopped time, as it would in any simulator that pauses. This is what removes, by
construction, the problems free-running caused: `/clock` leaps when the server stalled
while async (2.99 s before a spawn), topic monitors timing out between scenarios as ROS
time ran on with no vehicle, and async frames arriving closer together than acb's 100 Hz
`/clock` cap.

acb needs no free-running world to find its vehicle: it follows `on_tick`, and the ego's
spawn tick delivers the first frame with the hero in it. (Before 015 acb polled
`world.actors()`, which is why sync mode used to be deferred until after the spawn.)

**No idle watchdog.** scensim used to hand CARLA back to async after 10 s without a request
(300 s with an ego) so a dead scenario would not leave the world frozen. That free-running
is what this design removes, and a ZMQ REP socket cannot tell a dead SSv2 from a long pause
anyway. A graceful scensim shutdown still restores async; after a scensim crash CARLA stays paused
until the next scensim takes it (which runs it synchronous anyway). Any other CARLA client that
waits for ticks will wait while no scenario runs.

## Followers: the served Traffic Manager and the tick gate

A process that drives vehicles without ticking (2026-vehicle-consensus' junction harness,
which follows scensim's frames) needs two things from the ticker.

**The Traffic Manager has to live here.** LibCarla steps a synchronous TM only from the
tick of the process that hosts it: `Simulator::Tick` → `SynchronizeFrame` →
`TrafficManager::Tick`, which calls `SynchronousTick` on the TMs in that process's
`_tm_map`; a TM-Client's `SynchronousTick` (`TrafficManagerRemote`) returns at once. A TM
hosted by a follower is never stepped by scensim's tick and has to run asynchronously, on
whatever frames its own thread catches (the harness's cars swerved off their lanes after
a junction that way). With `traffic_manager.serve` (or `SCENSIM_TM_SERVE=1`) scensim starts its TM
with the synchronous world, seeded and hybrid physics off, and keeps it for its lifetime;
the follower connects to `traffic_manager.port` as a TM-Client and leaves the mode alone
(only the TM-Server is set synchronous). scensim sets it asynchronous and shuts it down when it
shuts down. A TM-Client exists only for a port CARLA has registered: a client that comes
too early gets a bind error from LibCarla trying to start a server of its own, so it retries.

**The tick gate** (`tick_gate`, or `SCENSIM_TICK_GATE=host:port`, see `tick_gate.rs`). A
follower whose round takes longer than a frame skips frames. A follower that joins the gate
(`HELLO`, then `DONE <frame>` after each frame, `BYE`) is waited for once per step, before the
step's first tick, for the CARLA frame the previous step ended on, at most
`tick_gate_timeout_ms` (1 s), after which the tick goes ahead and the miss is counted. The
frame waited for is the one the truth stream reports (`TruthFrame.sim_frame`); a step's
substeps and the settling tick after each spawn are not waited for, since no truth frame names
them and no follower could finish them (until 2026-11-21 each cost a timeout: about 4 s at the
spawn of 20 NPCs, 092 K4's exit runs).
A follower silent for 5 s has left. The wait is in scensim's request path before
`world.tick()`, never inside a callback, and is bounded well inside SSv2's reply timeout.
Several followers can join: the gate knows each by the address its datagrams come from, a
tick waits for every one, and misses are counted per follower. ns-3 emulating the network in
lockstep with the world is one (2026-coop-perception phase 024): it acknowledges a frame once
it has run the network up to the next frame's time, so the world never runs ahead of the
network. A follower outside scensim's network namespace needs the gate bound on an address it
can reach: the host setting `tick_gate.bind` (the stack binds the gate there, default
127.0.0.1), or `SCENSIM_TICK_GATE=<address>:7410` for a world server started by hand. Name
that one address rather than `0.0.0.0`: the gate has no authentication, and a gate beyond
loopback logs a `WARN` (#179).

**Commands on the gate** (roadmap 092 K12). A follower that moves entities (an attachment with
`commands:`, a behaviour model on the truth stream) appends their commands to its
acknowledgement: `DONE <frame> [<entity> <speed> <heading> <accel_limit>]...`, `<frame>` the
truth frame's `sim_frame` it answers, speed in m/s, heading in rad in SSv2's map frame, the
acceleration limit in m/s^2. Free-running it sends the same list as `CMD <frame> ...`, which
joins nothing and is never waited for. Commands are in the world server before the tick that
follows the frame they answer, so under lockstep an entity is moved at frame k+1 by the command
that answered frame k: a lag of one frame, by construction, which the truth file records
(`cmd_frame`) and `result.json`'s `commands` checks (`command_lag` otherwise). A datagram is at
most 1472 bytes and a name at most 64, so a scenario commands at most 10 entities; a datagram
over either bound, or one that does not parse, is dropped whole and counted. A command that
answers a frame at or before a floor is stale: dropped, never applied, and counted (`stale`, a
record outside `commands.ok`). The floors are the frame an entity's body was spawned or
destroyed at, and, for every entity, the last step's frame when a new world or run clears the
gate, so a previous run's last acknowledgement, read after the clear, never moves or counts
against the new run. A step whose frame is below a floor (the world's frames started again)
resets that floor, logged. Each entity has one owner (scensim #178): of the followers that sent
it commands, the one whose `HELLO` came last. The run's attachment says `HELLO` when it starts.
A leftover attachment of an earlier run said its `HELLO` before that, or joined by `DONE`
alone. Only the owner's command moves the entity, whatever order the datagrams arrive in. The
others are refused, counted (`foreign`) and logged at `WARN` with both sources. An entity that
passes to another owner, such as a leftover that says `HELLO` again, is counted
(`owner_changes`) and logged too. So is an attachment that legitimately restarts mid-run: its
new process says `HELLO` from a new port. Under lockstep either makes the run an error run
(`command_foreign`), which is visible rather than silent. Task 6 r3b's leftovers commanded every run's walker this way, unseen,
before the rule. Before each tick
the world server integrates each commanded entity's newest command from its owner, as the batch does
(`scensim_batch.core.Models`), and poses it with physics off. `scensim.attachments.CommandGate`
is the follower's side.

## Pilots in lockstep (scensim #201)

A pilot's commands reach CARLA on two asynchronous hops. The pilot's timer fires on whatever
inputs have arrived. acb then applies the command when it arrives, and the world server's next
tick races that. So the same scenario replayed lands the ego's first throttle on frame 0 or 1.
With `pilots.<entity>.lockstep: true` (the `simple` kind on CARLA, `lifetime: run`):

- **The pilot** computes once per frame. A new stamp on acb's velocity report names the frame:
  acb publishes the report every frame, stamped with the frame, so the frame does not depend
  on where the pilot's pose comes from. The pilot waits up to 300 ms for the frame's pose and
  lidar, then stamps its command with the frame's stamp, to the nanosecond. A pose source
  takes part by stamping each pose with the frame it answers; one that does not is a late
  input on every frame.
- **acb follows the tick gate.** It joins with `HELLO` when its vehicle session starts. For
  each frame k it waits up to 600 ms for the command stamped with k's stamp. It applies the
  command with a synchronous batch, so CARLA holds it before `DONE k`, and the gate holds tick
  k + 1 until then. A frame that runs out of time before the pilot's first command is
  `not_started`, counted apart from the misses. In lockstep the watchdog's stop and the manual
  driver go through the same synchronous apply. acb sends no commands of its own, so the
  owner rule never sees it. Every exit says `BYE`, including the episode-change and
  physics-drift exits, which skip destructors. An ego respawn starts a new acb, which says
  `HELLO` again and appends to the same frame log; that is not an owner change.
- **The waits nest:** the pilot's < acb's < the gate's `tick_gate_timeout_ms`. Otherwise a late
  input would become a gate miss before acb counts its own, which blames the wrong hop. The
  gate waits once per SSv2 step, so lockstep needs one CARLA tick per step (a world config
  without `carla_tick_seconds` runs `substeps` ticks, as the server reads it). The project
  check, and so the stack, refuses either by name.
- **A miss is an error run** (`pilot_lag`): a frame answered without its command, or a command
  computed on late inputs. A run that ends before SSv2 initialized keeps its own error kind.
  The pilot logs each relay command (set_goal, stop, clear_goal, speed_limit) on the frame it
  took effect from; a frame whose computation raises is logged at ERROR and the next frame is
  computed.
- **The goal takes effect on a frame named from the storyboard's start** (scensim #201 item 3).
  SSv2's concealer sends the goal after polling Autoware's state on wall time, and SSv2 starts
  its storyboard on the first step on which the ego is engaged, also on wall time, so neither
  the goal's arrival nor NPC start is a fixed frame. The bridge sees `npc_logic_started` in
  step and sends `story_start` (that frame's stamp and the period) through the relay; the pilot
  reports DRIVING when it takes the goal, so SSv2 can start, but holds the goal until
  `start + story_start_frames` frames (4) and plans on that frame's pose. Before the story
  starts it holds the car still; from the story's start to the goal's frame it keeps the
  car's speed (acceleration 0, logged as mode `keep`), so a scenario that starts the ego
  moving is not braked while the goal waits (scensim #201 round 4). Commands that come
  behind a held goal follow it on that frame, in order. A goal whose frame had gone by when
  the story's start arrived takes effect on the next frame and is counted (`command_late` in
  `pilots.<entity>.lockstep`, `held_goal` and `command_late` on its frame's log line). A stop,
  clear or speed limit during the story still takes effect on arrival. Both sides log every frame into the run's directory
  (`lockstep-acb-<entity>.jsonl`, `lockstep-pilot-<entity>.jsonl`), and the result has
  `pilots.<entity>.lockstep`. A pilot with `aeb_ttc` adds `aeb` to its line: the source's
  `ttc` and `gap`, the lidar corridor's own `corridor_gap`, whether the brake is latched
  (`braking`), and with `predict: crossing` each side's track (`d` from the corridor's edge,
  `gap` ahead, `n` sweeps held, `vlat` toward the corridor). Infinite values are null. So a
  run that never brakes shows why: nothing in the corridor, or seen too late (scensim #411).

Free-running, the default, nothing changes. A free-running pilot, the `simple` kind without
`lockstep` included, does not offer `story_start`: the relay answers the bridge's
`story_start` for it with `UNSUPPORTED`, which is intended, the bridge logs `story_start not
used, as intended` at INFO, and the pilot's goal takes effect on arrival (issue 344).

## Tick granularity

```
SSv2 frame   step_time = realtime_factor / global_frame_rate   (0.05 s at 20 Hz)
 └─ CARLA tick   fixed_delta_seconds = carla_tick_seconds        (0.05 s)
     └─ PhysX substep  max_substep_delta_time × max_substeps     (0.003125 s × 16)
```

- **The CARLA tick is pinned** (`carla_tick_seconds` in `bridge_config.yaml`): sensors are
  tuned to it, not to the SSv2 frame. The ego LiDAR fires once per tick at a 20 Hz rotation,
  so one tick is one full sweep only at 0.05 s; the IMU's spacing against gyro_odometer's
  0.2 s tolerance is the tick too. The SSv2 frame rate only decides how often SSv2 (and
  ROS time) advances: 2 ticks per frame at 10 Hz, 1 at 20 Hz.
- **Physics substeps** are internal to a tick and invisible above CARLA. CARLA requires
  `max_substep_delta_time × max_substeps ≥ fixed_delta_seconds`; scensim wants ≤ 2 ms substeps
  and clamps to CARLA's 16, so a 0.05 s tick runs 16 × 3.125 ms.
- **Control** from Autoware is applied by acb when it arrives and takes effect at the next
  tick, so a command waits at most one CARLA tick (50 ms).

## What SSv2 sees in a frame (roadmap 092 K2.4)

SSv2's tick t runs, in order (the interpreter's `evaluate_storyboard`, `API::updateFrame`):

1. the storyboard's evaluate;
2. the status exchange (`updateEntitiesStatusInSim`): every entity's canonical status out, the
   ego read back from the world as it is now, w(t-1), the frame tick t-1 stepped to;
3. `entity_manager`'s update: SSv2's default vehicles, their next poses;
4. `UpdateFrame`: the world steps to w(t); the clock advances;
5. the context (`/simulation/context`) is published, at the time after the step.

So in tick t the storyboard sees the ego at w(t-2), a frame behind the latest world: in the
truth, the ego's `ssv2` pose at frame f is its `sim_pose` at f - 1, exactly. A condition on
the ego (ReachPosition, Speed, ...) fires a frame after the world got there. The storyboard
sees the NPCs at their canonical poses, the ones the world reaches a frame later, and SSv2's
default vehicles see the ego just read back, w(t-1); the poses they make go out with tick
t+1's status and are in the world at w(t+1), so per world frame a default vehicle at frame f
reacted to the ego at f - 2 (k24_npc_stops_for_ego, 2026-11-22, before the batch took box centres: its follower agreed
to 0.072 m with that view, against 0.159 m a frame later and 0.199 m on the current ego). This is SSv2's order, not the bridge's: no
reply of the world's reaches the tick's evaluate, and a predicted ego would be invented state.
The fork does not change it (it stays close to upstream; AWSIM's pattern is the same). A storyboard log line's `sim` is the time after the step, a step after the evaluation
that made the change, except an exit's: `exitSuccess` and `exitFailure` throw in the evaluate,
and the line is published before the step, at the evaluation's own time. The scenario time is
a sum in a double (`SimulationClock::update` adds `realtime_factor / frame_rate` each tick), so
after 600 ticks of 0.05 s it is 30.0000000000003 and `SimulationTime > 30` is already true at
tick 600. Precisely, it is A(S + k) - A(S): A that sum from the node's start and S the ticks
before `startNpcLogic`, so its rounding depends on S, and a time trigger on an exact multiple of
the step agrees with the batch only at the seats run's own S (between S = 1 and S = 19,
`t > v` decides differently at 68 of the first minute's 1200 boundaries; issue 195,
`test_simulation_time_seats.py`). SSv2's first evaluation is a tick after `startNpcLogic` (that tick has no time yet
and starts the controllers), at scenario time dt. The batch executor reproduces all of it
(`batch-executor.md` section 8): its step k evaluates after the step's physics, on the world of
frame S + k, so its storyboard and SSv2's default vehicles read the ego of two steps before, the
storyboard the NPCs of this one.

## Lockstep and paced (roadmap 092 K4)

SSv2 already paces itself. Its interpreter steps the storyboard on a wall timer of
`1 / frame_rate` seconds (`create_wall_timer`), and each step advances simulated time by
`step_time = global_real_time_factor / frame_rate`. With a factor of 1 a run that keeps up runs
in wall time; a step that takes longer than its period delays the next one, and the timer does
not catch up, so the delay stays. Nothing records it today.

A stack on a target board (`ml-training-interface.md`, the board in the loop) runs in wall time,
so for it that delay is the measurement that matters: a world that falls 100 ms behind the
board's clock gives it stale state. Two modes, in `testbench.yaml`:

```yaml
clock: {mode: paced, max_lag_s: 0.05}    # default: {mode: lockstep}
```

- **lockstep** (the default, today's behaviour): simulated time advances one step per SSv2
  frame, however long the step takes, and `global_real_time_factor` may be anything. The lag is
  recorded, never judged.
- **paced**: simulated time is held to wall time. It requires `global_real_time_factor: 1`
  (`testbench check` refuses another). The world is never run ahead of wall time, and is not
  hurried to catch up when it falls behind: a burst of fast steps would compress simulated
  time against the board's clock, which is worse than a lag. A run whose lag exceeds
  `max_lag_s` is an error run, excluded from rates, with the lag in its reason: its verdict
  says nothing about the stack, since the stack saw a slower world than it was built for.

**The lag** of frame `k`, from the scenario's first frame `0`, in wall seconds:

```
lag_k = (wall_k - wall_0) - (sim_k - sim_0) / global_real_time_factor
```

positive when the world is behind wall time. `wall_k` is the bridge's monotonic clock when the
world's state for frame `k` arrived (ns since the episode began), recorded in the truth file's `frame` line as `wall_ns` (schema 2,
additive; a reader of an older file finds it absent). The bridge measures it, so the same holds
on CARLA and Isaac. The runner reads it back after the run (`scensim.truth`), and `result.json`
records, in both modes:

```yaml
clock: {mode: paced, max_lag_s: 0.05, frames: 400,
        lag_s: {max: 0.031, p50: 0.004, p99: 0.022, final: 0.012}, frames_over: 0, ok: true}
```

`ok` is false, and a paced run an error run, when any frame's lag exceeds `max_lag_s`; a
lockstep run's `ok` is always true. A run with no truth file (`logging.gap_trace: false`)
cannot be paced, and `testbench check` refuses that combination.

**What bounds a run's speed on seats: SSv2.** Measured 2026-11-21 on host 243 (092 K4's exit
runs: bench's `town01_npc_20`, 20 NPCs on Town01, CARLA 0.9.16, a loaded host): the median
wall time between frames was 232 ms, about 4 frames a second, while the bridge processed a
frame in 0.7 ms (p50) and the world server's tick took about 5 ms. So 60 s of simulation took
about 5 minutes, and both paced runs were error runs, their lag growing to 240 and 250 s.
SSv2's interpreter and its traffic simulator, not the bridge or the world server, set the
throughput of a seat with that many NPCs. A paced study (the board in the loop) and any seats
evaluation counted in runs per hour (094) are bounded there.

## Episodes and vehicle stacks

An **episode** is one simulator world: on CARLA, one world id, from its load until the next
load or the server's death. CARLA restarts `elapsed_seconds` at 0 in every episode, so time
is monotonic within an episode and only there. ROS has no general answer to a clock that goes
back -- tf2 clears its buffers, Autoware's EKF, NDT and planners keep their state -- so
**an episode change ends every vehicle stack**, and the stack comes back in the new episode.

- **The vehicle bridge ends its stack before the stack can see time go back.** acb attaches
  to the episode it first sees. When a frame or the hero belongs to another episode (a world
  load, or a reconnect that finds a restarted CARLA), it logs the change naming both world
  ids, flushes its log and exits with status 3, before publishing anything stamped in the
  new episode. `acb_bridge` is declared `on_exit="shutdown"` and never respawned, so its exit
  takes the whole Autoware stack with it. Any future simulator's bridge must do the same
  (part of the I5 contract, [vehicle-side](vehicle-side.md)).
- **The backstop is the profile's `clock_guard`**, a required node in every Autoware stack
  (`sim_clock_guard:=true`): it ends the stack the moment `/clock` steps back, whichever
  simulator published it.
- **The stack comes back** through roadmap 030's restart path. `scripts/carla_up.sh` starts the
  ego stack under `scensim-agent supervise`, which starts it again (same map) when it ends; a stack
  on another map than the scenario's is stopped through its supervisor and replaced by one on
  the scenario's map. That one attaches to the old episode and ends once more at the
  scenario's load, so a town change costs two stack starts. `run_suite` waits for a
  supervised agent whose stack ended to register again before the next scenario.
- **The protocol** carries `episode_id` in `LoadWorldReply` and `StepReply`; the bridge logs
  when it changes. Loading the same world again keeps the episode (scensim skips `load_world`
  when the town matches), and the conformance check holds a server to that.
- **A scenario never spans an episode change**: the load happens at `Initialize`, before
  the scenario's first frame. Between scenarios inside one episode nothing ticks (the pause).
- **acb stand-alone** (`just sim`) loads its town before it starts, so the demo scenario
  finds it loaded and acb attaches to the episode that stays.
- **Isaac, a deviation**: the Isaac world server's time is monotonic over its whole lifetime
  and aib's `/clock` lives in that process, so an Isaac stack is not ended by a world load;
  `isaac_up.sh` restarts a stack on another map, and `clock_guard` covers a restarted world
  server, whose time starts again. Nothing may depend on a server keeping time across
  episodes.

`load_world` keeps `reset_settings = false`: the new world stays synchronous, and loads stay
fast (2.3 s measured against 44 s and more with the default, which reverted the world to
asynchronous and let it free-run).

Before roadmap 051 a stack lived through a world load: an episode epoch carried time across
it, kept by two copies of one rule (scensim's and acb's) that had to agree to the nanosecond, a
frame count around `load_world`, a clock file for scensim restarts and a marker actor for bridges
joining late, with an accepted case where the two still drifted apart (roadmap 016, gap 12).
All of it is gone; [roadmap 015](../roadmap/015-carla-as-time-and-signal-source.md) and
[051](../roadmap/051-target-shape.md) have the history and the measurements. The cost is a
stack restart per town change and per CARLA restart.

## Requirements on the CARLA server

- **Never `-quality-level=Low`.** At Low, CARLA 0.9.16 segfaults on `load_world` to another
  town and hangs on `reload_world` (UE 4.26 landscape render task reads a texture the level
  swap freed; carla-simulator/carla#4940). acb's `third_party/carla/run.sh` defaults to Epic.
- **Read snapshots without waiting for a tick.** In synchronous mode nothing ticks unless scensim
  does; a snapshot call that waits for the next tick blocks until its timeout.
