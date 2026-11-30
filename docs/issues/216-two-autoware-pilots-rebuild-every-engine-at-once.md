# 216: two Autoware pilots rebuild every TensorRT engine at once, into one shared ~/autoware_data

**Status:** open, unowned (filed by 139; number from 133, 2026-11-29). No fix yet; the options
are below. **Severity:** medium. A testbench with two `autoware` pilots, started when the cached
engines do not match the TensorRT runtime (a first start, or after the runtime changed), takes
tens of GB of RAM in a minute and can fail a pilot at its engine setup. **Found:** 2026-11-29,
139, re-running Tutorial 4 (`multi_pilot`: two Autowares and CARLA) on main e4863ea9.

## What happens

Every Autoware perception node that runs a TensorRT model looks for its engine in
`~/autoware_data/<model>/`, and rebuilds it when the plan there was made by another TensorRT
version (`Plan was created with a different version of TensorRT! Current version: 10.8.0`,
then `Validation failed for the existing engine file. Rebuilding`) or is missing (`Engine is not
initialized. Retrieving data from network`). Two pilots of one testbench start together, so
both do it at once, for every model, into the same files.

On 139 (60 GB of RAM, CARLA 0.9.16, Autoware 1.5.0 with TensorRT 10.8.0 from
`autoware.tensorrt_lib`), the stack's start, sampled every 30 s (RSS of the user's processes;
other users under 1 GB throughout):

| time | MemAvailable | the user's processes |
|---|---|---|
| 17:26:37 | 46 GB | (start) |
| 17:27:55 | 43 GB | 6 GB |
| 17:28:26 | 42 GB | 11 GB |
| 17:28:56 | 30 GB | 30 GB: CARLA 2.4 GB, each component_node about 350 MB |
| 17:29:31 | 15 GB | 51 GB: about 25 component_nodes at about 2 GB each |
| 17:30:08 | 5 GB | 59 GB: the same, 2.7 to 2.9 GB each |
| 17:30:38 | 2 GB | 61 GB: up to 3.1 GB each |

A guard stopped the run at 17:29:52 (MemAvailable 6 GB), and memory kept falling while the
stack stopped. The pilots' logs: `Applying optimizations and building TensorRT CUDA engine` 11
times in the ego, 14 times in `bg_av_1`; `Plan was created with TensorRT 10.9.0` 11 times (the
cached classifier engines, written earlier that day by a start that had no
`autoware.tensorrt_lib`, so built with the host's TensorRT 10.9). No single process grew
alone: it is the builds, all at once, not a leak.

An earlier start of the same stack, on the host's TensorRT, failed one pilot instead:
`pilot bg_av_1 is not ready: its launch did not load .../lidar_centerpoint (component_node
failed: Exception loading 'autoware::lidar_centerpoint::LidarCenterPointNode': Failed to setup
TRT engine.)`. Both pilots were then building the same engine files at once; a write race on
them is the likely cause, not shown.

**One pilot alone is not much better on this host.** One default-profile Autoware (a
one-pilot testbench given multi_pilot's pilot, `{kind: autoware, vehicle: tesla_model3}`) took
MemAvailable from 47 GB to 9 GB (the user's processes 46 GB) at 18:30:18, from about 11 engine
builds at once. So a default-profile pilot's first start peaks at about 38 GB here; two cannot
fit in 60 GB. Its run (`drive_to_goal`) ended `passed` in 112 s with "composable 140/146 loaded
(6 pending)", and the stack stopped before the builds finished, so no engine was written: a
warm-up must keep its stack up until the pilot reports 0 pending, which `scensim run` does not
wait for (issue [065](065-a-pilot-is-ready-while-its-composables-still-construct.md), where this
run's pass against a half-loaded Autoware is recorded). A pilot on `autoware_profile: scensim`
loads no camera traffic-light models and built nothing (min MemAvailable 36 GB).

On 139, `~/autoware_data/traffic_light_classifier/` now holds two engines built by TensorRT
10.9 (16:04, by the start without `autoware.tensorrt_lib`): every stack on 10.8 rebuilds them
once on its next start.

## The fix, not built

Options, for later:
- serialise the first start's builds: a lock on the engine directory, so the second pilot
  waits for the first's engines and then loads them;
- limit the concurrent engine builds (per host, across pilots), so a first start's peak stays
  within the host's RAM;
- per-pilot engine directories (no race, but every engine built and stored once per pilot);
- check the cached engines against the runtime before the stack starts, and refuse or warn by
  name ("the engines in ~/autoware_data were built by TensorRT 10.9; the pilots run 10.8: warm
  them with one pilot first"), with the command that warms them.

## The fix: a check, then a serial start (243, 2026-11-29; plan approved by 133)

The cached engines' check runs first (step 1); the serial start comes later (step 2), once issue
065's fix gives a pilot's pending composables (`timeline.composables_pending`). The live test is
last: Tutorial 4 on 139 with its 10.9 engines left in place, and its memory minimum predicted
before the run. Two options are out. Per-pilot engine directories fix the race only, since two
pilots still build at once (about 76 GB). A lock or a build limit inside Autoware needs an
overlay of `libautoware_tensorrt_common`; it is left to a later issue, as the only option that
also cuts one pilot's peak.

**Step 1, the check.** A TensorRT plan names the TensorRT that built it in its header:
`ftrt` at byte 0, then major, minor, patch and build at bytes 24 to 27 (`0a 08 00 2b` is
10.8.0.43, the wheel `just setup-tensorrt` fetches; `0a 09 00 22` is 10.9.0.34, CUDA 12.8's).
The layout is not documented, so any other header reads as unknown and is named as such. The
runtime's version comes from `autoware.tensorrt_lib`'s
`libnvinfer_builder_resource.so.<x>.<y>.<z>` (the wheel's `libnvinfer.so.10` carries none). The
check reads the engines Autoware 1.5.0 loads: `<model>/<stem>.engine` beside its `<stem>.onnx`,
in each autoware pilot's `data_path` (its args', else `~/autoware_data`). Other names, such as
an older Autoware's `*.fp16-batch6.engine`, are never loaded and never make a start stale.
`scensim project check` and each stack start print a warning that names the stale engines, the
two versions and the pilots that share the directory, with the host's available memory. On
243, with two autoware pilots, it names the three 10.9 engines in `~/autoware_data` and passes
over the four built by 10.8. The check warns and refuses nothing. With the runtime unknown
(`autoware.tensorrt_lib` unset) it says nothing, and `tensorrt_note` covers that case.

## Step 2, the serial start: design (243, 2026-11-30; no code until issue 065's fix lands)

**What it does.** When the autoware pilots that share a `data_path` would build engines at
their start, the stack starts them one at a time. Each next one starts after the one before has
loaded every composable, so it loads that pilot's engines instead of building them again. When
their engines are current, they start together, as today.

**Where it hooks in.** `stack.Pilots`, the stack's keeper of its `lifetime: stack` pilots, which
Tutorial 4's two Autowares are. `start_all` (at the stack's start and after each map switch)
starts every pilot in one loop today. A `lifetime: run` pilot starts with its run and is not
gated; no autoware pilot of ours runs that way.

**The decision, at each `start_all`.** The autoware stack pilots are grouped by `data_path`
(step 1's `autoware_data_paths`). A group of two or more is serial when any of these holds:
- a cached engine there is stale, or its header unreadable (step 1's check);
- the runtime's version is unknown (`autoware.tensorrt_lib` unset or unnamed);
- the directory holds no cached engine at all (a first start).
Otherwise the group starts together. Pilots on different data_paths never wait for each other,
and the other kinds (carla_basic, command, launch) start at once, as today. The decision is
made again at every `start_all`: after one serial start the engines are current, so the next
map's start is parallel.

**The order and the release.** Within a group the pilots start in the testbench's order (the
ego first). A held pilot is released when the pilot before it:
- has finished loading: issue 065's `timeline.composables_pending` on its console, from its
  current start's offset, gives 0 pending with every declared composable loaded;
- or has failed: left not ready after `LOAD_RESTARTS` load restarts, or out after
  `EXITS_UNREADY` unready exits. The next starts then, and the stack's error stands as today;
- or has waited `SERIAL_TIMEOUT` (20 min: one pilot's 11 builds took 3 to 5 min on a loaded
  host). The next starts with a warning, which names the pilot it gave up waiting for.
A respawn of the pilot before it keeps the next one held. The wait follows the new start,
because `Pilots.offset` is reset at each start.

**What it shows.** In `stack.json`, a held pilot has `held_behind` (the pilot it waits for) and
`held_since`. The events are `pilot.held` (entity, behind, why: step 1's note for the group) and
`pilot.released` (entity, after, how: loaded, failed or timeout). The console says once
"scensim stack: pilot bg_av_1 waits for ego to load its engines (issue 216): <why>". A held
pilot is not ready, so the stack is not ready until it is. The readiness loop skips it, as it
skips a pilot between a restart and its respawn (`pilots.due`), so its missing console is
never read as a missing composable.

**Tests, no GPU.** In test_stack.py, with Pilots' fake command and fake console files carrying
play_launch's progress lines in the form 065's parser reads:
- stale engines, two autoware pilots on one data_path: start_all starts only the ego, and the
  second starts in the first supervise after the ego's console reaches 0 pending;
- current engines: both start in the same start_all;
- two data_paths: both start at once, each with its own decision;
- the ego left not ready, or out after unready exits: the second starts, and the error stands;
- the timeout: the second starts after SERIAL_TIMEOUT (a short one in the test), with the warning;
- the ego respawned while the second is held: the wait follows the new console offset;
- a carla_basic pilot beside them starts at once.

**The live test, last** (139, Tutorial 4, with its stale 10.9 engines left in place). The
predictions are fixed in the commit that lands the code, before the run. Among them is the
host's lowest MemAvailable. One default-profile pilot building alone took 139 from 47 to 9 GB.
If the prediction is under 12 GB, the run needs the user's OK first.

## Step 2, the serial start: built (243, 2026-11-30, on issue 065's fix, 6567946c)

The design above, with three changes agreed with 133 before the code.

**The release, as built.** The release reads issue 065's `timeline.composables_state` on the
console of the pilot before, from its current start's offset:
- under play_launch, the load is done when the state says complete (`Startup complete`,
  `STARTUP_SUMMARY`, or a progress line with 0 pending). Before its first progress line
  (`declared` None) the pilot stays held;
- under ros2 launch, the counts are not proof in either direction (065: on 139 one console had
  107 loads taken against 127 answered, since some containers' `Instantiate class` lines never
  reach it). So the load is done only when three things hold together: the pilot before is ready
  (its `ready_at`); step 1's check is clean on the shared data_path (the runtime known, at least
  one cached engine, none stale or unreadable); and no engine there was written in the last
  `ENGINE_QUIET` (60 s).

**The gap under ros2 launch.** A model whose engine the pilot before has not yet begun to build
is invisible to that rule. If the engines on disk are current and quiet and the pilot reports
ready, the next pilot is released early and may build that engine too. play_launch has no such
gap, because its own count holds until every composable has loaded.
`test_ros2_launch_gap_a_build_not_yet_started_can_release_early` pins the gap: the same moment
releases under ros2 launch and holds under play_launch.

**Never silent.** A held pilot logs a line every `SERIAL_NOTE_EVERY` (5 min): the event
`pilot.held.still` (entity, behind, why) and "scensim stack: pilot bg_av_1 still waits for ego
(10 of 20 min): <why>". At `SERIAL_TIMEOUT` (20 min) it starts, with `pilot.released` how
timeout, its reason, and a warning on stderr naming the pilot it gave up waiting for. A pilot
held behind one that is itself held counts its 20 min from that one's release.

**Code.** `tools.engine_groups(entries, tensorrt_lib)` gives `{data_path: {pilots, serial,
why}}`. `stack.Pilots.start_all` holds the second and later pilots of a serial group, and
`Pilots.supervise` releases them. The readiness loop skips a held pilot. `stop_all` (the
stack's stop, a map switch) clears the holds, and the next `start_all` decides again. Step 1's
note for a shared data_path now says the stack starts the pilots one at a time.

**Tests, no GPU** (test_serial_start.py, 11; the console state and the clock injected):
engine_groups' decision (stale, current, a first start, an unknown runtime, one pilot); the
second pilot released on the first's complete load; current engines and two data_paths starting
at once; a carla_basic pilot not waiting; a failed first pilot (load restarts, unready exits)
releasing the next; the note and the timeout; a respawn of the first keeping the next held on
its new offset; ros2 counts alone never releasing; and the gap.

**Landed** on main as b47b8a0b (2026-11-30), rebased onto issue 065's race fix (d8c3a160).
The landing gate passed on 0c2daa52, the same change on the parent before one docs-only commit
(newslab-server243, "build test check clean"). It had no Isaac lane: ISAAC_ROOT is not set on
that host, so no Isaac test ran. The change is in the stack's pilot start and touches no Isaac
code; the live test below runs on 139, which has Isaac.

**The live test's predictions, fixed before the run** (139, Tutorial 4, both autoware pilots
on one data_path, its stale 10.9 engines left in place, play_launch):
- **L1.** `start_all` starts the ego alone: one `pilot.held` for bg_av_1, behind ego, its why
  naming at least one engine built by TensorRT 10.9.0.
- **L2.** bg_av_1 is released with how loaded, between 2 and 15 min after the ego's
  `pilot.start` (the times of the two events).
- **L3.** bg_av_1 builds nothing: its console has no "Plan was created with a different
  version" and no "Rebuilding" line, and no engine under the data_path has an mtime later than
  bg_av_1's `pilot.released`.
- **L4.** bg_av_1's composables are complete (065's state) within 3 min of its release.
- **L5.** No `pilot.released` with how timeout. Both autoware pilots become ready (`ready_at`
  set in stack.json).
- **L6.** The host's lowest MemAvailable, sampled from /proc/meminfo every 5 s from the ego's
  `pilot.start` until both autoware pilots are ready, is between 7 and 13 GB. One pilot building alone took 139 from 47 to
  9 GB. The prediction reaches below 12 GB, so the run waits for the user's OK.
- **L7.** A second start of the same stack (a map switch back to the same map with restart)
  holds nobody: no `pilot.held`, because the engines are now current.

**The endpoint, corrected before the run** (139's reading of fba2b249, 2026-11-30). On CARLA
the stack starts no pilot until a map is chosen (`scensim stack` has no map:= of its own), so
`stack.ready` comes once CARLA and the bridge serve, before the ego starts, and only once per
stack. L5 and L6 as first written ended at `stack.ready`, before the window they measure; they
now end when both autoware pilots are ready. The run: `scensim stack` in the foreground; after
`stack.ready`, a switch request to Town01 (`stack.request_switch`), whose `start_all` is the
first start (L1 to L6); once both pilots are ready, the same switch with restart, the second
start (L7); once both are ready again, the stack stops. No range moved.

**L6 as a drop, and the start condition, fixed before the run** (2026-11-30). L6's 7 to 13 GB
assumed 139 starting near 47 GB free. On the day another user's jobs hold about 18 GB (139's
pre-start check: 34.4 of 63 GB available), so the run starts only once MemAvailable has stayed at
50 GB or more for 10 minutes, and L6 is read as the drop: MemAvailable at the ego's `pilot.start`
minus the lowest sample until both autoware pilots are ready, between 34 and 40 GB (47 less 13
and 7), so the low point is 10 to 16 GB, clear of 139's stop at 5 GB free. The absolute minimum is reported
beside it. If that stop fires, the run is a stopped run with no L6 result. The other predictions
are unchanged.

**The start condition lowered, before the run** (243, 2026-11-30). On 139 MemAvailable held at
49.7 to 51 GB and never at 50 GB for 10 minutes, so the run starts once it has stayed at 47 GB or
more for 10 minutes. With the same 34 to 40 GB drop the low point is 7 to 13 GB, L6's first range
and above 139's stop at 5 GB free. A start condition is a setting, not a prediction: L1 to L7 and
the drop are unchanged, and a fired stop is still a stopped run with no L6 result.

## The live test: a stopped run, scored where it reached (243, 2026-11-30)

**The run** (139, 2026-11-30; NAS, autoveh/logs/216-live/139/, 25 files, SHA256SUMS checked).
scensim fba2b249, Tutorial 4 (ego and bg_av_1 on one data_path, the 10.9.0 engines left in
place, play_launch). MemAvailable had held at 47 GB or more from 16:40 to 16:50, with no other
user on the GPU; at the ego's `pilot.start` it was 45.18 GB. The first start (the switch to
Town01) ran. 139's stop at 5 GB free fired at 17:02:14 (3.99 GB), 28 s after bg_av_1 started, so
the second start never ran. **It is a stopped run.**

| event | time (local) |
|---|---|
| ego `pilot.start`; bg_av_1 `pilot.held` behind ego | 16:52:28.5 |
| bg_av_1 `pilot.held.still` (ego: 144 of 146 loaded) | 16:57:28.6 |
| the last engine written (tlr_car_ped_yolox_s_batch_6, 10.8.0.43) | 17:01:44.5 |
| bg_av_1 `pilot.released` how loaded, and its `pilot.start` | 17:01:45.8 |
| ego `pilot.ready` | 17:01:56.9 |
| 139's stop (3.99 GB free) | 17:02:14 |

**Scored as written, where the run reached:**
- L1 holds: one `pilot.held`, bg_av_1 behind ego, its why naming engines built by TensorRT
  10.9.0.
- L2 holds: released how loaded, 9.3 min after the ego's `pilot.start` (2 to 15).
- L3 holds as far as the run went: bg_av_1's console has no "Plan was created with a different
  version" and no "Rebuilding" line (its six loaders read plans of 10.8.0), and no engine under
  the data_path was written after its release (the newest, 17:01:44.5).
- L4: not reached. The run stopped 28 s after the release, with four of six of bg_av_1's
  engines set up.
- L5: no release with how timeout; the readiness of both pilots was not reached. No result.
- L6: no result (a stopped run, as written before it). For the record: from 45.18 GB at the
  ego's start the lowest sample during the ego's load alone was 8.33 GB at 17:00:26, a drop of
  36.85 GB, and bg_av_1's load then took the host to 3.99 GB.
- L7: not run.

**What it shows beyond the score.**
- **Two Autoware pilots need about 47 GB of free memory even one after the other.** The ego's
  build took 36.85 GB, and bg_av_1 loading its engines, with no build, took the rest while the
  ego held its own. With another user's 18 GB on 139, Tutorial 4 does not fit there. That is the
  user's open item: Tutorial 4 on a larger host.
- **Inside one pilot, each camera's node built its own copy of the same stale engine.** All
  six traffic-light nodes of the ego logged the version mismatch and "Rebuilding"; the
  classifiers took 239 s and the fine detectors 518 s, and three engine files were written. One
  build per engine file is a candidate for step 3 (to be proposed with predictions).
- **The stack's stop was slow and left its launch.** `stack.stopping` came 71 s after the
  runner's SIGINT, and the stack's play_launch group was still up after `stack.stop`, until 139
  stopped it by hand (no orphans left). That is issue 218.
