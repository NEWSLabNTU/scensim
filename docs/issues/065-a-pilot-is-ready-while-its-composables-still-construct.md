# 065: A pilot is counted ready while its composables are still constructing

**Severity**: medium. A run starts on an Autoware that has not finished loading, and a later
failure (a composable that never loads) is not seen by 064's check. **Status**: fixed in code and tests 2026-11-29 (139; "The fix, as built" below).
**Found**: 2026-11-19, swb 243, roadmap 083 step 6 (T3 on CARLA 1.0, then a live check of
safety_suite on CARLA 0.9.16).

## What happens

`scensim run` on safety_suite (an `autoware` pilot with `lifetime: run`) on host 243, whose
host settings had no `autoware.tensorrt_lib`:

```
15:33:51  run.start, pilot.start ego
15:34:01  pilot.ready ego                      (10 s after the start)
15:34:24  WARN container:/perception/traffic_light_recognition/camera6/traffic_light_node_container:
            control channel LOAD_FAILED for
            'composable:/perception/traffic_light_recognition/camera6/classification/...'
...       Component 'autoware::traffic_light::TrafficLightFineDetectorNode' constructing for
            240s (pid 1877703, alive)
```

The fine detectors were building their TensorRT engines (the host's TensorRT, not 10.8.0, so
every start rebuilds them; see CLAUDE.md, "Autoware's TensorRT is 10.8.0"). The run was
already under way: SSv2 had spawned the ego and was driving the scenario against an Autoware
that was still starting.

### Seen again: a run passed against a half-loaded Autoware (139, 2026-11-29)

On main e4863ea9 (CARLA 0.9.16, host 139), `scensim run first_drive/scenarios/drive_to_goal.xosc`
with first_drive's ego given multi_pilot's pilot (`{kind: autoware, vehicle: tesla_model3}`,
`lifetime: stack`) on a first start whose TensorRT engines were being rebuilt (issue
[216](216-two-autoware-pilots-rebuild-every-engine-at-once.md)). Run
`2026-11-29T18-29-28_drive_to_goal_r0` ran from 10:29:28Z to 10:30:41Z and ended `passed`
(physical_verdict passed). The ego's play_launch, two seconds before the run's end:

```
2026-11-29T10:30:39.657420Z  INFO ... Startup: nodes 68/68 running, containers 21/21 running, composable 140/146 loaded (6 pending)
```

Among the six still constructing: `/perception/object_recognition/detection/centerpoint/lidar_centerpoint`
and the camera traffic-light classifiers (camera6 pedestrian, camera7 car and pedestrian).
So the run was judged against an ego that had no lidar object detection and no camera
traffic-light recognition for its whole length. Its verdict says nothing about that Autoware.

### Which past runs were judged that way: `scripts/audit_pending.py`

`python3 scripts/audit_pending.py <log root> [...] [--all] [--json]` reads, without writing
anything, every run under `<root>/<project>/runs/` and each of its `autoware` or `launch` pilots'
consoles (a stack pilot's in `<root>/<project>/stacks/<stack id>/proc/`, a run pilot's in the
run's `logs/`), from the launch instance that was running at the run's start. A run is flagged
when its pilot had composables pending at `pilot.ready` or during the run: under play_launch
from its stamped progress lines, with how long after ready the load finished (`Startup
complete` or `STARTUP_SUMMARY`) and the names it reported still constructing; under ros2 launch
from its instantiations against their replies, whose finish time is unknown. Runs and pilots it
cannot read are listed with why. It exits 1 when something is flagged.

On 139's log root (2026-11-29, 104 runs; 5 pilot launches with a composable load): two
flagged, `2026-11-29T18-29-28_drive_to_goal_r0` (passed, 139/146 at ready, loading past the
end: lidar_centerpoint and camera traffic-light classifiers) and the errored
`2026-11-29T15-50-10_four_pilots_r0`; two killed runs listed as having no result.json.

Readiness asks whether the pilot's topics are up (`ego_ready`) and, since 064, whether its
launch reports a composable that did not load (`timeline.missing_composables`). Both can be
true long before the launch has finished:

- `ego_ready`'s topics come from nodes that start in seconds;
- `missing_composables` finds a `LOAD_FAILED` only once it is written, and before the
  `STARTUP_SUMMARY` line nothing says the load is complete. A composable that is still
  constructing is neither loaded nor failed.

So 064's check runs, finds nothing missing, and the pilot is ready; the `LOAD_FAILED` that
comes 23 s later is not read again for that run.

## Fix (proposed)

Readiness waits for the launch's composable-load summary: under play_launch, the
`STARTUP_SUMMARY` line (its `composable_shortfall` then decides, as 064 reads it); under
`ros2 launch`, which writes no summary, as now. Until the summary, the pilot is not ready and
the keeper and `scensim run` say what it waits for ("waiting for its launch's composables:
N of M loaded"). The ready timeout (`--ready-timeout`, default 600 s) bounds the wait; a TRT
build longer than that fails the readiness with that reason rather than a run that drives a
half-started Autoware.

## The fix, as built (139, 2026-11-29; 133's six points)

- `timeline.composables_state(console, offset)` reads how far a launch has loaded its
  composables, in its current instance: under play_launch from its progress lines, `Startup
  complete`, `STARTUP_SUMMARY` and the composables it reports still constructing; under ros2
  launch from its containers' instantiations against the launch's replies.
  `timeline.composables_pending(console, offset) -> str` is "" once the load is complete (or
  with no console), else "<a> of <b> loaded, <k> pending: <names>", "no load report yet", or
  "<a> of <b> loads answered".
- A pilot is ready only when that is "", after 064's missing check, in all three places that
  decide: `wait_pilots_ready` (stack pilots, before a run), the run's own wait (run pilots), and
  the stack's keeper (which says it once, `pilot.loading`). Until then it is not ready whatever
  its topics say; `ready_timeout` bounds the wait, and the run is `error`: "pilot ego is not
  ready: its launch is still loading composables (600 s): 140 of 146 loaded, 6 pending: ...".
- During a run, a composable that crashes (and so would load again) already ends the run
  `error` (`RunCrashWatch`, "component ... crashed ... during the run"); play_launch reports no
  progress after its load completes, so that is the only way a composable becomes pending again.
  Pinned by `test_a_pilot_crash_during_the_run_ends_it_error_under_either_launcher`, whose
  third case is play_launch's crash-and-reload of a composable mid-run, as bg_av_1's console
  had it (crashed, "reloading in 0.0s (restart 1)", "reloading ... after its crash").
- A pilot whose kind is a launch that may load composables (`autoware`, `launch`:
  `timeline.LAUNCH_KINDS`) is not ready before its console shows the launch started: "no launch
  line in its console yet". 243 found the race on 2026-11-30: the keeper read the ego's console
  5 ms after its start, still empty, so nothing read as pending and its ready check passed
  (`test_a_pilot_still_loading_composables_is_not_ready_in_the_keeper` failed 6 of 6 on a
  loaded host). `carla_basic`, `command` and `simple` load no composables and keep the old rule.
- `result.json`'s `pilots.<entity>.composables` records the load at the run's end.
- Past runs: `scripts/audit_pending.py` (above).

## Test (proposed)

`test_timeline.py`: a console with `LOAD_FAILED` lines and no summary yet is "not complete";
with the summary, complete, its shortfall deciding. `test_run.py`: a pilot whose console has
no summary is not ready until one appears.
