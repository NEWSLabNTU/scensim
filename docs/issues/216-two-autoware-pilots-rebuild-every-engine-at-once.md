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
