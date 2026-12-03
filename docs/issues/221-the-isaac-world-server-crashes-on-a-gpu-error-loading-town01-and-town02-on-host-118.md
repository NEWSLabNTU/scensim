# 221: the Isaac world server crashes on a GPU error loading Town01 and Town02 on host 118

> **On GitHub:** [#49](https://github.com/NEWSLabNTU/scensim/issues/49) since the cutover (2026-12-03). This file is history (doc-221); findings go there as comments.

**Status:** open, diagnosed (118, 2026-12-01): Town01 hangs host 118's GPU 0 under RTX on driver
615.71.09; the next step, a driver change, is the host owner's. Until then Isaac on the towns runs on 241.
**Severity:** medium. On host 118 the isaac_basic testbench cannot start: its Isaac world server
dies while it loads the towns, so neither of its T3 suites runs there. **Found:** 2026-12-01, by 118
in issue 196's 40 Hz / 12-substep re-validation.

## What happened

118 ran scensim 357c98a0 (aib 2ba58927, scensim_isaac_world 8419f022), Isaac Sim 6.2, on its GPU 0
with no other user (`CUDA_VISIBLE_DEVICES=0`), at the default 60 Hz physics: no rate change was
involved. Both of isaac_basic's suites failed to start, `scripts/t3.py run` exiting 2:

- `towns` (2026-12-01, stack `2026-12-01T11-38-30_seat0`): "stack node scensim_isaac_world exited
  139 (SIGSEGV) during the stack's start", about 652 s into the start, while it was still preloading
  the towns; the ego's PhysX vehicle had been built.
- `rear_contact` (stack `2026-12-01T11-49-47_seat0`): the same exit, about 60 s in, while loading
  the towns, before the vehicle was built; a crash dump was written.

The world server's err log (`scensim-logs/isaac_basic/stacks/<stack>/proc/simulator/.../node/
scensim_isaac_world/err` on 118) has, both times:

```
[omni.rtx] GPU crash is detected
... A GPU crash occurred. Exiting the application
```

118 has seen Isaac renders of Town01 and Town02 crash on this host before; its NVIDIA driver,
615.71.09, is suspected and not shown. Other Isaac testbenches ran on the same host, build and GPU
in the same session (issue 196's D1, two runs on fixture_c170's scene), so it is not every Isaac
world on 118; whether it is the towns' worlds alone is not yet known.

**Then every Town01 suite** (118, the same session and build). All four of 243's Isaac T3 suites
failed to start the same way at 60 Hz, `scensim_isaac_world` exiting 139 on the same GPU crash
while loading Town01: towns (about 652 s), rear_contact (about 60 s), road (about 44 s), rough (about
60 s; road and rough also load isaac-road-physics-stages' road_town). Each err log is under
`scensim-logs/<project>/stacks/2026-12-01T11-*/.../scensim_isaac_world/err` on 118. `t3.py compare`
read "no results on this host" for all four. fixture_c170's scene (issue 196's D1) and every
aib.runner run on a flat ground plane were fine on the same GPU. Whether host 241 runs them is the
next data point (issue 196's T1 goes there).

**Not on host 241** (2026-12-01). The same four suites, at the same scensim 357c98a0, started and
passed on host 241 (an RTX 5090 on driver 610.57.04), Town01 and Town02 loaded on all eight stacks
with no GPU crash (issue 196's T1). So it is host 118's: its RTX 4090 on driver 615.71.09, or
something else of that host's, not the code or the towns' worlds.

## What it costs

None of 243's Isaac T3 references (towns, rear_contact, road, rough) can be compared on 118. In
issue 196's re-validation all four are setup failures and are not scored.

## What the logs show (118, 2026-12-01, from the four T1 crashes above; no new run)

- The kernel's log (`journalctl -k`) has, for each crash, `NVRM: Xid 109 ... CTX SWITCH TIMEOUT`,
  and for three of the four `Xid 31 ... MMU Fault: ENGINE GRAPHICS GPC0/1 UNRECOGNIZED_CLIENT` three
  seconds later. A graphics context that would not yield, a hung or overlong GPU workload, was killed
  by the driver's watchdog; the MMU fault is the teardown. It is not an out-of-memory failure, which
  Vulkan reports as `ERROR_OUT_OF_DEVICE_MEMORY` and Kit as an allocation failure; neither is logged.
  Every Xid on the host since 2026-11-01 (11-06, 11-16, 11-19, 11-20, 12-01) is on GPU 0's card
  (PCI 01:00); GPU 1 has none, and has not run Isaac's renderer.
- Kit logs `GPU crash is detected`, `GPU pagefault occured on virtual address(0x000000c8...)` with no
  allocation of Kit's near it, then `VkResult: ERROR_DEVICE_LOST`, and writes Aftermath dumps
  (`.nv-gpudmp`, `.nvdbg`). Those, Kit's logs, the breakpad dumps and the Xid lines are on the NAS:
  `autoveh/logs/2026 SSv2 on CARLA/2026-12-01 issue 221 GPU crash dumps (118)/`, for anyone with
  Nsight Graphics to name the shader or pass that hung.
- **Town01, not Town02.** In isaac_basic's starts the world server preloaded Town02 and rendered it
  ("sensors warm after 5 render(s)"), then loaded Town01 and died 6 to 9 s after Town01's first
  frames. road and rough, whose stages are Town01's, died 5 to 9 s after the lidar's RTX render
  product was created. fixture_c170, the proving ground and a flat ground plane never crashed.
- Town01.usd holds an Unreal landscape (`/World/env/Landscape_5`; each start logs about a hundred
  `Weightmap__LANDSCAPE_VISIBILITY__` material warnings for it); Town02.usd has none. The host's own
  Town01 export also differs from the published carla-0.9.16-isaac-usd (revision 38347e26) in 194
  `Props/BP_RepSpline*_Spline.usd` files; Town02's differs in 18 such files and renders, so that is
  the weaker lead.
- The logs show no shader-cache or texture-streaming error before the crash.

The reading: a GPU workload on Town01's content, most likely its landscape (its acceleration-structure
build, or its material in the lidar's or the viewport's RTX pass), hangs on this card and driver until
the watchdog fires. Driver 615.71.09 (host 241's 610.57.04 runs the same suites) stays the likely
enabler; changing it is the host owner's, not part of this issue's runs.

## Predictions (written before any run; 118, 2026-12-01)

The repro is isaac_road_physics/road (Town01, crashed about 44 s into its start), on 118's GPU 0
with no other process on it, at scensim main. Each run's Kit arguments go in the run's environment
(`ISAAC_KIT_ARGS`) only, and a changed stage is a scratch file that references Town01's; nothing in the
tree changes. Each run records GPU 0's memory and utilisation every 0.5 s, Kit's log and the run's Xid
lines. One run each, in this order: R0, R4, then R1 to R3, R5 and R6 only while they still add
information. The series stops if GPU 0 does not come back cleanly after a run (nvidia-smi failing, or
an Xid other than 109 and 31); a reset or reboot is the host owner's.

| run | change | prediction |
|---|---|---|
| R0 | none | crashes within 90 s of the start: Xid 109 then 31, Kit's pagefault and DEVICE_LOST |
| R4 | Town01 with `/World/env/Landscape_5` deactivated (a scratch stage over Town01_physics.usda) | does not crash: the stack starts and the suite's scenario runs past 120 s |
| R1 | as R0 (the memory trace is R0's, so R1 runs only if R0's trace is incomplete) | GPU 0's memory peaks under 20 GiB of 24 before the crash |
| R2 | fresh shader and render caches in a scratch directory | still crashes |
| R3 | texture streaming off and a cheaper RTX mode (reflections, translucency, indirect diffuse, AO off) | still crashes |
| R5 | if R4 holds: the landscape kept, its materials replaced by one plain UsdPreviewSurface | crashes if the geometry (its BVH) is the cause, not if its material is; no prediction between the two |
| R6 | the published Town01 (38347e26) in place of the host's export | still crashes |

## First runs and the next two (118, 2026-12-01)

R0 and R4 ran (NAS `2026 SSv2 on CARLA/2026-12-01 issue 221 repro series (118)/`; 133 scores). R0 crashed
about 44 s into the start, Xid 109 then 31, GPU 0's memory at most 5352 MiB of 24564 (so R1 is answered
from R0's trace). R4, with Landscape_5 inactive (Kit loaded the scratch stage and logged none of the
landscape's material warnings), crashed as well: the landscape alone is not the cause, and R5 is moot.
Every crash so far, R4's included, came 4 to 9 s after the ego lidar's RTX render product was created.

Two more, then the series stops (133's timebox): R7 first, then R3 (as above, with Kit's arguments
`--/rtx-transient/resourcemanager/enableTextureStreaming=false --/rtx/rendermode=RaytracedLighting
--/rtx/reflections/enabled=false --/rtx/translucency/enabled=false --/rtx/indirectDiffuse/enabled=false
--/rtx/ambientOcclusion/enabled=false` in the run's `ISAAC_KIT_ARGS`). R2 and R6 run only if R7 and R3
both crash.

| run | change | prediction |
|---|---|---|
| R7 | as R0, the ego's lidar off: a scratch ego file (aib's ego.yaml with `sensors: {top: {enabled: false}}`) named by the run's project copy (`isaac: {ego: ...}`) | does not crash: the stack starts and its world server runs past 120 s with no Xid. If it crashes, the lidar's RTX pass is not the trigger. |

## Results (118, 2026-12-01; scored by 133)

All runs: isaac_road_physics/road on 118's GPU 0, with only gdm's greeter on it, the install as built
at 3bc12be8. Runs and logs: NAS `2026 SSv2 on CARLA/2026-12-01 issue 221 repro series (118)/`. GPU 0
came back healthy after every run: nvidia-smi answered, gdm's greeter survived, and no Xid other than
109 and 31.

| run | outcome | score |
|---|---|---|
| R0 | crashed about 44 s into the start: Xid 109 then 31, Kit's pagefault and DEVICE_LOST | holds |
| R1 | from R0's trace: GPU 0's memory at most 5352 MiB of 24564 | holds (not out of memory) |
| R4 | Landscape_5 inactive (no landscape warnings in Kit's log), crashed: Xid 109 | fails |
| R5 | not run | moot (R4 failed) |
| R7 | lidar off (no lidar created; the ego's sensors warm after 0 renders), crashed 4 s after the world server was ready: Xid 109 then 31. Kit lived on to 218 s, the scenarios started and erred on localization (no lidar) | fails |
| R3 | Kit's command line carried all six arguments (texture streaming off, RaytracedLighting, reflections, translucency, indirect diffuse and AO off), crashed at 81 s: Xid 109 then 31, memory at most 8866 MiB | holds |
| R2, R6 | not run: the host owner stopped the series after R3 | not run |

**Reading.** Town01's RTX rendering itself hangs this card on driver 615.71.09 until the
context-switch watchdog fires. It is not the landscape (R4), the lidar's pass (R7), memory (R0) or
the costlier RTX features and texture streaming (R3). Town02 renders in the same process. The same
suites run clean on host 241 (RTX 5090, driver 610.57.04). What is left open: the driver against
the card (a driver change on 118, the host owner's decision), and Town01 content other than the
landscape (R6, the published copy, was not run). The title's "and Town02" is the first report's;
Town02 alone did not crash.

## Next

A driver change on 118 (to 241's 610.57.04, or newer), the host owner's decision, then one R0 to see
whether it holds. Until then, Isaac on Town01 and Town02 runs on host 241, not 118.
