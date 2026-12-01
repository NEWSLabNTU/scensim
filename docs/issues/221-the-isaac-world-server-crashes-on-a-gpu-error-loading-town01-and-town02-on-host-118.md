# 221: the Isaac world server crashes on a GPU error loading Town01 and Town02 on host 118

**Status:** open, a record (243, number from 133, 2026-12-01); not investigated yet.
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

## Next

Not investigated. A start would be the crash dump and Kit's log of one failed start, the same
suite on another host with another driver, and whether Town01's or Town02's world alone crashes.
