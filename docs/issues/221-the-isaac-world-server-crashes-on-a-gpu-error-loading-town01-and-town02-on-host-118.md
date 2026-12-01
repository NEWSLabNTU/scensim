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

## What it costs

isaac_basic's T3 references (towns, rear_contact) cannot be compared on 118. In issue 196's
re-validation both suites are setup failures at both rates and are not scored.

## Next

Not investigated. A start would be the crash dump and Kit's log of one failed start, the same
suite on another host with another driver, and whether Town01's or Town02's world alone crashes.
