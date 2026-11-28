# 209: conformance spawns its tracked body at a fixed offset, which collides on Town03's slope

**Status:** open, unowned (filed by 139 with issue 204's landing; number from 133,
2026-11-29). **Severity:** low. A conformance run against a server whose map has something at
that spot reports a failure that is not the server's. **Found:** 2026-11-29, 139, running
`scensim_world_check conformance` on Town03 for issue 204's grade cases.

## What happens

The case "spawn a tracked body (TRACKS_TARGETS)" places its body at (61.4, 0, 0.3) in the
frame of `--slope` (or the ego's), whatever the map. On Town03, run with `--slope
151.36,182.78,0.60,-91.0,-3.29`, that spot is not open road, and the spawn fails:

```
Failed to spawn NPC vehicle 'conformance_tracked' ... 5 attempt(s) at increasing height collided
```

The check's fixed offsets assume that the frame's origin is on open road for 60 m ahead. Seen
against scensim_carla_world 1f3aaf8f and scensim_world_check 15d1864e on CARLA 0.9.16 Town03.
On Town01 (the default frame) the case passes.

## The fix, not built

Place the tracked body from the map (a lane ahead of the frame, as the start-speed cases'
slope is given), or take its position as an option, and name the spot in the failure. The
start-speed cases of issue 204 pass on the same run.
