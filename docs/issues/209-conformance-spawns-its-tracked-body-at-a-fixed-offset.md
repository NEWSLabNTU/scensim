# 209: conformance spawns its tracked body at a fixed offset, which collides on Town03's slope

**Status:** fixed 2026-11-29 (139; scensim_world_protocol 45a13356, `--tracked`; see "The
fix, as built"). Filed by 139 with issue 204's landing; number from 133. **Severity:** low. A conformance run against a server whose map has something at
that spot reports a failure that is not the server's. **Found:** 2026-11-29, 139, running
`scensim_world_check conformance` on Town03 for issue 204's grade cases.

## What happens

The case "spawn a tracked body (TRACKS_TARGETS)" places its body at (60, 0, 0.5) from the map
origin, yaw 0, whatever the map and whatever `--slope` says (the (61.4, 0, 0.3) in the error
below is the CARLA server's own placement of it). On Town03, run with `--slope
151.36,182.78,0.60,-91.0,-3.29`, that spot is not open road, and the spawn fails:

```
Failed to spawn NPC vehicle 'conformance_tracked' ... 5 attempt(s) at increasing height collided
```

The check's fixed spot assumes that the map origin has open road 60 m ahead along x. Seen
against scensim_carla_world 1f3aaf8f and scensim_world_check 15d1864e on CARLA 0.9.16 Town03.
On Town01 (the default frame) the case passes.

## The fix, as built

The checker reads no lanelet map, so the spot is an option, as `--slope` is: `--tracked
X,Y,Z,YAW_DEG` puts the body at a known open lane (world frame) and drives it along its yaw;
its motion is measured along that yaw. Without the option the spot is the old one, unchanged.
A failed spawn names the spot, whether it was the default, and the option. Tests (written
first): the option's parsing and default, the motion along a yaw, the failure message.

`docs/world-server.md` (in scensim_world_protocol) lists known-good options for each town we
test, and what each run does not check, and why. On CARLA 0.9.16: Town01 (no options) 42
passed, Town02 42, Town03 (`--slope` and `--tracked`) 41, Town05 40; on Isaac Sim 6.2, Town01
41; every run 0 failed. Town03's map origin is not open for the ego either, so Town03 needs
`--slope` as well.
