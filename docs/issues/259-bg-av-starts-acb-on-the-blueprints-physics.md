# 259: `just bg-av` starts acb on the blueprint's physics beside a stack on the spec's

**Status:** fixed 2026-12-03 in scensim (`just bg-av` hands acb the stack's physics; 139, for 133; from NXP 175's note and issue 247's "still to do"). Not run on CARLA.
**Severity:** high: a background AV does not start beside the default stack. **Found:** 2026-12-03,
reading the recipes after issue 247 part 2.

## What happens

`just run` puts every spec car on its spec's physics by default (`vehicle_physics` spec, since 077
G55): the CARLA world server applies the generated `carla_physics.yaml` at the spawn, the
background AV's car included (an `agent` entity of the catalog's tesla_model3). `just bg-av`
starts `background_av.launch.xml` without `carla_physics`, whose default is `none`, so acb
takes the blueprint's physics and its pedal maps for that car. Issue 247 part 1 fixed the same
gap for `just ego-av`; `bg-av` was left as it was.

Since issue 247 part 2 (acb 26949bbe), acb in verify mode with `carla_physics` none reads the
hero back and refuses one on the spec's physics: it exits 4 at attach. So the mismatch that
issue 247 measured on the ego (the car accelerating while Autoware asks it to slow) no longer
drives; instead `just bg-av` beside a default `just run` does not start at all. Before part 2
it would have driven on the wrong pedal maps, unseen.

Not run on CARLA: read from the recipe, the launch file's default and acb's attach check. The
stack's own background-AV pilots are not affected: a testbench pilot gets the stack's physics
(`stack.py`, `carla_pilot_physics`).

## The fix

As issue 247 part 1 did for `ego-av` (`just ego-av vehicle_physics:=`):
`just bg-av` takes `vehicle_physics:=spec|<carla_physics.yaml>|none` as `just run` does, default
`spec` (the generated `carla_physics.yaml` of `vehicle_model`, default tesla_model3), and hands
`background_av.launch.xml` `carla_physics:=<that>`; a `carla_physics:=` given wins, and
`vehicle_physics:=none` (beside `just run vehicle_physics:=none`) stays the explicit opt-out.

Test, no CARLA: `src/scensim_launch/test/test_vehicle_physics.py` runs `just --no-deps bg-av`
with a stub play_launch and reads its launch arguments: the spec file by default, none with
`vehicle_physics:=none`, a given `carla_physics:=` kept, a `vehicle_physics:=<file>` handed on.
Red before the change (3 of 4 failed: no `carla_physics` passed), green after; `just two-av`
calls `just bg-av` and `just ego-av` with no `vehicle_physics`, both now spec, as its stack's.
