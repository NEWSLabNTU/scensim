# 247: `just ego-av` drives the spec car on the blueprint's pedal maps

**Status:** fixed 2026-12-03 in two parts: part 2 (139) acb refuses a hero on the spec's
physics it was told none of (acb 26949bbe, pinned in 8c18b7a0; stack.launch.py's
`carla_pilot_physics`, 1f39a18c); part 1 (this change) `just ego-av` hands acb the spec's
physics by default. **Severity:** high. Beside `just run` (whose `vehicle_physics` defaults to
the spec since 077 G55), `just ego-av` started acb with `carla_physics` none, so acb took the
blueprint's pedal maps for a car the world server had put on the spec's physics: the ego ran
away from Autoware's speed (4.17 m/s asked, 7.04 to 9.93 m/s driven) while Autoware asked for
-1.0 m/s^2, and nothing said so. A scenario without a speed bound passed. **Found:** 2026-12-02,
moving a safety-island demo to scensim v0.2.1 (its act scenario ended `current velocity (which
is 7.05868) is out of range (which is [-7, 7])`); reproduced on main fe81560c with scensim's own
stock ego.

## What is seen

Main fe81560c, CARLA 0.9.16 (acb's `third_party/carla/run.sh map:=Town01 render:=offscreen`),
`just run ego_launch:=none` (vehicle_physics spec, the default), plain `just ego-av`, then
`just scenario-direct <xosc>`, one ego stack per scenario. A probe on the ego's domain read
`/control/command/control_cmd` (the request) and `/vehicle/status/velocity_status` (the car) once
a second:

| scenario | ego-av | the car, at its peak | SSv2 |
|---|---|---|---|
| town01_island_takeover.xosc (a demo's; `maxSpeed` 7.0) | plain | 7.04 m/s; asked 4.17 m/s and -1.00 m/s^2 for 3 s before | error: `current velocity (which is 7.04951) is out of range (which is [-7, 7])`, also 7.01515 and, on v0.2.1, 7.05868 |
| scensim_examples basic/town01_ego_drive.xosc | plain | 9.93 m/s; asked 4.17 m/s and -1.25 m/s^2 | passed |
| town01_island_takeover.xosc | `carla_physics:=<install>/share/sim_vehicle_spec/generated/tesla_model3/carla_physics.yaml` | 4.24 m/s, cruising 4.15-4.17 | passed |
| town01_island_takeover.xosc (v0.2.1) | plain, beside `just run ... vehicle_physics:=none` | 4.17 m/s | passed |

The takeover row's trace, plain ego-av (time in s from the probe's start):

```
118.4 v=4.62 cmd_v=3.99 cmd_a=-0.06
119.4 v=5.48 cmd_v=4.17 cmd_a=-1.00
120.4 v=6.29 cmd_v=4.17 cmd_a=-1.00
121.5 v=7.04 cmd_v=4.17 cmd_a=-1.00   (SSv2 ends the scenario; the world pauses)
```

The two sides' logs say what each ran:

- scensim_carla_world: `'ego' runs its vehicle spec's physics (spec_hash 4087f1401f16, 1760 kg)`;
- acb_bridge (plain ego-av): `carla_physics none: the hero runs its blueprint's own physics`;
- acb_bridge (the control): `carla_physics .../tesla_model3/carla_physics.yaml (Verify, the
  carla-0.9.16 body): 4087f1401f16 for vehicle.tesla.model3, 1760 kg`.

## Why

`just ego-av` passed `carla_physics_mode:=verify` and no `carla_physics`, so acb_launch's
`carla_simulator.launch.xml` took its default, `none`. That default picks the pedal maps
(`vehicle_maps_dir`): with none, acb_bridge's `config/blueprint/tesla_model3/`, measured on the
blueprint's own physics; otherwise `tesla_model3_description/config/`, measured on the spec's
(`pedal_maps.yaml`: `measured_on: spec`). The two maps differ most where the car slows: at 6 m/s
the blueprint map reaches -1.0 m/s^2 with pedal 0.2 of throttle (its engine brake is strong),
and on the spec's physics pedal 0.2 is +0.95 m/s^2. So every request to slow down at speed
became a throttle, and the car accelerated until SSv2 or the scenario stopped it.

The stack's own ego and a testbench's pilots are not affected: the stack hands its pilots the
file it gave the world server (`stack.py`, `carla_physics` with `carla_physics_mode` verify).
Only the developer path with a separate ego is: `just run` beside `just ego-av` (and
`scenario-direct`'s `carla_up.sh` reusing them), since 077 G55 made spec the default.

acb did not catch it: with `carla_physics` none, verify has nothing to read back, so it does not
see that the car it drives runs another physics than its maps.

## The fix

1. **scensim, this change.** `just ego-av` takes `vehicle_physics:=spec|<carla_physics.yaml>|none`
   as `just run` does, default spec (the spec car's generated `carla_physics.yaml`, as
   `stack.launch.py`'s `spec_physics`), and hands acb `carla_physics:=<that>`; a
   `carla_physics:=` given wins. `just run vehicle_physics:=none` takes `just ego-av
   vehicle_physics:=none`. Tests: `src/scensim_launch/test/test_vehicle_physics.py` runs the
   recipe (`just --no-deps ego-av`, a stub play_launch) and reads its launch arguments: spec by
   default, none with `vehicle_physics:=none`, a given `carla_physics:=` kept; red before the
   change (2 failed), green after.
2. **acb (139; acb 26949bbe, scensim pin 8c18b7a0).** With `carla_physics` none in verify mode
   acb finds the spec's physics file for its car (`share/sim_vehicle_spec/generated/<car>/`) and,
   when the hero attaches, reads it back for up to 20 x 0.5 s; a hero on the spec's physics ends
   the run as a physics drift does (exit 4, naming the spec hash, the fields read back and the
   `carla_physics:=` to pass), bounded by the drift ledger (refused after 2 exits). No spec file
   found: a WARN. The stack's own ego and its other pilots take their physics arguments from
   one function, `carla_pilot_physics` (1f39a18c). So the case here no longer drives: plain
   `just ego-av` on the old default (`carla_physics` none) beside `just run`'s spec physics
   exits 4 at the attach, and part 1 gives it the right file.

## Checked with both parts

On 55547fc6 (this change over 8c18b7a0), the same takeover scenario, probe and stock recipes,
2026-12-03:

| `just run` | `just ego-av` | acb | the car | SSv2 |
|---|---|---|---|---|
| default (spec) | plain (the new default) | `carla_physics .../tesla_model3/carla_physics.yaml (Verify, the carla-0.9.16 body): 4087f1401f16` | 4.24 m/s at its peak, cruising 4.15-4.17 | passed |
| default (spec) | `carla_physics:=none` (the old default) | `carla_physics none, but the hero runs the vehicle spec's physics (spec 4087f1401f16, ...)`, exit 4 at the attach; the ego never drove | 0 | error (`/api/localization/initialize` 30 times, the ego stack gone) |
| `vehicle_physics:=none` | `vehicle_physics:=none` | `carla_physics none: the hero runs its blueprint's own physics`, no refusal | 4.18 m/s at its peak | passed |

## Still to do

- `just bg-av` starts background_av.launch.xml with `carla_physics` none as well; its agent
  vehicles run the spec's physics under `just run`'s default too (roadmap 074's Y merge), so it
  likely has the same mismatch. Not measured here.
