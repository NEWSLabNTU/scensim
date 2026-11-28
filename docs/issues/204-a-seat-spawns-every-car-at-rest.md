# 204: a seat spawns every car at rest, whatever its Init SpeedAction

**Status:** open, unowned (133, 2026-11-28). Replays work around it for now with `scensim run
--replay --pre-roll`. **Severity:** medium. A batch record whose ego starts at speed cannot be
replayed on a seat as it was drawn, so the batch-to-seats comparison of a record changes the
start. **Found:** 2026-11-28, 139, planning 092 E1b row 2 (the aeb_ttc pilot for K11c's seats
replay). 243's K11c replay showed the effect.

## What happens

The batch starts an entity at its Init SpeedAction's speed from step 0. A seat cannot. Every
car on CARLA or Isaac spawns at rest, and only its pilot or its model moves it.

- **The SSv2 fork.** `EgoEntity::requestSpeedChange` keeps an Init SpeedAction as
  `target_speed_`, only before t = 0. `EgoEntity::onUpdate` reads it only while the ego is
  simulator-controlled (`follow_trajectory`). An agent or Autoware ego gets the speed, at most,
  as its goal's `target_speed` (`UpdateEntityGoal`). carla_basic ignores that.
- **SSv2's spawn request.** `SpawnVehicleEntityRequest.initial_speed` exists and is always 0 in
  `traffic_simulator`'s `API::spawn`, as `npc_tracking.rs` notes.
- **The world protocol.** `scensim_world.proto`'s `Spawn` has no velocity, so neither world
  server could set one before the first tick.

Issue 175 is the same gap for model entities: a seat starts them at rest, and the run warns.

## The effect, measured

243's K11c seats replay (092): 0 of the fresh stage's 14 failures failed on seats.

carla_basic started from rest and drove at its own 30 km/h, whatever the record's `ego_speed`
(6.19 to 9.61 m/s). The walker's start is keyed to the ego's approach, so every crossing ran
at 8.33 m/s and the ego cleared it 0.47 to 1.22 m ahead of the walker. Part of that gap is the
pilot's: carla_basic never brakes for walkers. Part is this start.

## The workaround, until this is fixed

`scensim run --replay <record> --pre-roll back|shift` (092 E1b row 2, `scensim.preroll`):
- **`back`** moves the ego's start back along its lanes by aeb_ttc's pre-roll distance, so that
  a pilot holding the record's speed is at that speed when it reaches the record's pose.
- **`shift`** keeps the start and moves the rest of the scene downstream by the same distance.
  It is for a start with no run-up behind it, such as K11c's street 6583, 5 m after a
  T-junction whose two lanes in are 90 degree turns.

Both modes shift every SimulationTimeCondition by the pre-roll's time. Both refuse what a
moved start would change, by name. Each run's result and fidelity row record the change. The
record and its hash are unchanged.

## The fix, not built

The fix spans five places:
- `Spawn` in the world protocol gains a velocity (or a speed along the spawn heading).
- The SSv2 fork passes an Init SpeedAction's speed at spawn: `initial_speed`, or the ego's
  `target_speed_` at t = 0.
- The bridge carries it into `Spawn`.
- Both world servers apply it before the first tick: CARLA's `set_target_velocity` on the
  spawned actor, and the PhysX vehicle's initial linear velocity, with the wheels' spin to
  match, on Isaac.
- `scensim_world_check conformance` gains a case: a car spawned at v is at v at the first
  frame, within a tolerance.

The pilot is told the speed it starts at, so a speed hold starts from there. With this, issue
175's model entities can start at speed on seats too, and `--pre-roll` becomes unnecessary for
a replay.
