# 204: a seat spawns every car at rest, whatever its Init SpeedAction

**Status:** fixed in code and tests on CARLA (139; plan approved by 133, 2026-11-28) and on
Isaac for an ego of the autoware interface (2026-11-29). A world server without INITIAL_SPEED
refuses a nonzero start speed by name. `--pre-roll` stays, opt-in. **Severity:** medium. A batch record whose ego starts at speed cannot be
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

## The fix

A world server that has the capability starts an entity at its Init speed, at the scenario's
start, and holds it before then.

- **The SSv2 fork** (`managed-ego-unforked`, af86e29a, bacd9865). An entity takes a step
  `AbsoluteTargetSpeed` SpeedAction before t = 0 as its start speed (`takeInitialSpeed`); a
  model vehicle takes it only as that. `API::updateEntityInitialSpeedsInSim` sends each once
  (`UpdateEntityInitialSpeedRequest`, field 18), before the goals. "Before the start" is
  "not after it": the scenario time is NaN until the clock starts (bacd9865; a model car's Init
  speed was refused live until then).
- **The world protocol** (15d1864e, 63f03d04). `SetInitialSpeed{handle, speed}` and the
  capability `INITIAL_SPEED`. The shell keeps the speed and hands it to the world right
  before the entity's start step (`World::set_initial_speed`), after `initial_speed_taken`
  at take time, so the world can prepare. `SimBackend::update_entity_initial_speed` refuses
  by name by default.
- **The bridge** forwards field 18 as `SetInitialSpeed`. A speed of 0 is a no-op; a server
  without the capability refuses a nonzero speed by name, naming this issue.
- **CARLA's world server** (1f3aaf8f, bde3f4e7). A car is parked at spawn. Once it has
  landed from its spawn drop (still under 0.1 m/s after 0.2 s, or 0.5 s in any case), it is
  released with a synchronous control batch, since PhysX ramps a brake out over about 0.1 s.
  At the start it is set to v / (1 - k) along its heading, where k is the share the wheels
  take to spin up (0.0212 for the Model 3, from PhysX's 20 kg wheel). A start on a grade over
  7 degrees, before the car has landed, or with too short a release lead is refused by name.
  A COMMANDED body starts at the speed and coasts until its model's first command.
- **acb** (ee69ca46). Before a session's first command that asks for motion, a stop command
  to a car at rest is not applied, so a pilot's pre-start hold does not re-park the released
  car; anything to a moving car applies. The stand-alone demo parks the hero it spawns.
- **Conformance** (`scensim_world_check`, 15d1864e). A car given 5 and 10 m/s holds its pose
  within 1 cm before the start, is at the speed on the start frame, loses no more than the
  coast-down and its grade allow over 1 s, and keeps its heading. A speed after the start is
  refused, and a kinematic body takes none. CARLA Town01: 42 passed. On Town03's 4.9 degree
  slope every start-speed case passes. That run's only failure is issue 209, which is not
  this issue's.

### Measured

K11c's 14 failures replayed on CARLA without `--pre-roll` (aeb_ttc, lidar and truth_debug):
- speed at the record's pose within 0.003 m/s on all 14 (record 0: 7.986 against 7.988);
- the walker's corridor entry within 0.05 s of the batch's, and its TTC within 0.04 s, on the
  13 that enter;
- the pose held to 0.0 m horizontally before the start;
- the walker's decision agrees with the batch on 13 of 14 (record 1 is the knife edge,
  Tutorial 11).

A 10 m/s start with the pilot holding before it read 9.998 m/s on its first started frame.
Issue 175's model car (k13_platoon on Town01, the follower given `$lead_speed` in Init) read
8.000 m/s on the start frame and passed.

**Lesson:** SSv2's scenario time is NaN before the clock starts, so "before the start" is
compared as "not > 0", never "<= 0".

### What stays

- **An Autoware ego at speed is refused** in `scensim`'s project check, by name. Autoware
  localizes and is engaged standing, so it cannot start moving. The fork's start speed serves
  only non-Autoware egos (`simple`, agents) and model entities.
- **Issue 175's refusal stays where the server starts at rest**: on Isaac only an ego takes a
  start speed, so a model entity's Init speed is still refused there, naming this issue. On
  CARLA it starts at that speed.
- **The pedestrian gap stays.** A walker's model sets its own speed.
- **An Isaac ego of another interface** (ackermann, vesc) is refused a start speed by name: its
  commands do not follow acb's rule yet. A follow-up if one is wanted.
- **The coast-down's wheel damping** (follow-up, not an issue yet): Isaac's car loses 0.146 m/s
  in 1 s at 10 m/s, a real Model 3 about 0.11. aib's road load is the spec's, field by field
  (Crr 0.0095, Cd 0.23, A 2.2 m^2); the difference is the spec's PhysX wheel damping_rate 0.25,
  0.041 m/s^2 at 10 m/s.

## The fix on Isaac (2026-11-29)

- **aib** (997717312). `Ego.start_at` at the scenario's start: the body's velocity along its
  heading through the tensor view, each wheel spun to v / r, the onboard computers reset so
  their estimator reads the speed from the wheels. It refuses, by name, a car not landed from
  its spawn (still under 0.1 m/s vertically after 0.2 s, or 0.5 s in any case) or pitched over
  7 degrees, as CARLA's world server does, and logs the vertical speed at the start.
- **The car coasts from the start until a command applies** (`PreMotion`). This vehicle runs
  its latest command every substep, where acb applies a command once on arrival, so the stale
  pre-start hold would brake the moving car. `PreMotion` is acb's rule: before the session's
  first command asking for motion, a stop command to a car at rest does nothing; anything else
  applies, a stop to a moving car included.
- **scensim_isaac_world** (e756c25b). INITIAL_SPEED, held by the shell until the start step
  and handed to the ego there (tested under the real shell). A refusal from the car fails that
  frame by name.
- **Conformance** (world_protocol 7d6beda6): 2 s before the start (Isaac's suspension rings
  for 1.5 s after the check's 0.5 m spawn drop, and its sticky tyres catch a 1 cm sideways
  slide at 1.2 s) and a coast allowance of 0.2 m/s in 1 s beyond the grade, which hold both
  servers. Isaac 6.2, on the flat ground plane the check's LoadWorld gives Isaac (no `world`;
  issue 210): 40 passed, 1 failed, the failure issue 210, not this one (it
  fails on the base too). CARLA Town01: 42 passed.

Measured in Isaac (aib's steptest and conformance):

| | start frame | after 1 s with no command |
|---|---|---|
| 5 m/s, conformance | 4.996 m/s | 4.886 m/s |
| 10 m/s, conformance | 9.994 m/s | 9.854 m/s |
| 8 m/s, flat (steptest) | 7.995 m/s | loss 0.132 against the road load's 0.134 |
| 8 m/s, 5 degrees up (steptest) | 7.950 m/s | loss 0.966 against 0.989 |

No drive or brake torque reached the wheels while the car coasted under the stale hold.

**K11c's records on Isaac** (Town01, the simple aeb_ttc pilot on lidar; from the gate install
of 80ec21b1). The start compares with CARLA's on the same records:

| record | ego_speed | Isaac, start frame | CARLA, start frame | pose before the start |
|---|---|---|---|---|
| 0 | 7.988 m/s | 8.016 | 7.986 | held, 0.0 m (both) |
| 2 | 9.279 m/s | 9.308 | 9.277 | held, 0.0 m (both) |

These are not replays. The walker is COMMANDED and Isaac's world server has no COMMANDS, so a
scratch copy of the project stands the walker (no model controller, no attachment). A replay
refuses that copy, since the record pins its scenario file's hash, so each run is the scenario
with its record's values as `--param` (`street` from its anchor). With the walker standing, the
storyboard never ends and SSv2 times out: the verdict is an error, and only the start is
compared. K11c's full comparison on Isaac (the walker's decision, box_gap) waits for COMMANDS
there.

Isaac's start frame reads 0.028 to 0.029 m/s above the record, where CARLA's reads 0.002 below
and Isaac's conformance start (no command) 0.004 to 0.006 below; plausibly the pilot's first
command, applied on the start step. Follow-up: confirm by logging the first applied command's
torque on the start step.

## --pre-roll, now opt-in

For a server without INITIAL_SPEED, or to compare with a pre-rolled start, `scensim run
--replay <record> --pre-roll back|shift` (092 E1b row 2, `scensim.preroll`):
- **`back`** moves the ego's start back along its lanes by aeb_ttc's pre-roll distance, so that
  a pilot holding the record's speed is at that speed when it reaches the record's pose.
- **`shift`** keeps the start and moves the rest of the scene downstream by the same distance.
  It is for a start with no run-up behind it, such as K11c's street 6583, 5 m after a
  T-junction whose two lanes in are 90 degree turns.

Both modes shift every SimulationTimeCondition by the pre-roll's time. Both refuse what a
moved start would change, by name. Each run's result and fidelity row record the change. The
record and its hash are unchanged.
