# 175: a model entity starts at rest; an initial speed is batch-only

> The testing-framework studies named here (`scenarios/projects/k13_platoon`) are in
> [NEWSLabNTU/2026-scensim-testing-studies](https://github.com/NEWSLabNTU/2026-scensim-testing-studies)
> (private) since #134, at the same paths.

**Status:** fixed in code and tests (092 K13 step v; plan approved by 133, 2026-11-25). **Severity:** medium. A
scenario that gives a model entity an initial speed gets a run that silently ignores it, and no
scenario can start a model car moving, which a platoon at speed needs.
**Found:** 2026-11-25, scensim 241, planning 092 K13 step v (the platoon search on Town05's
`west_avenue`): the model car M has to start at 22 m/s at its equilibrium gap, and nothing
starts it moving.

## What happens

- **The batch drops an initial speed without a word.** `compile_scenario` takes an Init
  `SpeedAction` (`AbsoluteTargetSpeed`) on any entity, a model entity's too, into `c.speed` and
  `c.speed_set`; the model block's reset (`core.py`, the models' `reset`) then sets every model
  entity's speed to 0. A probe (`k13_platoon_idm.xosc` with an 11.0 m/s step `SpeedAction`
  added to `follower`'s Init, on test_core's straight world) prints `compiled: speed 11.0
  speed_set True` and `after reset: model v 0.0`. A silent drop is worse than a refusal: the
  scenario reads as if the car started at that speed, and nothing says it did not.
- **In Init the rule is a convention, not a check.** The K10 and K13 scenarios say "the model
  alone moves the follower: no storyboard action names it". The Story's side is enforced: each
  Story private action the batch compiles refuses a model entity by name (a SpeedAction or a
  LaneChangeAction on one is "a model entity", a RoutingAction is the ego's only; test_compile's
  `cs1_walker_dartout.xosc` case). Init's is not: the batch's compile takes a SpeedAction on a
  model entity and skips a ControllerAction on any entity. On seats the world server spawns a
  model entity at rest and moves it only on the model's commands.
- **A model car cannot reach speed in a lane.** With the set's a (0.362 m/s^2) or K13 step v's
  range [0.2, 0.6], an IDM car from rest needs well over a minute and far more than Town05's
  372 m anchor to come near 22 m/s. Town01's platoon raised a to 1.5 ("ours") for that reason.

## The plan (133, 2026-11-25)

1. **One narrow exception, batch only.** An Init `SpeedAction` on a model entity whose target is
   `AbsoluteTargetSpeed` and whose dynamics shape is `step` sets the entity's speed at reset in
   the batch: the models' reset takes `c.speed` where `c.speed_set`, 0 elsewhere. The model's
   first decision (issue 165, on the reset observation) reads that speed.
2. **Every other action on a model entity is refused, by name**, in the batch's compile: in
   Init anything but a TeleportAction and that SpeedAction (another shape, a relative target, a
   ControllerAction, a RoutingAction); the Story's refusals stay as they are (each of its
   private actions already refuses a model entity) and get a test per action. A condition that
   reads a model entity (a trigger) is not an action and stays; nor does the refusal touch the
   model's own ObjectController in the entity's definition (its test, 133).
3. **Seats refuse the exception by name**, citing issue 175: `scensim run` before SSv2 starts
   (beside `check_commands`) and `scensim check`, for any scenario whose model entity has an
   Init `SpeedAction`. No world server or fork change.
4. **A known divergence between the batch and seats.** A scenario with it runs in the batch only,
   so no batch-against-seats agreement check (K10's, K13's check 3) may use one; the agreement
   runner refuses such a scenario by name. **Superseded since issue 204** (2026-12-02, 133): a world server with
   INITIAL_SPEED starts the entity at its Init speed, so the agreement runner now judges the run:
   it takes the scenario when the seats truth shows each such model entity within 0.1 m/s of its
   Init speed at S and the 5 frames after, and refuses by name otherwise (the section at the end).
5. **K13 step v's scenario lives with the batch's cases**
   (`src/scensim_sampler/examples/cases/`, beside `k13_platoon_idm.xosc`), not in a seats
   project's `scenarios/`, since seats refuse it. Its search spec stays in
   `scenarios/projects/k13_platoon/searches/`, which takes Town05 for the map.
6. **The equilibrium gap (133).** IDM's equilibrium gap at speed v behind a leader at the same
   speed is s_e = (s0 + vT) / sqrt(1 - (v/v0)^4), not s0 + vT: at v 22 m/s and v0 24.58 m/s the
   free-road term makes it about 1.67 times longer at the set's T. M is placed at s_e from each
   sample's T, s0 and v0, gap measured as the model measures it (its front to the leader's
   rear). Before any judgement, the dry run checks that M's acceleration at t = 0 satisfies
   |a| < 1e-6 m/s^2 in every slot.

**Tests.** The batch starts M at the Init speed (and a model entity with none at rest, as
before); seats (`scensim run`, `scensim check`) refuse a model entity's Init `SpeedAction`,
naming 175; another Init action on M (a linear-shape `SpeedAction`, a relative target, a
ControllerAction) and a Story action on M are refused in the batch; the agreement runner
refuses a scenario that has the exception.

**Before the code: the refusals over every tracked scenario with a model entity** (133;
2026-11-25, a scan of the 113 tracked `.xosc` files, `scan175.py`): 9 have one (the CS1 walker
in `k12_commanded`'s three and four sampler cases, the follower in `platoon_town01.xosc` and
`k13_platoon_idm.xosc`). None has an Init action on its model entity other than a TeleportAction,
so none is newly refused. The two `cs1_walker_dartout*.xosc` cases have a Story SpeedAction on
the model walker, which the batch already refuses today (test_compile, test_subset).

It lands in K13 step v's one gated landing, asking 133 first.

## Since issue 204

A world server with INITIAL_SPEED starts a model entity at its Init speed, and the model takes
it from there. CARLA's does (a COMMANDED body starts at the speed and coasts until its model's
first command), so the seats refusal applies only where the server starts it at rest: Isaac's,
until its INITIAL_SPEED lands. The refusal there names both issues.

## Since issue 204: the agreement refusal (092's replay survey, R2; 243, 2026-12-02)

092's replay survey found `agreement_run --ego-from-truth` refusing platoon_town01's two seats
runs (092-e1/139/issue204, CARLA, both passed) by plan item 4: "follower: an Init speed on a
model entity is the batch's only (issue 175), so no agreement with seats". Item 4 was right when
every seats run started a model entity at rest. Since issue 204 it holds only where the world
server lacks INITIAL_SPEED, and there `scensim run` refuses the scenario before SSv2 starts
(`attachments.initial_speed_problems`, CARLA the one simulator that offers it), so no seats run
with the exception started its model entity at rest.

The two runs' truth says the same (read-only, 2026-12-02): the follower's Init target is
`$lead_speed`; at S (frames 19 and 11 after the first) it moves at 8.0 m/s, and 7.994 five
frames later, in both. The batch starts it at that speed too (item 1), so the divergence item 4
guards against is gone for them.

133 chose the evidence rule the same day: agreement takes a scenario with the exception when
the seats truth shows each such model entity within 0.1 m/s of its Init speed's magnitude at S,
and not below half of it in the 5 frames after (a start right at S that drops toward rest, a
physics re-apply resetting the velocity, still refuses; the model's own acceleration or braking
there is taken, 139's review), and refuses by name otherwise, naming the entity, both speeds and
the frame. A hard brake from a low Init speed below half within those frames is refused as a
reset, out of scope by name (133): the run is left unmeasured, not judged wrong. Judged on the run, not the simulator's name; the row records
`init_speed_checked`. Seats and the batch are otherwise unchanged.

Tests: src/scensim_batch/test/test_agreement_init_speed.py (taken at the Init speed held; a rest
start, a drop after S, a missing entity and a truth too short refused; no exception, no check;
agreement_run's from_truth refusing and taking on the evidence), red first.

### The prediction's score (2026-12-02, code at 0b917871)

Scored as written, 2 of 3 hit (NAS 092-replay-survey/243/prediction-175.md, score-175.json,
rows-175/, SHA256SUMS-175):

1. **Hit.** Both platoon_town01 runs reach a row; the follower's Init speed 8.0, its seats speed
   8.0 at S and 7.92 to 7.99 over the 5 frames after.
2. **Hit.** Both agree on the outcome: storyboard passed and passed, box_gap passed and passed
   (closest 2.599 and 2.608 m on seats, the batch within 0.0001 m).
3. **Miss.** The follower's pose stays within 0.4 m in both, but its decisions do not agree:
   `stopped` at step 291 on seats and 292 in the batch, in both runs (the `follow` at 0 agrees).
   A one-step offset on the model's own event, not looked into here.

Not predicted, reported: every trigger offset 0; the ego and the lead at 0.0 m.
