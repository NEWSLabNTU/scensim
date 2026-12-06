# K2.3: `scensim.static` (plan 2026-12-06, 243; approved by 133 the same day, before any code)

What seats does. SSv2 ignores `scensim.static`, which is the checker's property. The
`maxSpeed = 0` the checker requires beside it does the work: applyAssignControllerAction
(simulator_core.hpp 357-381) sets the entity's velocity limit and its behaviour's max_speed to
it. On seats the car is therefore an ordinary default vehicle. It spawns on its lanelet
offset, it is in every other vehicle's front-entity view and in every condition, and its lane
following targets 0.

The batch form. The batch runs it as its own default vehicle with the controller's maxSpeed
as max_speed, not as the prop that compilable-subset.md first named, because a prop would
not be the front entity a follower stops behind. `compile` accepts maxSpeed in a default
controller only beside `scensim.static` and only at 0, the one value with a seats check.
Any other maxSpeed is refused by name (not compiled yet). The checker's executor-pending
condition is gone; its refusals of a static entity without maxSpeed 0, or with a motion
action, stay. CPU only: BatchRun with the ego played back from truth, as
k23_follow_trajectory's test does.

The rows. Project `scenarios/projects/k23_static` is on Town01's westbound lane by
follow_to_goal's start, with a carla_basic ego:

- `parked`: scensim.static, maxSpeed 0, no Init speed, at x = 250.
- `follower`: a default vehicle at rest at x = 300, which follows its lane and stops
  behind `parked`.
- `parked_still`: StandStillCondition on parked, 3 s.
- `follower_close`: RelativeDistanceCondition from the follower to parked, freespace
  longitudinal, below 8 m.
- Success at 25 s. Failure on a collision of follower and parked, or of the ego with either.
- The ego drives to x = 315 and stops, behind both.

Seats acceptance. The predictions go on the NAS with a sha256 before the run and are scored
as written:

- P1: parked, every frame, on both sides, stays within 1e-6 m and 1e-9 rad of its first
  frame, at speed 0.
- P2: the follower's batch-against-seats position error is at most 2.8 cm every frame (K2.4's
  NPC bound), and its final gap to parked agrees within 2.8 cm.
- P3: every storyboard element's first-running and complete step is equal on both sides
  (`agreement.compare`).
- P4: the outcome is success on both sides, with no collision.
- P5: in the checker, cs6_cut_out_stopped_car keeps only its other conditions (camera, model,
  per-slot assets), and a static car with a SpeedAction is still refused by name.

The seats run is one CARLA run of k23_static, handed to 241 by runbook, on GPU1's queue after
the items already there (133). Its gap trace becomes the test data
`test/data/seats_k23_static.json`.

Built 2026-12-06 (branch k23-static): test_static_executor, red first, then compile's
`Entity.max_speed`, BatchRun's per-vehicle controller max_speed at spawn and reset, and the
checker; P5 holds in the tests. P1 to P4 wait for the seats run.
