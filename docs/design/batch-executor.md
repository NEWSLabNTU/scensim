# The batch executor (roadmap 092 K2)

> The testing-framework studies named here (`scenarios/projects/k24_agreement`) are in
> [NEWSLabNTU/2026-scensim-testing-studies](https://github.com/NEWSLabNTU/2026-scensim-testing-studies)
> (private) since #134, at the same paths.

The batch executor runs a scenario in the compilable subset ([compilable-subset.md](
compilable-subset.md)) over N slots at once on an Isaac Lab environment, for training and
evaluating learned policies ([ml-training-interface.md](ml-training-interface.md) sections 5
and 5a). It lives in `src/scensim_batch`. This note grows with its milestones:

| Milestone | What | State |
|---|---|---|
| K2.0 | Isaac Lab v3.0.0-EA as an overlay on Isaac Sim 6.1 (section 3); its Cartpole benchmark on 139 as a 5a reference row | installed; benchmark waits for a free GPU |
| K2.1 | SSv2's default vehicle behaviour, batched in torch (section 2) | in progress |
| K2.2 | The environment: a DirectRLEnv from a compiled scenario and sample records, the ego from aib's rig, the control component through `step_batch`, resets per slot | open |
| K2.3 | The compiled storyboard (conditions, actions) and the truth export (truth-stream.md, schema 2) (section 6) | in progress: the state machine, 10 conditions, SpeedAction and the exits, truth per slot; the rest executor pending |
| K2.4 | Agreement: each "batch" row of the subset on seats and in batch, on the same sample (Town01); each seats run records S, its frames before startNpcLogic, and the batch replays with `start_frames=S` (section 6, scenario time) | open |
| K2.5 | `scensim bench`: throughput at N = 256 and 1024 against a hand-written Isaac Lab environment (the RoboRacer indoor field) | open; the interim search runner it was to absorb is `scensim search run --on batch` since 2026-12-08 (the user's ruling: bench stays the throughput benchmark) |
| K2.6 | The world adapter on a Lanelet2 map (section 7): any map exported once (`map_export`), its queries answered as SSv2's (`world_lanelet`); a polyline world with the same interface | in progress |

## 1. Shape

- **A DirectRLEnv**, not a manager-based one: the storyboard is a state machine, not reward or
  termination terms, and the direct form gives the adapter its own per-slot reset and
  pre-physics step.
- **Compiled, or refused.** The environment is built only from a scenario that
  `scensim-sample compilable` accepts, and only when the environment meets every condition the
  verdict lists (a camera, a fog renderer, a batched model).
- **The ego** comes from aib's rig (the spec's car, the same rig seats run), and its control
  component runs through `sim_vehicle_ecu.batch.load_batch` with `require_vectorised`.
- **Truth** is the content of truth-stream.md's schema 2 as per-slot tensors. Each slot keeps
  its sample record and seed, and exports as a schema-2 file, so any slot replays on seats.
- **Rewards and terminations** are the user's. The environment gives events: contacts, the
  storyboard's end (`exitSuccess`, `exitFailure`) and route progress.

## 2. SSv2's default vehicle behaviour (K2.1)

A vehicle with no controller in SSv2 runs behavior_tree_plugin's vehicle tree
(`vehicle_entity_behavior.xml`):

```
Fallback root
  LaneChange
  FollowPolylineTrajectory
  Fallback follow_lane_sequence
    FollowLane
    Fallback: FollowFrontEntity, StopAtTrafficLight, StopAtStopLine, StopAtCrossingEntity,
              Yield, MoveBackward
```

`scensim_batch.npc` ports the part every SSv2 example's traffic uses: FollowLane and
FollowFrontEntity, on SSv2's jerk-limited speed planner.

| SSv2 | Port |
|---|---|
| `LongitudinalSpeedPlanner::getDynamicStates`, `planLinearJerk`, `forward`, `timeDerivative` | `dynamic_states`, `plan_linear_jerk`: the same operations in the same order, per element |
| `getRunningDistance` (the stop distance) | `running_distance`: the same loop, masked per vehicle until every one reaches its target |
| FollowLane: follow the front entity when it is within the stop distance + own length + 5 m | the same test, `front_entity_stop_margin` 5 m |
| Once following, keep following while a front entity is found: BehaviorTree.CPP's Fallback is not reactive, it resumes its RUNNING child (FollowFrontEntity) without ticking FollowLane, so the hand-off is not re-tested while braking shrinks the stop distance | `DefaultVehicles.mode` carried from step to step; `ssv2_ref.local_target(running=)`; seats' k24_npc_stops_for_ego follower reproduced to 1 mm/s over 300 steps (`test_npc`) |
| Where it starts: the Init pose's x and y are kept, as a lanelet pose with an offset (traffic_simulator `data_type/entity_status.cpp` 28-41: only z and the orientation come from the lanelet), and FollowLane moves that lanelet pose with its offset (`action_node.cpp` 436-440, `lanelet_wrapper/pose.cpp` 302-319); the yaw is the lanelet's | `DefaultVehicles(offset=)`: the Init pose's distance left of its route's start, kept along the route's normal in `poses()`; 0 again where a lane change ends (SSv2 puts it on the target lanelet at offset 0). Until 2026-11-30 the batch started every default vehicle on the centreline |
| Each DynamicConstraint the tree is given is clamped to [0, the vehicle's Performance] (`behavior_tree_plugin` `vehicle/behavior_tree.cpp` 106-137, `setBehaviorParameter`), absent Performance attributes infinite | `DefaultVehicles.performance` (compile's `Entity.performance`) and `limits()`, which the planner and the stop distance read. Until 2026-11-30 the batch did not clamp: a car with Performance maxAcceleration 3 ramped at the default 10 (k23_speed_profile's pos) |
| Reversing: every follow_lane_sequence action's waypoints are empty for a negative speed (`linear.x >= 0` guards), so FollowLane and FollowFrontEntity fail without an update; Yield updates at the target and then fails (`yield_action.cpp`), MoveBackward updates again and runs (`move_backward_action.cpp`); BT.CPP resumes MoveBackward alone after that; at v >= 0 it fails and `VehicleBehaviorTree::update` ticks the tree again (`behavior_tree.cpp` 145-151) | mode 2: the frame a vehicle enters it takes two planner steps (Yield's, then MoveBackward's), one a frame after, both at the target, no front-entity logic; FollowLane's step again once v >= 0. Measured on seats (k23_speed_profile: pos at 7.10 s, fol at 7.95 s). A stop that lands on a speed like -1.4e-17 takes this path too, in SSv2 as in the batch |
| A front entity's candidates: the map poses' Euclidean distance (`EntityManager::calculateEuclideanDistances`, `entity_manager.cpp` 383-391, at the frame's start) below the horizon, max(the trajectory's length, the stop distance) (`action_node.cpp` 209-215) | the same in `front()`. Until 2026-11-30 the along distance plus the other's length, which found a front entity up to its length early: k23_speed_profile's pos braked 0.55 s before SSv2 |
| The front distance from box edges: the own box's front edge and the other's rear edge, each `centre.x` -+ length / 2 from the pose (`boundingBoxLaneLongitudinalDistance`, `getDistancesFromCenterToEdge`), plus half the own length | `DefaultVehicles(cx=)` and the others' `cx` from each entity's BoundingBox/Center; corners shifted by it (k24: pose distance less 2.48 m, where centred boxes gave 2.396) |
| The ego as the default vehicles see it: read back in the tick, so per world frame two frames old | after_physics hands `_observe` the ego of two steps before for the vehicles; the observation's stays current |
| FollowFrontEntity: 0 inside the stop distance, the front's speed + 2 m/s beyond stop + length + 5 m, the front's speed between, clamped to [0, target]; the target when it is not above the front's speed | the same rule (`front_entity_margin` 5 m, `speed_step` 2 m/s) |
| the front entity: within ±90° of the heading, on the path (its box within half the own width of the spline), ahead, within the horizon clamp(5 v, 20, 50) m or the stop distance; its distance is the bumper gap plus half the own length (`splineDistanceToBoundingBox`) | the same tests, on the route's centreline |
| the move: arc length advanced by the mean of the old and new speed times the step (`calculateUpdatedEntityStatus`) | the same |
| the target: the last SpeedAction's, else the route's speed limit | `set_target_speed`, else `speed_limit` |

Two differences are by construction:

- **The path is piecewise linear** through the route's centreline points, where SSv2 uses a
  Catmull-Rom spline through the same points. Poses and headings differ by the spline's
  deviation from the chords. K2.4's agreement measures it.
- **The front entity's box is projected per corner** onto the path, where SSv2 measures the
  box's distance to the spline by bisection (`distanceToSpline`). Like SSv2, a box counts as
  ahead when a corner is within half the own width of the path, or else when the path crosses
  the box (SSv2's `getCollisionPointIn2D` fallback): a truck wider than the car, centred on its
  path, is seen. A box already overlapping the bumper (a negative gap) is no front entity, in
  SSv2 too (`splineDistanceToBoundingBox` returns none); its contact is the collision's.
  Both cases are pinned by a test against the reference.

Not ported yet: the tree's StopAtTrafficLight, StopAtStopLine, StopAtCrossingEntity, Yield and
MoveBackward, FollowLane's right-of-way check, LaneChange and FollowPolylineTrajectory. The
compile step refuses a scenario whose default-behaviour vehicles would need one of them (a
route over a stop line or an active signal, a crossing, a lane change): these are the gaps,
each a later row.

SSv2's planner exceeds its own jerk limit on arrival: it caps the acceleration at
(target − v)/dt, so the step that reaches the target drops the acceleration at once (45 m/s³
in the test at a 0.05 s step). The port keeps this.

**Tests** (`src/scensim_batch/test`): SSv2's logic transcribed for one vehicle in plain floats
(`ssv2_ref.py`).

- The planner equals it bit for bit over 400 random states.
- The stop distance equals it to 1e-9.
- 64 slots of a follower behind a lead equal 64 scalar runs to 1e-6 over 300 steps.
- An entity counts only when it is ahead, in the cone and on the path.
- Vehicles in one slot see each other.

All pass in the system Python (torch 2.0) and in Isaac's (torch 2.11).

**Cost, CPU** (8 threads, 139 under load 8 to 12): 4 vehicles per slot plus the ego take
19.8 ms per step at N = 256 and 86 ms at N = 1024, about 50 k vehicle-steps per second. The
stop-distance loop and the corner projection (slots × vehicles × entities × 4 corners × route
segments) dominate. The GPU number waits for an announced bench window. A closed-form stop
distance would remove the loop: the distance from (v, a) to 0 is fixed per constraint set, so
a table over (v, a), or computing it only when a front candidate lies within the horizon,
bounds it (a gap, for K2.5).

**A route ends; the vehicle re-plans** (fixed 2026-12-01). A vehicle's route is a fixed length
of centreline (`BatchRun(route_length=)`, 300 m by default). Until 2026-12-01 it was planned
once, from where Init placed the vehicle, and a vehicle past its end held the end pose: this
section said the routes must cover the episode, and nothing checked it. K2.4 batch 1's
`town01_follow_to_goal` found it: its lead (4 m/s, 120 s) froze at 75 s, 300 m, while seats'
drove on through two junctions.

SSv2 has no such horizon. Each frame its route planner takes the lanelets following the
entity's current one (`route_planner.cpp` 40-64; with no route, `route.cpp` 113-140
followingLanelets: the first "straight" next lanelet, else the first next). `world.route`'s
`following` already made that choice. So a vehicle past half its route now gets a new one, of
the same length, from its current lanelet pose (`DefaultVehicles._extend_routes`).

The pose is matched only on the lanelets of the route it is driving (`world.route_chain(...,
lanes=)`), as SSv2 canonicalizes an entity's pose against its route's lanelets. Matched on any
lanelet, a re-plan inside a junction took the overlapping turn and left by 228 m.

A re-plan happens on eager steps only, so a lazy stretch makes no sync; half a route, 150 m, is
more than a lazy stretch covers.

On the K2.4 lead the 150 m re-plans give exactly what one 700 m route gives. That lead is within
3.9 cm of seats on the first junction curve and within 6.3 and 7.7 cm on the two after 300 m:
the lanelet-joint excess, which moves by a few cm with where the spline is cut
(`test_route_horizon.py`). The test's 8 cm bound covers that excess and is not a limit of its
own: it tightens to 5 cm when the per-lanelet spline lands.

## 3. Isaac Lab as an overlay (K2.0)

`scripts/isaaclab_overlay.sh <isaac-venv> <dest>` installs Isaac Lab beside an Isaac Sim pip
install without changing it.

- **The tag: v3.0.0** (e3f7d9ff), on Isaac Sim 6.2.0.0, which it pins (roadmap 095). Until
  then it was v3.0.0-EA (ae37b028) on Isaac Sim 6.1.0.0, which that tag pins; the script
  still takes it by `ISAACLAB_TAG` and `ISAACLAB_COMMIT`. 3.0.0's packages are a uv workspace
  whose members import one another (isaaclab imports isaaclab_ov): every member under
  `source/` is installed, and the dependencies are the root pyproject's and the members'.
  Watched: the isaacsim 6.2.0.0 wheel brings warp-lang 1.20.0.dev, Isaac Lab pins 1.17.0;
  the Isaac venv's is kept.
- **How it works.** It makes a venv of its own under `<dest>`, which sees the Isaac venv's
  packages through a `.pth` file. Isaac Lab's packages are installed editable from a checkout
  at the tag, without dependencies (under v3.0.0-EA: isaaclab, isaaclab_physx,
  isaaclab_newton, isaaclab_contrib, isaaclab_assets, isaaclab_tasks and isaaclab_rl; under
  v3.0.0 every workspace member, 14). Then it installs only the
  third-party packages that the Isaac venv lacks, constrained to the Isaac venv's own versions
  (27 on 139: gymnasium, rsl-rl-lib, hydra-core, onnx, transformers, open3d, and others).
- **What it leaves alone.** torch, isaacsim and warp stay the Isaac venv's. Its warp is
  1.19.0.dev, where Isaac Lab asks for 1.16.0; Isaac Sim's own wins, and the benchmark will show
  whether that matters.
- **Measured on 139** (2026-11-21):
  - the overlay is 1.9 GB, plus 132 MB of source, and / went from 90 to 88 GB free;
  - the Isaac venv's `pip freeze` is identical before and after;
  - `pip check` reports only the Isaac venv's own two pre-existing lines;
  - `isaaclab`, `isaaclab_tasks`, `isaaclab_rl` and `DirectRLEnv` import, with torch
    2.11.0+cu128 and warp 1.19.0.dev.
- **Running it** needs `OMNI_KIT_ACCEPT_EULA=YES` and the NVIDIA Vulkan ICD, as aib's
  `isaac_env.sh` sets for the same install.

## 5. The engine backends (K2.2): A, the PhysX vehicle; B, an articulation car

Two backends behind core.BatchRun's contract, named, not hidden (133, C):

- **A, `physx_vehicle`**: N copies of aib's PhysX vehicle, the same car, tire model and
  physics as seats (aib's `Vehicle.actuate`: the actuation from a component stepped outside
  it). It is K2.4's agreement path: a batch run on it can be checked against a seats run.
  Isaac Sim 6.1's physics tensor API has no vehicle view (articulation, rigid-body, deformable
  and contact views only), so its writes and wheel-state reads are per car: `vectorised =
  False`, and a throughput bench refuses it.
- **B, an articulation car**: a body of the spec (roadmap 083 `bodies:`, `isaaclab-articulation`,
  from `effective(spec, body)`), wheels as joints, stepped as tensors. Its tyre and contact model
  differ from PhysX's vehicle one, so its gap to A is a named body difference. It is the
  throughput path (K2.5), and the side comparable with WheeledLab (094), which also drives an
  articulation car; A is what seats fidelity costs.

**A measured** (139, 2026-11-21; contended: other users' jobs held the GPU at 96-98 % and 12.3
GB, so the timings are an upper bound, to measure again in a clean window). The smoke
(`scripts/smoke_physx_vehicle.py`): N cars on a ground plane, 150 N m on each wheel, 4 s at
240 Hz.

| N | pass | ms per step | per car | of it: actuate | PhysX step | sample |
|---|---|---|---|---|---|---|
| 1 | yes | 1.4 | 1381 µs | | | |
| 4 | yes | 4.6 | 1156 µs | | | |
| 16 | yes | 9.8 (10.4) | 612 (609) µs | 51 | 143 | 414 |
| 64 | yes | 38.1 | 596 (593) µs | 51 | 139 | 403 |

Pass means every car moved as one: the same distance to 0.08 mm (float32 at the grid's
offsets) and the same speed (3.267 m/s). Peak GPU memory, every user's: 15.4 GB of 32.
Reading the cars back (`Vehicle.sample`: a pose and a tensor-view velocity per car, four wheel
states) is two thirds of the cost. A rigid-body view over all the cars would batch the pose
and velocity; the wheel states stay per car. At about 0.6 ms per car, A is for agreement at
small N (K2.4), not for training.

**A is CPU physics by nature.** PhysX's vehicle constraints are not GPU-compatible: Isaac
Lab's direct-GPU pipeline refuses them ("non-GPU compatible PxConstraint") and the CPU velocity
setters A's reset uses. The environment (`env.py`) therefore runs A with `device="cpu"`, as
aib's runner does, with scene queries on. Engine A needs exactly two settings beyond Isaac Lab's defaults:

- `device="cpu"`: PhysX's vehicle constraints are not GPU-compatible (above);
- `enable_scene_query_support=True`: a PhysX vehicle finds the ground by raycasting each
  wheel, and Isaac Lab turns scene queries off by default. Without them the env smoke's
  steer (0.051/0.049 rad for 0.05) and wheel spin reached PhysX but every wheel was off the
  ground, tire force 0, and every ego coasted to rest on its body.

Fabric is not one of them: with scene queries on, `use_fabric` True and False gave the same
run to the last digit (egos 5-8 m/s to 7-10 m/s in 2 s, about 480 N per tire), so it stays
Isaac Lab's default. `scripts/smoke_env.py` asserts the read-back from PhysX (wheels on the
ground, front ones steered, tires pushing, egos sped up) and exits non-zero otherwise;
`--fabric on|off` overrides the setting. Only B runs on the GPU pipeline; 094's rate comparisons with stock
are B's.

**B, `articulation`** (K2.2b): the car from sim_vehicle_spec's neutral body file,
`generated/<car>/articulation[_<body>].yaml` (sim_vehicle_spec.articulation, on `effective(spec,
body)`; no simulator in it), which `scensim_batch.articulation` turns into a USD stage
(`write_usd`, pxr only) and an Isaac Lab `ArticulationCfg` (`articulation_cfg`: the joints'
drives as actuators, self-collisions off). The chassis hangs on four prismatic suspension joints;
the front corners steer on revolute joints; the wheels spin on revolute joints. The actuation is
the component's (`drive`, `brake` [N, 4], `tire_angle` [N]), as A takes it, written as joint
targets in one call per step (`vectorised = True`). `apply_joints` bypasses the component
(steer and spin targets straight to the joints: 094 P2's second measurement, and the only way
into a velocity spin drive, an RC car's).

What makes B a different car from A (and seats), each named here and in the body file's
`choices:`:

| | A (seats' PhysX vehicle) | B (articulation) |
|---|---|---|
| tyre | PhysX's tire model: slip curves, load sensitivity | a rigid cylinder in Coulomb contact, `tires.friction` per axle times the ground's; no slip curve, no load sensitivity |
| drivetrain | PhysX's, the component's torques per wheel | none: the component's torques straight on the spin joints |
| brake | PhysX's wheel brake | an explicit torque with stiction: full torque while the wheel turns, never reversing it, holding it at rest; what turns with the wheel (its share of the car when gripping) estimated from the step before, and the wheel alone whenever its tyre carries no load (the suspension's spring force) or slides (243) |
| a car whose drives are stock's (094 P2's MuSHR) | -- | the spec's `articulation:` drives: a DC motor (Isaac Lab's DCMotorCfg, velocity targets) on the driven wheels, passive undriven ones, a rigid suspension, `steer_law: tan` (tan(d) on both front steer targets); the component's torques need an effort spin drive, so a DC-motor body takes joint targets (`apply_joints`) |
| steer | PhysX's wheel steer angle, set | a stiff position drive per front wheel (the front tyre's largest scrub torque moves it 1 mrad), Ackermann angles from the bicycle angle |
| suspension | PhysX's sprung masses | a prismatic spring-damper per corner (the spec's ride frequency and damping), preloaded to rest at design height |
| masses | PhysX's vehicle | the chassis box plus 0.8/0.1/0.1 (rear 0.9/0.1) of `wheels.mass` per corner at the hubs; the whole car's centre of mass the spec's |
| physics | CPU only | CPU or GPU pipeline |

A car may name the asset it is (sim_vehicle_spec's `body.asset`: the USD, its sha256, source,
licence and a map of the generated body's joint and link names onto the asset's); engine B then
loads that articulation, with the spec's drives, instead of building the generated body
(`ScensimEnvCfg.asset_root`, a host setting, is where it lives; a file whose sha256 differs is
refused, and so is an asset whose mass, as PhysX reads it, is not the spec's within 1 %). What
the asset's own config sets over its USD at spawn is the spec's too (`body.asset.spawn`: the
articulation's solver iterations and thresholds, its rigid bodies' properties, keyed by the USD
attributes they set), applied by `articulation_cfg` and read back from the stage when the env
starts, which refuses a car that does not hold them (`spawn_mismatches`): the MuSHR's USD authors 32 position and 1 velocity solver iterations and
stock's config 4 and 0, and read alone it ran 8 times stock's (094 P3, 2026-11-22: physics 18.4 ms
a step at 256 envs against stock's 7.2; 7.5 with them). 094
P2's MuSHR is one, because the generated body did not match stock's own within 5 %: the
generator's measured cost (2026-11-22, stock's commands to the joints, GPU, 1/200 s, stock's
4/0 iterations; yaw the mean over each phase's second second, the last sample in brackets):

| body | straight v | turn (d 0.3) yaw | hard turn (d 0.488) yaw | turn steer, left / right of 0.309 |
|---|---|---|---|---|
| stock's own (WheeledLab's cfg on its USD; 241 and 139 alike) | 2.085 | 0.982 | 3.015 (2.887) | 0.152 / 0.308 |
| generated from the spec | 2.106 | 0.829 | 3.425 | 0.306 / 0.121 |
| generated, with stock's inertias, corner masses and rigid-body properties | 2.107 | 0.929 | 3.509 | 0.299 / 0.135 |
| engine B on stock's asset (body.asset) | 2.088 | 0.981 (0.978) | 2.972 (3.142) | 0.153 / 0.308 |

Both bodies steer their wheel joints by name and their axes agree (each front wheel's world
heading is its joint's reading on both); the generated body's front wheel that cannot hold its
target is the outer one, stock's the inner, for a reason not isolated (its root is a 0.1 kg
base_footprint with fixed joints to five links, and its wheels spawn 3.7 mm into the ground).
On stock's asset the brake from 2.7 m/s runs 1.122 m against stock's 1.084.

**B measured** (139, 2026-11-21; contended: other users held the GPU at 97 % and 11.5-14 GB, so
the timings are an upper bound). `scripts/smoke_articulation.py`, tesla_model3 (carla-0.9.16
body), ground friction 1.0, 240 Hz: 400 N m on each rear wheel for 4 s, then 1500 N m of brake
on every wheel to a stop, then a constant 0.15 rad bicycle angle at about 4 m/s for 8 s.

| device | N | straight: v after 4 s | brake: decel | steer (FL, FR): target / read back | circle radius / bicycle L/tan | ms per step |
|---|---|---|---|---|---|---|
| cpu | 1 | 4.794 m/s | 8.28 m/s² | 0.1565, 0.1440 / 0.1546, 0.1435 | 20.22 / 19.88 m | 0.62 |
| cuda:0 | 4 | 4.795 m/s (x 9.593-9.595 m) | 8.22 m/s² | 0.1565, 0.1440 / 0.1554, 0.1427 | 20.03 / 19.88 m (spread 0.03) | 45.8 |

Every check passes on both pipelines: the cars moved as one, straight (|y| < 1 mm), with the
driven wheels' torque read back from the actuators (400 N m) and rolling at v/r to 0.2 %; they
stopped; the steer joints reached their Ackermann targets to 2 mrad; and the turn is 1-2 %
wider than the bicycle's at 0.85 m/s² of lateral acceleration. The straight-line speed is the
torque's (800 N m at r 0.37 on 1760 kg and four wheels' inertia: 1.20 m/s², 4.80 m/s in 4 s).
Two defaults changed on the way, both from this smoke: the steer drive (a 10 Hz drive on the
knuckle's inertia let the outer wheel lag 0.037 rad: a 27 m circle for 20) and the brake (a
clamp to what stops the wheel alone left a slow tail near standstill: 4.75 m/s² for 9).

The GPU step is not a throughput number: N = 4 on a GPU at 97 % from other users, and the
backend reads the state back to the CPU every step (BatchRun's contract is CPU tensors). K2.5
measures B's throughput in an exclusive window, with the actuation and read-back kept on the
device.

## 6. The compiled storyboard and the truth export (K2.3)

`scensim_batch.storyboard` compiles a scenario's Story, Act, ManeuverGroup, Maneuver, Event and
Action elements into one state machine over N slots, every element's state an [N] tensor, and
ports SSv2's interpreter where it and the OpenSCENARIO text differ (its module docstring lists
each point):

- `StoryboardElement::evaluate`: an element's stop trigger first, then standby, start, running,
  end (back to standby while executions remain), complete, re-dispatched within one tick; a
  stop transition overrides and evaluates every child. An overriding Event overrides every
  event of its maneuver, itself included (its stopTransition fires), and restarts its actions.
  ManeuverGroup::start sends every maneuver to its startTransition before the group runs
  any of them, complete ones included, so a group's second execution reruns its (already
  complete) maneuvers in its one tick, emitting their transitions and counting their
  executions, and reruns no event; the batch does the same (issue 190). Before it, the batch
  started each maneuver as the group reached it, so a condition on a later sibling's
  startTransition fired a tick late, even in a group of one execution.
- `Condition::update_condition`: each evaluation appends (time, value); the value used is the
  newest entry at least `delay` old; an edge compares it with the one before. A start trigger
  appends only while its element is in standby. The test checks the batched form against a
  line-by-line scalar port on random per-slot sequences, masks and delays.
- The rules: equalTo within machine epsilon, notEqualTo exact; standstill |v| <= epsilon; a
  lane-coordinate distance signed; a StoryboardElementStateCondition latched once seen.
- SpeedAction on SSv2's default vehicles, as `EntityBase::requestSpeedChange` does it: step
  sets target and speed; linear (cubic and sinusoidal map to linear in SSv2) sets the
  acceleration and the acceleration or deceleration limit to the rate until the speed passes
  the target, then resets the limits. A time or distance dimension's value is that rate too, as
  SSv2 casts it (issue 219: `DynamicsDimension` maps only `rate` and returns the
  `Constraint::Type`'s first member, LONGITUDINAL_ACCELERATION, for the others; held to seats by
  k219_speed_dimension, `test_speed_dimension`). Until 2026-11-30 the batch took a time as a
  change over that time and a distance as the target alone.
- SpeedProfileAction on SSv2's default vehicles (`storyboard.SpeedProfileAction`, float64 op
  for op): each entry a speed change as the interpreter builds it (position: LINEAR at the
  default 10 m/s^2, or (target - v) / time with a time; follow: the target alone; entityRef:
  a continuous relative target), the profile's finite DynamicConstraints written first; the
  next entry when the speed equals the target to DBL_EPSILON, completion after the last.
  SSv2's job slots carry it (`BatchRun.velocity_job`, `accel_job`): per vehicle a
  LINEAR_VELOCITY job (none, continuous, until reached within 0.01 with its cleanup releasing
  the target, continuous relative from the reference's start-of-frame speed) and a
  LINEAR_ACCELERATION one, appending inactivating the active job of its type with its cleanup
  at once, as `JobList::append` does. A timed ramp landing within 0.01 but not exactly never
  advances and the vehicle runs to the route's speed limit: k23_speed_profile's pos, held to
  seats (092's K2.3 records the quirk).
- The end: exitSuccess and exitFailure end their slot (Isaac Lab's `terminated`). A storyboard
  that completes or is stopped ends nothing, as in SSv2, where only the test runner's timeout
  ends such a run; the environment's episode length plays that role (`truncated`).

The storyboard ticks at reset (time 0) and after every step, on the state the step left.

**Scenario time** is SSv2's `SimulationClock::getCurrentScenarioTime`: A(S + k) - A(S), A the
step (`realtime_factor / frame_rate`) summed in a double from the node's start, S the frames
before `startNpcLogic`. The fork's `clock_source:=simulator` moves ROS time onto the world's
integer `sim_time_ns` and leaves scenario time as it is, so a SimulationTimeCondition on seats
reads the summed double. Which frame first passes a boundary depends on S (t > 1 at 0.05 s:
frame 20 or 21), and S differs between seats runs; `BatchRun(start_frames=S, step_time=dt)`
reproduces a given run's, and K2.4's seats comparison has to carry it from the run: the
truth's frame lines say `npc_logic_started` (from the status that staged each frame), and
`scensim.truth.start_frames` counts S from their frame numbers. SSv2's tick S starts the clock
and sends that status, and evaluates the storyboard first in tick S + 1, at scenario time dt;
BatchRun.step advances the clock and then evaluates, so its first evaluation is at dt too
(243).

**The route goal.** Under `--ego policy` the ego's AcquirePositionAction and AssignRouteAction
(Init or story) are the policy's task, not actions to execute (133): the slot's
`obs["route"]` holds the route polyline (the world adapter's `route_through`: on a LaneletWorld
the lanes' centre lines along lanelet2's route, else the chords through the waypoints; section
15), the goal pose, the ego's progress along it, the distance left and to
the goal, and `goal_reached` (within 1 m, latched) with its onset `goal_reached_now`. The ego's
FollowTrajectoryAction would drive the ego over the policy: refused (seats). Another entity's
routing executes, and is executor pending.

**Lane changes** (`storyboard.LaneChangeAction`, `npc.DefaultVehicles`) are SSv2's
LaneChangeAction under its FORCE policy, the only one the interpreter sets: the shape linear
is LINEAR and every other (cubic, sinusoidal, step) CUBIC; the dimension time, rate and
distance are TIME, LATERAL_VELOCITY and LONGITUDINAL_DISTANCE. At the action's start the curve
is `route::laneChangeTrajectory`'s: the pose 20 m along the lanelet (the distance for a
distance dimension), the target centreline's crossing between offsets +5 and -5 there, the
goal at that s and the target offset, a Hermite curve with tangents of half the start-to-goal
distance (CUBIC: the start heading and the target lanelet's spline tangent; LINEAR: the
chord), its length `HermiteCurve::getLength(100)` as written. The vehicle then moves at the
forced speed (length / T; length / (lateral offset / rate); the current speed), clamped by a
SpeedAction's target, along the curve at u = s / length, and past its end is put on the target
lanelet at the overshoot plus the target s, offset 0, with a route from there. The action is
accomplished as it starts, as in SSv2, whose check reads the behaviour tree's last tick, which
ran before the request. The ego's LaneChangeAction would steer the ego: refused under `--ego
policy`. The map queries are the world adapter's: `lanelet_pose(x, y, yaw)`,
`adjacent_lane(lane, direction, shift)`, `can_change_lane(from, to)`,
`along_lanelet(lane, s, distance)`, `collision_s(lane, p0, p1)` and `tangent(lane, s)`; on a
real map they must be SSv2's (its Catmull-Rom centreline spline, whose tangent is a raw
derivative, not a unit vector), which K2.4 checks on Town01.

**In Isaac Lab** (`env.py`) the step's world is made in `_get_dones`, the first hook after the
physics in DirectRLEnv.step (dones, rewards, resets, observations, in both Isaac Lab 2 and
3.0.0-EA): the last substep read back, the default vehicles moved, the storyboard ticked; so
dones, rewards and observations read the same step, and `BatchRun.reset` merges a reset slot's
observation in without touching the others'. Users override `rewards()` and `dones()`. Ten conditions, SpeedAction and the exit commands
run; every other batch row is executor pending (compilable-subset.md section 8), which the
checker and `compile` both name.

**Truth** (`scensim_batch.truth.TruthRecorder`): every step's entity states per slot, written
per slot and episode as `slot_<k>_ep<e>/truth.jsonl`, a schema-2 truth file that
`scensim_launch/scripts/gap_trace.py` reads, with `sample.json` (the slot's record: the replay
on seats) and `outcome.json` (how the episode ended, the storyboard's state, the seed). The
ego's values are the engine's (`measured`); the default vehicles' and props' are the batch's
(`derived`, `kinematic`); contacts are the ego's box overlaps at onset, impulse unknown.

Measured on CS2 at two samples (onset 60 m at 6.5 m/s^2, 90 m at 3 m/s^2, point-mass engine):
each lead brakes in the tick after it is within 1 m of its own onset, never beyond its rate,
stops at exactly 0 m/s, and gets SSv2's default deceleration limit back; the stop trigger
completes both storyboards at 30 s.

**Freespace distances** (092 K2.4's refusals: `town01_pedestrian` and first_drive's
`pedestrian_crossing`, both `RelativeDistanceCondition freespace="true"` in the entity's
coordinate system, lateral and longitudinal). SSv2 (scenario_simulator_v2 bacd9865) takes |x|,
|y| or hypot(x, y, z) (`relative_distance_condition.cpp` 75-86, 96-107, 109-117) of
`makeNativeBoundingBoxRelativeWorldPosition` (`simulator_core.hpp` 251-265), which is
`traffic_simulator::pose::boundingBoxRelativePose` (`src/utils/pose.cpp` 263-281): the two
boxes' closest points, each relative to the triggering entity's pose, the first less the
second. The closest points are `math::geometry::getClosestPoses` (`common/math/geometry
src/bounding_box.cpp` 58-99):

- each box is its four corners, front-left, rear-left, rear-right, front-right, from
  BoundingBox/Center and Dimensions (`getPointsFromBbox` 129-157, `getDistancesFromCenterToEdge`
  251-263), at the box's top, through the entity's full pose (`transformPoint`,
  `transform.cpp` 65-82), the ring closed (`toBoostPolygon` 220-229), z dropped;
- only when the boxes are `boost::geometry::disjoint`: otherwise nullopt, so a NaN pose, and
  the condition's rule is false (NaN compares false). Boxes that touch are not disjoint;
- every vertex of the other box projected onto every edge of the triggering box (clamped to
  the segment, `pointToSegmentProjection` 101-119), then every vertex of the triggering box onto
  every edge of the other; the first strict minimum is kept, so on a tie the earlier pair's
  components win.

The batch does this op for op in float64 (`storyboard.ssv2_box`, `freespace_offset`), with one
difference: its poses are planar (yaw only). SSv2 rotates the corners and the difference by
the full orientation, so on a slope a pitched pose tilts the box and the components by the
cosine of the pitch; Town01 is flat, and seats decides whether that shows. The lane
coordinate system with freespace (`relative_distance_condition.cpp` 150-170, 194-214, a
lanelet pose between the boxes) and a DistanceCondition with freespace stay executor pending,
named by the compiler.

**On seats** (`town01_pedestrian`, host 118, 2026-12-01; predictions written first). SSv2's
per-tick values of the two conditions were read from `/simulation/context`. They were compared
with the batch's on the seats poses:

- The prediction that both conditions read the same frame's poses failed as written.
- At SSv2's documented pairing they hold within 1e-3 m on all 2150 frames: the longitudinal max
  is the print's rounding, the lateral 1.1e-4 m. That pairing is the ego's read-back a step
  before the other entities, a context line a step after its evaluation (`time-and-ticking.md`;
  issue 224).
- No frame was NaN on either side, so touching is covered by the unit tests only.
- In the batch's replay with the seats ego, three of the conditions' five truth-value flips fall
  on that pairing, a step before SSv2's stamps.
- The walker's two lateral flips were about 1 s early, from the batch's walker (issue 225, its
  stale status time). Since 225's fix the one at 13.10 falls on the pairing too. The one at
  78.50 is a step late: SSv2's value there clears 0.3 by 2.7 mm, and the batch's walker is
  about 3 mm behind SSv2's on that leg, 225's open residual on legs 2 and 3. In
  `test_freespace_distance.py` it is an expected failure until that residual is found.

## 7. The world adapter on a Lanelet2 map (K2.6)

Every map query the batch makes (compile's lane positions, SSv2's default vehicles' routes and
speed limits, the storyboard's lane changes) goes to a world adapter. On a real map it is
`scensim_batch.world_lanelet.LaneletWorld`, answering as SSv2's traffic simulator does, from an
export of the map, since lanelet2 is not in Isaac's Python:

    python3 -m scensim_batch.map_export <map dir> -o town01_map.json      # system Python, lanelet2
    world = LaneletWorld.load("town01_map.json", map_dir=<the map in use>)

The export (`map_export.py`'s docstring is its specification; format
`scensim-batch-lanelet-map` v4) holds what the map says: per lanelet its centre points (SSv2's
own 2 m line, or the lanelet's custom centreline, a two-point one given its midpoint, as SSv2's
cache does; issue 194), bounds, subtype, turn direction, the vehicle routing graph's followers,
predecessors, lane-change neighbours and adjacent lanelets (Germany's vehicle rules, SSv2's
VEHICLE graph), the speed limit, and `routing_length`, the cost lanelet2's routing graph gives
it (`approximatedLength2d`, the left bound's 2D length over every tenth point), by which a
route to a goal is the shortest path (roadmap 092, AcquirePositionAction on a default vehicle;
a v3 export without it still loads, and a route on it is refused by name); and `map_sha256`,
over the map's `lanelet2_map.osm` and `map_projector_info.yaml`.
`load` refuses an export whose digest is not the map's in use, so a stale export is never
used silently.

The geometry is SSv2's, ported line for line: each lanelet's Catmull-Rom spline of Hermite
curves (its length the 100-step sum, s mapped to the curve's parameter linearly), its
polynomial solver (tolerance 1e-7, the real roots of the monic cubic), the curve-segment
crossing (and its rule that accepts a crossing when either axis' parameter is in range),
`getSValue` along the pose's own y axis, `toLaneletPose` (the five nearest lanelets within
0.1 m, crosswalks and untagged lanelets dropped, the first whose spline the pose's ±1 m axis
crosses within 45 degrees of its heading either way), `followingLanelets` (the straight
follower first, else the first) and a route's spline through the lanelets' centre points
joined. The tests check it against SSv2's own spline tests' values (`getSValue` to 1e-11 of
SSv2's `EXPECT_DOUBLE_EQ`, the trajectory and its offset to 1e-6) and the solver against
numpy.

Named differences: the lanelet pose ignores an entity's bounding box (SSv2's `matchToLane`
runs first for one) and the altitude check (the batch is 2D); lanelets equally near a point
(two overlapping at 0 m) are taken in the export's order, where lanelet2's R-tree's may differ. The
routing graph is lanelet2's plain Germany/Vehicle one; SSv2's default is
VEHICLE_WITH_ROAD_SHOULDER (its own RoadShoulderPassableGermany rules), so on a map with
`road_shoulder` lanelets following, previous, left and right can differ (243). Town01 has none.

`LaneletWorld.from_polylines` is a world of polylines with the same interface (094 P2's oval
track: one lanelet that follows itself).

On Town01 (CARLA's Autoware map, 300 lanelets, 169 roads): no lanelet has a lane-change
neighbour (each road has one lane each way), and some curved lanelets have a two-point
centreline in lanelet2 itself (36200: 26-point bounds round a corner, a straight centre line),
which SSv2 reads the same, so its vehicles cut that corner on seats as they do here.

## 8. Agreement with seats (K2.4)

A seats run and a batch replay of it, compared frame by frame (`scensim_batch.agreement`,
`scripts/agreement_run.py`; the project `scenarios/projects/k24_agreement`, in
NEWSLabNTU/2026-scensim-testing-studies, private, since #134). The seats ego is
`replay_pilot` on a fixed command file, each Control stamped with the clock of the frame it
answers; the truth records, per frame, the command the ego's vehicle ran (`command`,
`truth-stream.md`). The batch replays exactly that: what ran, not what was sent. It pre-rolls
its ego through what ran in the trace's lines 0..S, NPCs held and the storyboard idle
(`BatchRun.reset`'s `preroll`), as seats drives its ego before `startNpcLogic`; then step k
runs line S + k + 1's command. Frames pair on scenario time (seats frame S + k is batch step
k). Per entity: max and RMS position error (the simulator's pose for the ego, SSv2's for the
NPCs) and the max yaw error; per storyboard element: the step it first ran on each side;
the two outcomes; the delivery (frames between a command's stamp and the step it ran in,
commands superseded or run again).

What it took, each read from a seats run:

| | cause | fix |
|---|---|---|
| ego 9 m apart | the pilot's hold before command 0 had the seats brake pressed (sim_vehicle_ecu releases in ~0.3 s); a fresh batch component was not | the ego pre-roll |
| lead turned the other way | map_export built the routing graph after moving the map's points, reordering 20 of Town01's 36 branches | map_export v2: the graph on the parsed map, checked against SSv2's own lanelet_wrapper (0 of 300 differ) |
| elements started 2 steps early | the storyboard log's time is after the step, except an exit's (published before the update, at the evaluation's time); SSv2's first evaluation is at dt (the batch evaluated at 0 too); SSv2's storyboard sees the ego two frames before the frame its tick makes (`time-and-ticking.md`) | `context_steps` less a step, not on an exit's lines; no evaluation at reset; the storyboard reads the ego two steps back (243) |
| a following default vehicle 0.9 m off | SSv2's tree resumes FollowFrontEntity (a BT.CPP Fallback is not reactive), where the port re-tested the hand-off each step; SSv2's vehicles see the ego two frames back per world frame; SSv2's front distance is from each box's centre | following kept while a front entity is found; the vehicles read the ego two steps back; the boxes' centres (243) |
| lead 0.36 m, 0.27 rad off in the turn | the route sampled every 5 m and followed chord by chord | a Catmull-Rom cubic on samples 2.5 m apart, arc length the spline's |

The rows (Isaac, engine A, `allow_loop`, one slot; seats on newslab-server139):

| scenario (Town01) | outcome | ego max / RMS | NPC max / RMS / yaw | element offsets | delivery | pre-roll |
|---|---|---|---|---|---|---|
| follow_to_goal (the ego at 1.23 m/s behind a 4 m/s lead; the lead through a turn) | passed / passed | 0.9 mm / 0.9 mm | lead 2.8 cm / 1.4 cm / 0.035 rad | all 0 (goal at step 1263 both) | 1271 of 1271 at delay 0 | 10 steps |
| k24_npc_stops_for_ego (the ego to ~2.7 m/s, braking to a stop at 13 s; a default vehicle 20 m behind at 6 m/s) | passed / passed | 2.4 mm / 2.2 mm | follower 2.6 cm / 2.3 cm / 0 | all 0 (time-up at step 600 both) | 608 of 608 at delay 0 | 10 steps |

A correction (2026-11-22): this section first said, as it landed in f9b0b95d,
that follow_to_goal agreed on every column with its goal "at step 1262 both". The step was a
log line read wrong, not an agreement: the batch took a step off every storyboard log line,
an exit's too, whose time is the evaluation's own, so seats' goal (tick 1263) read as 1262;
and the batch's storyboard then saw the ego one step too fresh (the previous step's, where
SSv2's is two back), which fired its goal at 1262 as well. Both are fixed; the true first row
is the one above, the goal at 1263 on both sides.

The follower, as each fix came in (k24_npc_stops_for_ego, max / RMS): the port as it was,
0.90 / 0.54 m; following kept (BT.CPP's Fallback), 0.199 / 0.126 m; with the vehicles seeing
the ego one step back, 0.159 / 0.101 m; two steps back, 0.072 / 0.050 m; and the boxes'
centres, 0.026 / 0.023 m (the step counts as 139 measured them on 2026-11-22, before the box
centres but the last).

Since 2026-11-30 a default vehicle starts at its Init pose, on its lanelet offset (section 2),
where it started on the route's centreline: the lead 4.4 mm and the follower 22.2 mm from where
SSv2 put them. Replayed with `agreement_run.py --ego-from-truth` on the rows' seats runs (issue
194 step 8's inputs, 121 route points, dataset df499322's Town01), main a50b9fc6 against the
change (main reproduces step 8's v3 row to the digit; NAS `092-k24-spawn/139`):

| row | NPC max / RMS, main | with the offset | over 2 cm | outcome, element offsets |
|---|---|---|---|---|
| follow_to_goal | lead 3.957 / 0.991 cm | 3.932 / 0.886 cm | 20 / 20 steps | passed/passed, 0 |
| k24_npc_stops_for_ego | follower 2.460 / 2.275 cm | 1.049 / 0.479 cm | 600 / 0 steps | passed/passed, 0 |

The follower's error was mostly its start; the lead's maximum is the lanelet joint's transient
(092's K2.4 follow-up), unchanged.

**Wheels** (issue 265 part 4). With the seats run's `--record` directory (`--seats-record`;
the Isaac world server's state.jsonl, whose wheel rows carry `friction_layer`, `load_scale`,
`friction_applied` and `load_n` since scensim_isaac_world #28), an engine run compares every
wheel too: the record's rows pair with the truth's frames S + k on time (`seats_wheels`: a
row's `t` and a frame's `sim_time_ns` are the world server's clock after the same step, never
matched by position, which would hide a timing drift; the ego's position residual is reported
as a check), the batch's are engine A's car and its slot's surface layer after each step
(`batch_wheels`). Per wheel and quantity, max and
RMS of the difference (`wheel_error`); the row agrees when, besides the rest, every wheel's
applied friction is within `--friction-tol` at every step and its load's RMS within
`--load-rms-frac` of its static load (seats' first frame). Neither tolerance has a default:
a run's predictions name them.

Open: k24_distance, whose 8 m never fired on seats (the follower stops 11.55 m off: its
threshold moves to 12 m); engine B's column; the Hermite case on Town10HD (CARLA).

## 9. Device-resident (K2.2c)

Engine B on a GPU sim with `ScensimEnvCfg(device_resident=True)` keeps the batch on the
device: the scenario compiled there, BatchRun's tensors there (its methods run in torch's
device context), the car model and its read-back there (`ArticulationBackend(resident=True)`),
and the control component on torch there (sim_vehicle_ecu's `array_api`, its batch written
once over `sim_vehicle_ecu.xp`). The CPU path is the reference and stays: a numpy component on
a device run gets host arrays each step, the CPU contract. Checked against it:

| check | where | agreement |
|---|---|---|
| the VESC component (roboracer_vesc) alone, 1500 random steps, 8 and 32 cars | numpy, torch CPU, torch CUDA | bit for bit |
| BatchRun on cs2 (a default lead, a braking storyboard), 120 steps, a point-mass backend | CPU and numpy, cuda and torch | poses within 2.8e-14 m, speeds equal, storyboard states and outcomes equal |
| engine B through ScensimEnv, the RoboRacer body and its VESC, 4 cars, 290 steps (`scripts/check_resident.py`) | the CPU path and resident, one GPU sim | x and y equal, yaw within 1.1e-16, v 2.2e-16, outcomes equal; 97 against 188 ms a step, contended rerun 2026-11-22 with a held command aged (BatchRun.before_physics; before, the VESC timed the held command out after 0.5 s, and both paths ran a released motor from then): the same agreement, the car holding 1.28 to 1.50 m/s through the 4 s plan; 65 against 96 ms a step, contended |

Engine A stays on the CPU path (PhysX's CPU pipeline).

A device run checks every `sync_every` steps (BatchRun's, default 16); the steps between bring
nothing to the host. There the storyboard's branch tests (an element skipped when no slot is in
its mask) run as masked work instead, which gives the same result; an element of one execution
makes one pass, one of more makes all its passes, and one past its executions in a tick is a
device flag. Its children are evaluated once over its running and stopping slots together
(disjoint, each step masked per slot), not once a branch: two would evaluate every level twice,
2^depth evaluations of an action under a storyboard with a StopTrigger (243's review found the
cost; 64 of the lane-change test's action a tick). `test_lazy.py` runs test_storyboard's and
test_core's cases again with every run lazy on the CPU (`sync_every` given): all pass. An
element of k executions still makes its k + 1 passes on a lazy tick, each over its children,
so nested repeating elements cost (k + 1)^depth evaluations a lazy tick (all of one execution,
the common case, cost one each). The actuation's check (finite, brakes not negative) is a device flag too; the
shapes are still checked on the host each step, which costs nothing. Both flags are raised at
the next check, naming the steps since the last ("sync_every=1 names the slot"). A condition's
history drops its unused entries at checks only. Measured with torch's sync debug mode
(`test_device.py`, `check_resident.py --sync-count`, 2026-11-22):

| configuration | host syncs a step between checks |
|---|---|
| 094 P2's: an ego alone, a time-up exit, the VESC on torch (`test_device.NoHostSync`) | 0 (asserted: the debug mode raises) |
| engine B through ScensimEnv, the same, 4 cars, 269 steps | 0 of ours; 1 of Isaac Lab's (DirectRLEnv's `reset_buf.nonzero()`, which a task may override with a masked reset) |
| cs2 (a default lead, a braking storyboard) | 2.5: SSv2's running distance, its planner looped until every vehicle has reached its target (asked every 8th iteration) |

An action that starts on the host (a lane change, a route goal in a story) costs a sync each
time a lazy tick asks whether a slot starts it, twice a tick (from its event's start and its
own evaluation), until a check finds it settled: in every slot its event complete (an event
leaves COMPLETE only by a reset), or an element above it complete with nothing above that
executing more than once, or the slot's outcome decided. Not the action's own COMPLETE:
Event::start restarts its actions (243; `test_lazy`'s event of two lane changes, the second
after a check, starts both on the lazy run as on the eager). Then none (`test_device`'s story lane change: 2 a tick
before, 0 after). Still synced as before: a lane change's curve, its end and its route, a route
goal's route (all on the host), and a partial reset (its indices).

A gap of the port, found here and closed by issue 190: SSv2's ManeuverGroup::start
restarts its maneuvers (startTransition) on each of the group's executions, before it runs
them. The port now does the same (`Storyboard._start`), so a maneuver's transitions and
execution count follow SSv2's; its events are not restarted either way, so the vehicles
run the same.

At 4 cars the resident path is no faster than the CPU path (184 against 65 ms a step, the GPU
contended): every masked step is a kernel launch. Its case is a large N, which P2 measures.

## 10. Episode starts from sample records (094 P2)

`ScensimEnvCfg.start_pool` gives every training episode a sample record of its own: a pool
(`start_pool.StartPool`) that the scenario's own Sampler fills on the host, a chunk at a time
(chunk k drawn with the seed `SeedSequence([pool_seed, k])` gives, in the background when it
runs low; the starts log's header names this `pool_seeding` 2, and version 1, the seed
pool_seed + k of every run before [issue 213](../issues/213-adjacent-start-pool-seeds-share-chunks.md),
is still drawn for an old run's records), each record compiled to its
Init (the ego's pose and speed). Each reset takes the next unused records, writes their Init
into the reset slots, and logs (slot, episode, record id, row, chunk), so any training episode
replays on seats from its record unchanged. A record is never reused: a dry pool makes the
reset wait for the refill, and counts it (`stalls`, `stall_s`).

A record also sets its slot's storyboard (094 P4). The storyboard's compile tracks every
parameter it reads: a value a condition or an action keeps (a SpeedAction's `-$decel`, a
trigger's time or distance) or a position it resolves (a ReachPositionCondition at a lane's
`$onset_s`) is live, its tensor kept as compiled and its recompute registered; a reset
recomputes those for the reset slots' records and writes them in place
(`Storyboard.rebind`), compiling nothing again. A read compiled into the structure (a lane
name, an execution count, a ParameterCondition) is fixed, and a pool whose records set one is
refused by name (`StartPool.check_storyboard`). Measured on CS2: compiled with onsets 60 and
90 m, rebound to 110 and 45 m at other rates, each lead brakes at its new onset within its new
limit, and the run is bit for bit the one a compile of the new records makes. The pool's
cost counts on our side of 094's comparison: 241's harness times `StartPool.refill` and
`StartPool.take` as its `sample` stage (`--sample-hook`), on whatever thread they run, and
stock's is 0, as it draws on the device.

Measured on the MuSHR drift episode (2026-11-22; 64 envs, 300 steps, random actions,
contended GPU): 1000 records drawn and compiled in 0.093 s, 93 us a record; 251 taken, no stall.

A run-level draw rides on the distribution's world knobs: `start_pool["run_knobs"]`
("module:function" of the run's seed) gives the knobs every record of the run reads, and the
records log's first line names them. The drift run's default is stock's start: 20 points along
the track drawn once a run (`tasks.drift_start.reference_points`, knobs `ref_s_0` to
`ref_s_19`), then per episode one of them and stock's noise (`mushr_drift_dist.xosc`).
Uniform along the track per episode is the variant row (`mushr_drift_uniform_dist.xosc`,
`env.starts=uniform`, an argument of train_rl.py like the run's other project settings:
`env.project_dir=<dir>` (required: the MuSHR drift project, a user's, in
[2026-scensim-offroad](https://github.com/NEWSLabNTU/2026-scensim-offroad) (private) since
2026-12), `env.starts_log=<jsonl>`, `env.pool_seed=<n>`, `env.drift_component=<name>` for row
a).

Row (a) of 094 P2 drives the MuSHR through its VESC: roboracer_vesc (a user's component, in
NEWSLabNTU/2026-roboracer-twin (private) since 2026-12, #132) at MuSHR's values
(the MuSHR drift project's `component/mushr_vesc.yaml`, each value cited to MuSHR's
`racecar-uw-nano/vesc.yaml`, its sensorless VESC configuration and VESC firmware 3.67's speed
loop), the action mapped as MuSHR's driver maps it (ERPM = 3500 v, servo = 0.8 d + 0.5 within
[0.15, 0.85]), the driven wheels on the spec's `component_spin_drive` (an effort drive: the
VESC is the motor). Not MuSHR's, named: the torque constant (kt gear 1/60 N m/A, stock's
0.5 N m a wheel at the speed loop's 60 A; the motor's kV is not published), the driver's
0.93 m/s speed cap (not applied: the task asks 3 m/s, as stock's action), and stock's
randomize_gains (its DC motor's gain) replaced by the speed loop's kp and ki times U[1/3, 5/3]
per env. The env ages a command over its step's substeps, so a component reads each step's
as a new message and never times out a held one.

## 11. Road condition (092 K2.3's remainder; R1 built 2026-12-01)

**What SSv2 does with it.** Nothing to its own entities. The interpreter's `EnvironmentAction`
ends as it starts (`environment_action.cpp` 36-38) and its `start()` hands the `Environment`'s
`RoadCondition` to the simulator as an `UpdateEnvironmentRequest` (105-116: the friction scale,
the wetness, every property as a string; our fork, `managed-ego-unforked`). SSv2's default
vehicles and pedestrians are placed by pose and never read it. So a road condition changes only
what drives on physics: the ego, and any vehicle a pilot drives.

**What the world servers do with it.** CARLA (`scensim_carla_world`, `road_condition.rs`): every
vehicle's tire friction times `frictionScaleFactor` times asphalt's wet factor; zones refused.
Isaac (`scensim_isaac_world.surface_layer`, off-road-surfaces.md): after each physics substep
each ego wheel's friction and tyre stiffness for the next one, from the class under it (its
collider's SimReady label's default, a zone over the point, a named map's zones), the
condition's scale and wetness, standing water and, in a soil zone, the soil layer
(`surfaces.WheelSurfaces.update`, `peak_mu`).

**The batch's reference is Isaac.** Every Town01 scenario with a RoadCondition is an Isaac
project (13: isaac_soil and isaac_verge, since 2026-12 in 2026-scensim-offroad (private),
k9f_zones, road_physics), and engine A is aib's PhysX car,
the car the Isaac world server drives, with the same per-wheel hooks (`Vehicle.contacts`,
`wheel_states`, `set_wheel_friction`, `set_wheel_stiffness`). So the batch calls the Isaac world
server's own rule (`scensim_isaac_world.surfaces`, plain numpy, no Isaac in it): one rule, two
callers, as `scensim_batch.follow_trajectory` is SSv2's.

**R1, the condition per slot** (compile and storyboard, no physics):

- A `RoadCondition` in the Init or a Story's `EnvironmentAction` compiles per slot (its
  parameters per slot, as any value), checked by `surfaces.road_condition` against the slot's
  surface map: the world's own or the one `scensim.surface_map` names. Its problems are a
  CompileError, as the world server's are a refused run.
- The maps are the ones a seats run of the same project runs on (issue 300).
  `compile_scenario(..., project=)` resolves them as `scensim.zones.find_map` does:
  - The world's own map is `ground.<map>.surfaces`, else the map directory's `surfaces.yaml`.
    With neither, there is none (every wheel on the reference class), which is Town01's own
    case.
  - A named map is `ground.<map>.surface_maps.<name>`, else the map directory's
    `surfaces/<name>.yaml`.
  - The world server loads its own map at world start, so the batch's road is on it from
    step 0, whether or not the scenario sets a RoadCondition. The rules below then hold on it:
    an engine that does not apply the road refuses the run, and a soil zone in it is batch
    pending.
  - Without a project, the named maps are compile's `surface_maps` and there is no map of the
    world's own. A project and `surface_maps` together are refused as two writers.
- A zone-scoped surface knob (092 K9f-a, `scensim.zones`) runs per slot (issue 301). The
  checker takes a knob whose every testbench value is `{zones: ...}` or nothing as the batch's
  (`subset.ZONE_KNOB`).
  - Per slot, compile calls the seats run's own `zones.for_run` on the slot's knob values. The
    zone properties it gives go into the slot's Init `RoadCondition`.
  - When the source has no Init `RoadCondition`, they go into an added one (scale 1, dry), as
    `zones.write` adds it to a seats copy.
  - `zones.for_run`'s refusals are a CompileError: a zone the map lacks, no map to hold
    zones, a class not in the table or on a soil zone, and a field the source sets too.
  - A seats copy, which already holds the properties, compiled with its project and the knob
    bound is therefore two writers. Compile the source instead.
- `BatchRun.road`: per slot the condition in force (`surfaces.RoadCondition`, the map with its
  zone overrides), the Init's before step 0, a Story's from the tick its action starts
  (`RoadConditionAction`, an Instant: it ends as it starts, as in SSv2). A condition is the whole
  road state: it replaces the last one, zones it does not name as the map has them.
- Refused by name, each "batch pending": a soil zone (`soil: grid | closed_form`) in the map in
  force and `scensim.ruts` (the soil layer: sinkage, resistance, ruts). TimeOfDay, Weather and
  Fog stay as they are (a slot camera); an Environment from a catalog is refused. An ego with no
  camera is the exception (scensim #53): for it the light (TimeOfDay and the illumination
  knob, `subset.CAMERA_INPUTS`) reaches no input, so `compile_scenario(..., camera=False)` plays
  those bindings back by name (`verdict.played_back`, "the ego has no camera") instead of
  needing a slot camera. The batch search's point mass (`scensim search run --on batch`,
  `scensim_batch.search_exec`) passes it and names them in `run.json`, as does the seats
  walker's compile (`scensim.behaviour.seats`), which drives no ego. Any other
  ego is checked as before.
- Built (`scensim_batch.road`, `compile.road_condition`, `storyboard.RoadConditionAction`,
  `BatchRun.road`). A Story's condition is checked against the slot's map in force at the Init
  (a later `scensim.surface_map` after driving on soil is refused on seats anyway). Until R2, a
  backend whose wheels do not take the condition (`applies_road`) refuses a scenario that sets
  one, by name; TruthPlayback, which has no physics, carries it. The checker
  (`subset.EXECUTOR_PENDING`) keeps RoadCondition pending until R2. `scensim_batch` depends on
  `scensim_isaac_world` for the rule (package.xml), whose import loads no Isaac module
  (`test_road_condition`).

**R2, engine A's wheels.** After each substep, per car and wheel, as `SurfaceLayer.update` does:
the contact point in the map frame (the car's frame less its slot's origin), the class there
(`SurfaceMap.at`), `WheelSurfaces.update` for the friction and stiffness, written with the car's
own setters. The one input the batch does not have is the label: the batch drives on a plane,
not on SimReady's labelled meshes. A label raster exported once from the Isaac world (the
`ground_labels` export beside `map_export`: the label under a downward ray every 0.25 m over the
map's extent, the world USD's sha256 in it, refused when the world in use differs) gives
`SurfaceMap.at` the label seats' wheel would have found. A slot with no map or a map whose
classes do not depend on the label needs no raster.

*R2's CPU part, built 2026-12-09* (engine A first, the user's ruling of 2026-12-09):
`scensim_batch.road_wheels.SlotWheels`, one seats `SurfaceLayer` per slot (its origin the
slot's, negated), the slot's condition and map in force read at every update, the slot's
reset its wheels' reset; every collider reads unlabelled until the raster. Its `place`, before
each substep, is the layer's: the car's anti-roll bars (roadmap 066 R5, `roll_bars`), which
seats' Isaac car has on every world and PhysX's vehicle lacks, each bar's force on the body
(`apply_force`) and each wheel's friction scaled by its load with the bar (243's review of
#266; the user's ruling, 2026-12-09: the batch takes them from the same layer). So engine A
runs `place` and `update` on every run, a road condition or not; without them its agreement
with seats holds only below the limit, where the load transfer is small (K2.4's rows).
`test_road_wheels.py` runs a stub car through it and through a seats layer at the map point:
the same friction and stiffness at every step, a reset and a wheel in the air included.

*R2's wiring and raster, built 2026-12-10* (issue 265). `core.BatchRun` hands every slot's road
to a backend that takes it (`use_road`), the default road in a slot with no condition
(`core.road_for_wheels`). Engine A (`PhysxVehicleBackend`) then runs `SlotWheels` as the Isaac
world server runs its layer: `place` after every car's actuation, `update` after every car's
sample (at its forward speed), `reset` with a slot's reset. The bars' forces go through PhysX's
`apply_force_at_pos`. Engine A declares `applies_road`. `test_engine_a_road.py` checks the order
over stub cars.

The raster is `scensim_batch.ground_labels`, an npz with a 0.25 m grid over the map export's
centre points and 5 m of margin, in the map frame. Each cell's ray starts 1 m above the nearest
centre point's height and runs 3 m down. Its first hit's SimReady Q-code gives the label, and
no hit or no ground Q-code means unlabelled. This is a wheel's view: its suspension ray starts
at the wheel and never sees a roof or a tree (the user's ruling, 2026-12-10). The file names the
world `<map dir>/isaac/world.yaml` gives and that file's sha256, and the env refuses another
world. The hash covers that file, not the layers it brings in. A project names the raster under
`ground.<map>.labels` (checked, never linked: the world server does not read it), and the env
takes it as `ground_labels` with `map_dir`. `SlotWheels(labels=...)` puts each wheel on a
stand-in collider carrying its cell's label, so the layer reads it as seats' wheel reads its
collider's. `test_ground_labels.py` checks the file, the grid, the rays and a wheel on Terrain
against a seats wheel on a Terrain collider.

What runs only on Isaac (issue 265, GPU1): the export on Town01, the town01_wet smoke (each
wheel's written friction read back) and the seats agreement on town01_wet, with cornering or
braking so that the bars carry load.

**R3, engine B.** Its tyre is Coulomb (section 5): each wheel's friction the same target
(`peak_mu`) through its contact material, no stiffness and no past-the-peak fall, a named
difference from A.

**R4, the soil layer** (parked, 133, 2026-12-01; the estimate for that decision):

- *Code.* The model is there and plain: `scensim_isaac_world.soil` (615 lines, numpy: the SCM
  grid and the closed-form Wong-Reece wheel) and `soil_warp` (133, the grid's sweep as a CPU warp
  kernel). What the batch adds is the surface layer's soil half per slot: a grid per slot and
  zone (sparse 16 x 16 blocks, made where a wheel first stands), per wheel and substep the
  traction limit into the friction, the resistance and the sidewall pressure as a force on the
  body at the contact (engine A: a force per car, as `apply_force_at_pos`), and the plate under
  each ego wheel at its rut (`SurfaceLayer.place`). About 300-500 lines and their tests. Ruts in
  other vehicles' collision (`soil_tiles`, 491 lines, a re-cooked mesh per tile) are not needed:
  the batch's other vehicles are SSv2's, placed by pose; rut sets (`scensim.ruts`) are a load of
  the same grid.
- *Device path.* Engine A is CPU physics (section 5), so the soil runs beside it on the CPU per
  car and substep, at the seats' cost per wheel (the warp sweep is a few microseconds; to be
  measured with N). Engine B on the GPU would need the grid on the device (a warp GPU kernel and
  per-slot sparse blocks there): a separate item; B refuses a soil zone until then.
- *Seats plan.* `town01_mud` (one zone) on Isaac with K2.4's scripted ego (replay_pilot), so the
  batch replays the same commands: every wheel's sinkage, friction and resistance read back on
  both, and the trajectory, section 8's way; then `town01_soil` (a rut set) and
  `town01_mixed_ground`. Three seats runs on the GPU.

**What it unblocks** (092's porting priority, Town01): R1 + R2 with the raster, the three without
a soil zone, `town01_wet` (no map), `town01_zones` (zones and standing water) and `town01_verge`
(label defaults); R4 the other seven (`town01_mud`, `_mud_curve`, `_snow`, `_soil`,
`_mixed_ground`, road_physics' `after_rain` and `mud_and_gravel`). The agreement check is
section 8's on Isaac: a seats run of `town01_wet` against the batch on engine A, every wheel's
friction read back on both.

**Tests first** (`test_road_condition.py`, CPU): town01_wet compiles with its condition per slot;
a soil map is refused by name; the Story's condition takes effect on its action's tick; a
wheel's friction is the Isaac layer's for the same ground, condition and speed.

## 12. isBlind (092; built 2026-12-01)

The interpreter sets a vehicle's behaviour parameter `see_around = not isBlind`
(`simulator_core.hpp` 369, `applyAssignControllerAction`). With it off, FollowLane skips every
check that reads another entity (right of way, the front entity, traffic-light and stop lines:
`follow_lane_action.cpp` 101-140), and FollowFrontEntity, Yield and every StopAt* fail their
preconditions (`follow_front_entity_action.cpp` 89, `yield_action.cpp` 96,
`stop_at_crossing_entity_action.cpp` 95, `stop_at_stop_line_action.cpp` 94,
`stop_at_traffic_light_action.cpp` 97); MoveBackward has no such check. The batch's vehicles
already carry the mask (`npc.DefaultVehicles.see_around`: FollowFrontEntity's hand-off and the
reverse path's Yield step use it), so isBlind is compile's: a vehicle whose controller sets only
`isBlind` is SSv2's default vehicle (compile's `DEFAULT_PROPERTIES`; until now any property made
it "not compiled yet"), `isBlind` per slot (a parameter works) into `see_around`. The checker no
longer lists isBlind as executor pending.

What it unblocks: `town01_rear_contact` (basic and isaac), `town01_truck_pass` (its
`scensim.box_exempt` is a seats drawing note), and `town01_motorbike_body` with its per-sample
model3d. SSv2's out-of-range job, found reading these scenarios, is issue 220.

`test_blind.py` (red before): rear_contact compiles with npc_rear blind; blind, npc_rear holds
8 m/s onto the held ego until its CollisionCondition (seeing, it would stop behind it).

## 13. Entities that come and go, parameters set mid-run, test commands (092; design 2026-12-01)

The demo incidents (i1-i8) and the tour are refused by four constructs together:
AddEntityAction, DeleteEntityAction, ParameterAction and a CustomCommandAction other than exit
(092's refusal table, main d6f61d7a). No one of them unblocks a scenario alone. This section is
what SSv2 does for each (scenario_simulator_v2 bacd9865) and how the batch takes it. Nothing here
is built yet.

**CustomCommandAction `test(...)`.** `makeCustomCommand` (`custom_command_action.cpp` 342-381)
looks up a function-call type such as `test(i1, brake, i1_lead)` by its name in a fixed table
(365-368). An unknown name, or a type that is not a call, is fork-exec'd as a process (380). The
incidents' `test(...)` is `TestCommand` (312-326). It only logs "test" and its parameters at INFO,
and like every CustomCommand it ends at once (`accomplished` and `endsImmediately` true,
`custom_command_action.hpp` 187-189). In the batch it is an `Instant`. The batch also records
(slot, tick, parameters) in the run's event log, because the incident judge reads those lines from
SSv2's log. The checker's `COMMANDS` (`subset.py` 150-155) gains `test` (BATCH). Any other name
stays SEATS and is refused by name, including names in SSv2's table such as `printParameter`:
the batch never runs a command or a process (133, 2026-12-01). Built 2026-12-01.

**ParameterAction.** Only `SetAction` occurs (137 across the refused scenarios; integer values
1 and 2). `ParameterAction` dispatches to `ParameterSetAction` or `ParameterModifyAction`
(`parameter_action.cpp` 23-29) and ends at once (34). `ParameterSetAction::start` writes the
value at once, cast to the declared type with `boost::lexical_cast`
(`parameter_set_action.cpp` 37-61). A `ParameterCondition` evaluated later in the same tick's
storyboard traversal therefore sees the new value (`parameter_condition.cpp` 71-78, with
`compare` at 35 by declared type).

Until now the batch folded a ParameterCondition at compile ("fixed for the slot"). The change:
- a parameter that a story SetAction targets becomes a per-slot int64 tensor;
- the SetAction writes it for the slots in its mask;
- the condition reads it each evaluation.

Parameters no story action targets stay folded, so every scenario that compiles today compiles to
the same thing. Parity needs the batch's traversal order to be SSv2's, which K2.4 already holds:
a set at story position k is seen by conditions after k in the same tick and by those before k on
the next tick.

Built 2026-12-01 (`storyboard.ParameterSet`, `Storyboard.params`), integers only (133): the
137 uses are all integers, so another declared type, a value that is not an integer, and a
ModifyAction are refused by name rather than half-supporting `lexical_cast`. A set parameter's
starting value is compiled in, so a start pool does not draw it per episode, and a slot's reset
restores it. `test_parameter_action.py` checks the same-frame and next-frame reads against that
order (red before).

**AddEntityAction.** `AddEntityAction::operator()` (`add_entity_action.cpp` 48-183):
- the entity must not already be added (`is_added`, 174-180; a second add is a SemanticError,
  i.e. an error);
- it spawns at the Position (World, RelativeWorld, RelativeObject or Lane, 68-92), teleports
  there (94), assigns the ObjectController (95) and, for a vehicle, arms the Performance
  assertion (96-100). That assertion is issue 220's out-of-range job, held for its seats check;
- a pedestrian gets no assertion (141-142), and a misc object gets no controller (171).

An Init TeleportAction on an entity not yet added goes through the same path
(`teleport_action.cpp` 55-56, "TIER IV extension"). So an entity the scenario declares but
neither the Init nor an Add has placed is absent: it is not in the entity manager.

What an absent entity reads as:
- `getEntityPointer` is null, so every relative pose is NaN (`simulator_core.hpp` 123-161). A
  ReachPositionCondition on it is false, and so is a RelativeDistanceCondition (the latter also
  checks `isAdded`, `relative_distance_condition.cpp` 324);
- a CollisionCondition naming it is false: its Entity branch needs `isAdded`
  (`collision_condition.cpp` 57-62), and `API::checkCollision` needs both entities to exist
  (`api.cpp` 427-437);
- a SpeedCondition on it is NaN, so false (`speed_condition.cpp` 48-56).

In the incidents and the tour, the only conditions on an NPC are ReachPosition and Collision
(checked per file), so every condition on an absent NPC is false.

**DeleteEntityAction.** `applyDeleteEntityAction` is `API::despawn` (`delete_entity_action.cpp`
22-25, `simulator_core.hpp` 510-513). That calls `EntityManager::despawnEntity`, which erases the
entity if it exists and returns false otherwise (`entity_manager.cpp` 378-381, `api.cpp`
405-417); the action ignores the result. Three consequences, which the batch copies:
- deleting an entity that was already deleted, or never added, is a no-op. The incidents do this:
  the watchdog and the end event each delete the same NPC;
- `is_added` is never reset, so a later AddEntityAction on the same entity is the "already been
  added" SemanticError, an error;
- a deleted entity's `isAdded` stays true, so a condition that checks only `isAdded` goes on to
  call `getEntity`, which throws "does not exist" (`entity_manager.cpp` 292-298). A
  SpeedCondition on a deleted entity (`speed_condition.cpp` 52) is therefore an error, not a
  false. A PrivateAction started on a deleted entity, or on one never added, also reaches
  `getEntity` and errors. The NaN readers above (ReachPosition, Collision, RelativeDistance)
  stay false.

**In the batch.**
- A per-slot presence mask `present` [N, E] and an `added` mask [N, E] (the sticky `is_added`).
- An entity that the Init places is present from tick 0, as today. One that only an Add places
  starts absent.
- An absent entity is not stepped. It does not enter the front-entity search, the collision
  pairs, the truth export (its frames are NaN, as `poses` already allows) or the policy's
  observation.
- Add, per slot in its mask:
  - an error where `added` is set;
  - otherwise it sets both masks, teleports to the position (the Init's teleport path; World
    and Lane positions, which the incidents and the tour use, and the two Relative forms refused
    until used), assigns the controller (compile already builds the entity's controller), and,
    once issue 220 lands, arms the out-of-range job.
- Delete clears `present`. Its no-op and its error cases are as SSv2's.
- Device-resident (section 9): the masks are tensors; the only host read is the error check,
  folded into the existing outcome tensor.
- A slot ending as an error names SSv2's message (entity and cause), as issue 220's port does.

Built 2026-12-01: `BatchRun.present` and `BatchRun.added` [N, E], `storyboard.AddEntity` and
`DeleteEntity`, `Storyboard.fail` (the error, its message written at the next eager tick).
An added entity's add position is compiled in as its reset pose, where its route is planned, so
two adds of one entity at different positions are refused by name, as is a Relative position.
The conditions whose absent reading is ported are SpeedCondition, ReachPositionCondition,
CollisionCondition and RelativeDistanceCondition (not lane coordinates); any other condition or
relative reference on an entity that can be absent is refused by name. A PrivateAction still
running when its entity is deleted is not ported (it is not checked). `test_add_delete_entity.py`
holds SSv2's cases (red before).

**Sizes**, estimated in code plus tests:

| piece | code | tests | risk |
|---|---|---|---|
| `test(...)` as an Instant, event-logged | ~15 lines | ~20 | none |
| ParameterAction SetAction, ParameterCondition at run time | ~100 | ~80 | traversal order (held by K2.4) |
| AddEntityAction, the presence masks through core, the planner, collisions, the truth export and the observation | ~250 | ~150 | widest: every per-entity loop must honour `present` |
| DeleteEntityAction | ~60 | ~60 | small once Add's masks exist |

**What each subset unblocks** (as read). Each scenario's other blockers are as the refusal table
has them: AcquirePositionAction on an NPC is executor pending, TrafficSignalStateAction is
nominal and not built, and the entity-frame freespace distance is built on job-092-freespace and
not landed yet.

| subset | scenarios it unblocks | still needed |
|---|---|---|
| test + Parameter | i3 (no Add/Delete) | TrafficSignalStateAction |
| test + Parameter | town01_simulator_autopilot | AcquirePosition in Init on an NPC, and npc_autopilot's simulator autopilot (CARLA's Traffic Manager), which is not SSv2's default vehicle (checked 2026-12-01: Parameter was not its only refusal, as first read) |
| all four | i6 (both copies) | the ride's lane-change route in `lanelet_distance` (its seats check, below, 2026-12-02: none was known until then) |
| all four | i2 | pedestrian and misc-object default behaviours with FollowTrajectory (to confirm at compile) |
| all four | i1 | AcquirePosition on an NPC, freespace (branch) |
| all four | i4, i5, i7 | AcquirePosition on an NPC |
| all four | i8 | AcquirePosition on an NPC, TrafficSignalStateAction |
| all four | tour | AcquirePosition on an NPC, TrafficSignalStateAction, AssignRouteAction (unchecked), freespace |
| Add + Delete | k9f goal_stop | its compile (unchecked) |
| Add + Delete | isaac_soil mud_right and mud_stop | soil (R4) |

**Order and checks.**
1. `test(...)` and ParameterAction, then Add and Delete; one rule per commit.
2. Each lands after a red test whose expectation is SSv2's arithmetic or control flow written out
   independently (the cases above: a set seen later in the same tick, a double delete, add after
   delete, a SpeedCondition on a deleted entity).
3. Then a seats check of i6, which needs nothing else, predicted first: every element's trigger
   tick and the cyclist's poses against seats, with the ego from truth.
4. The incidents behind AcquirePosition wait for that port.

**The i6 seats check, scored (2026-12-02).** The run is 118's, on scensim main 37faabd3 with
CARLA 0.9.16, and it passed. The predictions, written before the run, were scored as written
against the batch's replay with the ego from truth.

The batch ends in an error one step after the ride starts: "i6_cyclist: the lanelet route 39718
-> 29044 needs a lane change (SSv2's longitudinalDistance across one is not ported)". That is
the ride's second vertex. On seats SSv2 rode that leg. At the next vertex its cyclist's pose
jumped 231 m (step 822), and CARLA measured the cyclist at rest from then on. The ride never
completed, and the ego reached its goal.

| prediction | score |
|---|---|
| I1 outcome | failed: batch error, seats passed |
| I2 runningState transitions | failed as written: every transition both sides have is at offset 0 (i6_start complete and i6_ride running, same step); goal_reached never comes in the batch |
| I3 i6_ride's completeState | untested: no completion on either side, so issue 226's change touches none of the six |
| I4 presence | held for the start (present from the add's step on both), untested for the end (no delete on either side); the batch's observation shows the cyclist a step after `present`, taken before that step's tick |
| I5 the cyclist's pose | held on the one frame both have (3.6e-5 m), untested after it |
| I6 the ego | by construction (0 m) |

So i6 needs the lane-change route in `lanelet_distance`. SSv2's teleport at the leg switch needs
an explanation before a port is scored against it. Without one, a port that matches SSv2 would
match the teleport. The records and probes are with 139's run notes.

**The i6 rerun on the fixed SSv2 pin, scored (2026-12-02).** Issue 231 explained the teleport,
and the SSv2 fork fix is in scensim main b544a870. 118 reran i6 on that commit (CARLA 0.9.16),
and it passed. The predictions (J1-J9) were written before the run and scored as written. Issue
230 is not in b544a870, so J7-J9 (the full batch replay) were withdrawn under the predictions'
own rule.

| prediction | score |
|---|---|
| J1 no jump at 29044's end, every SSv2 step at most 0.38 m | held: max 0.375 m; at the leg's end the pose is 0.0002 m off the line, and the ride reaches its last vertex |
| J2 i6_ride completes 329-360 steps after it starts; its end follows | failed as written on the count: 363 steps, because braking took 3.0 s against the 1.5 s allowed; i6_ride_done, i6_end and the delete come at the same step, and the gap trace ends one frame before it (held) |
| J3 the cyclist's yaw within 0.01 rad | held (1e-4 rad) |
| J4 passed, no contact | held |
| J5 the batch errors one step after the ride starts, on the lane-change route | held (the same NotPorted) |
| J6 every transition both sides have is at offset 0 | held |
| J7-J9 the batch's full replay | withdrawn: issue 230 is not in the commit |

So on seats the fork fix makes i6 the incident it is named for: the cyclist rides both legs on
its line and stops at the last vertex, and the scenario's end runs. The batch's side waits for
issue 230.

The lane-change refusal was a false one (issue 230, fixed 2026-12-02). The vertex lies 2.5 mm
past 29044's end and matches 39718 backward. lanelet2 changes lanes only to `left()`/`right()`,
which Town01 has none of, so neither way has a route, and SSv2 takes the Euclidean distance.
`lanelet_distance` now routes as SSv2 does, with lane changes and lanelet_wrapper's arithmetic at
each one. The teleport is issue 231's.

**i6 with issue 230's fix: J7-J9, scored (2026-12-02).** The replay was agreement_run with the
ego from truth at main 98e2d00e, against the same seats run (09-17-27). The predictions were
fixed on the NAS before it. The lane-change refusal is gone. The batch still ends one step after
the ride starts, with a ControllerError whose remaining distance is NaN. The cyclist is added in
the step its ride starts, and FollowTrajectory reads its pose before the add has set it (the I4
note above). SSv2's AddEntityAction spawns and teleports at once.

| prediction | score |
|---|---|
| J7 no error, outcome passed, goal_reached at offset 0 | failed: error at 719 |
| J8 the cyclist within 5 cm and 0.01 rad of seats on every frame 719-1080 | failed as written: held on 719 (3.6e-5 m), the rest missing |
| J9 every transition at offset 0, and the batch has all of seats' | failed as written: all shared transitions at offset 0; the ride's completion, i6_end, the delete and goal_reached missing |

So i6's batch side next needs an entity added in a step to be visible to the private actions that
start in that step.

**i6 with issue 233's fix, scored (2026-12-02).** The replay was agreement_run with the ego from
truth at main c0fc7fba, against the same seats run (09-17-27). The predictions (R1-R4) were fixed
on the NAS before it. The ride now runs: on all 363 frames from the add (718) to the last before
the delete (1080), the cyclist matches seats to 1.1e-6 m and 7e-6 rad, through 29044's end and
the stop. The batch then ends in an error at 1081, the step whose evaluation completes the ride
and deletes the cyclist. The refusal of lane following after a trajectory ends (trajectories.py,
`ROUTE_NOT_PORTED`) fires in that step's update, before the evaluation. SSv2 evaluates first, so
it never has an update with the cyclist present and its trajectory done (issue 226's order puts
one update in that gap).

| prediction | score |
|---|---|
| R1 no error, outcome passed | failed: the refusal at 1081 |
| R2 the cyclist within 5 cm and 0.01 rad of seats on 718-1080 | held: 1.1e-6 m, 7e-6 rad, all 363 frames |
| R3 every transition at offset 0, none missing | failed as written: all shared at offset 0; the completion, i6_end, the delete and goal_reached missing |
| R4 present 718-1080, absent from 1081 | failed as written at the end: present 718-1080; still present at 1081, where the slot ended |

So the refusal needs SSv2's order: it applies only to an update after the evaluation that sees
the completion, and only to an entity still present there.

**i6 with issue 234's fix: the batch agrees with seats (2026-12-02).** The replay was
agreement_run with the ego from truth at main a59589c1, against the same seats run (09-17-27). The
predictions (Q1-Q5) were fixed on the NAS before it, and all five held. The batch runs i6 to the
end with no error, and its outcome is seats' (passed, agree). Every storyboard transition is at
offset 0 and none is missing: the add and the ride's start at 718; the ride's completion, i6_end
and the delete at 1081; goal_reached at 1305. The cyclist is within 1.1e-6 m and 7e-6 rad of seats
on all 363 frames (718-1080), with a largest step of 0.375 m. It is present from 718 through 1080
and absent from 1081. i6 needed issues 226 (completion stamping), 230 (lane-change routes), 231
(the SSv2 fork's lanelet transition), 233 (an added entity in its own tick) and 234 (the
lane-following refusal after the completing evaluation).

## 14. RelativeClearanceCondition (092 K2.3's remainder; built 2026-12-06)

The batch runs SSv2's RelativeClearanceCondition (openscenario_interpreter
`relative_clearance_condition.cpp`) on the world adapter's lane graph. It runs per slot on the
host, like the lane change. Plan, reviewed by 133, and status:
[092-k23/relative-clearance.md](../roadmap/092-k23/relative-clearance.md).

- **The graph.** `LaneletWorld.route_lc` is lanelet2's shortest path at routing cost 0 with lane
  changes. That is `RoutingCostDistance(10.)` of lanelet2's `defaultRoutingCosts`: a following
  step costs the mean of both lanelets' `approximatedLength2d` (the export's `routing_length`),
  and a change to `left`/`right` costs 10 m. `lane_changes` is SSv2's `countLaneChanges`.
  `longitudinal_distance` is lanelet_wrapper's one-way distance, with FollowTrajectory's
  lane-change s (`follow_trajectory._lane_change_s`, issue 230). `relative_s` takes the
  shorter of forward and backward, signed, NaN when neither. On hand-built maps, `route_lc`
  equals lanelet2's own router on every lanelet pair, a 10 m tie included (`test_lane_graph`).
- **The rule** (`storyboard.clearance_blocks`), per triggering entity and target. A target
  blocks only when both checks hold:
  - Lateral: with no `RelativeLaneRange`, every lane counts. Otherwise the lane changes along
    the route, left minus right, must fall in a range. A target with no route forward is out
    of every range.
  - Longitudinal: the relative s must be within `distanceForward` ahead or
    `distanceBackward` behind. With `freeSpace`, the s first loses the boxes' front and rear
    edge distances.
  - Both are negated when the trigger faces against its lane.
  - With no `EntityRef`, the targets are every entity but the triggering ones. An entity not
    present, no lanelet pose, or no route either way (NaN) is clear.
  - `oppositeLanes` is read and ignored, as SSv2 does.
  - The batch rule equals a scalar transcription of the C++ (`test/ssv2_ref.py`) on 600 random
    pairs and on each quirk by name (`test_relative_clearance`).
- **Refused by name:**
  - a world adapter without the lane graph;
  - a map with `road_shoulder` lanelets. The export's graph is lanelet2 Germany/Vehicle; SSv2
    routes on VEHICLE_WITH_ROAD_SHOULDER. The two agree on maps without shoulders, Town01
    among them.
- **Limits:**
  - Town01 has no lane-change neighbours, so a seats acceptance on Town01 never exercises the
    lateral count with real lane changes. Only the hand-built graphs check it, against
    lanelet2. A seats row on a town with adjacent lanes needs Epic CARLA and a town change,
    and runs only with 133's go.
  - FollowTrajectory's `lanelet_distance` routes on `route_lc` too since #188
    (`follow_trajectory.lanelet_route`): one router, lanelet2's costs. On Town01, 0.87 % of
    lanelet pairs route differently on centre-line costs; no seats row changed. A polyline
    world, which has no `routing_length`, still routes on its centre lines.

## 15. Default vehicles keep a planned route (092 K2.3, AssignRouteAction part A; built 2026-12-06)

Until now a default vehicle always drove the default followers. `npc._extend_routes` rebuilt
its route from them every half route (150 m), so a route lanelet2 planned through a junction
could not be kept, and AcquirePositionAction ended such a slot as not ported. Now each vehicle
carries SSv2's RoutePlanner (`traffic_simulator` `route_planner.cpp`) as
`scensim_batch.route_planner`. Plan, reviewed by 133, and status:
[092-k23/route-planner.md](../roadmap/092-k23/route-planner.md) and
[092-k23/assign-route.md](../roadmap/092-k23/assign-route.md).

- **The planner.** `RouteState` is the waypoint queue and `route_`. `route_lanelets` is
  getRouteLanelets with updateRoute's rules:
  - it pops the front, with every waypoint on the same lanelet, once the vehicle is at or past
    it;
  - it plans to the front with `lane_path` (no lane changes) when there is no route or the
    vehicle has left it;
  - it keeps `route_` otherwise, even after a pop or a new setWaypoints;
  - it returns the route, then its last lanelet's default followers, or the defaults.
- **The lookahead.** SSv2 asks the planner every frame; the batch asks only when it builds a
  route (reset, a re-plan, a lane change's end, an action's start). `lookahead` asks lanelet
  by lanelet, at each one's entry and at its last frame: the planner's state can change only
  there. It returns the lanelets driven and the state on entering each, so a re-plan
  continues from the state on the lanelet the vehicle has reached. `test_route_planner` holds
  it to a per-frame transcription (`ssv2_ref.RoutePlannerRef`, asked every 0.25 m) on Town01:
  150 random waypoint sets and each quirk by name.
- **The vehicles.**
  - `DefaultVehicles.plans` holds each vehicle's plan (None: the defaults).
  - `assign` is setWaypoints from an action's start. It is a no-op off every lanelet. The
    route is rebuilt from the vehicle's pose only when its lanelets change.
  - `_rebuild` builds a re-plan's route along the plan, or as before where the plan is the
    defaults, so such runs stay bit-identical.
  - `route_ahead(k, d, horizon)` gives the route's lanelets from the vehicle's, out to
    `horizon` metres. 139's StopAtTrafficLight reads it.
  - A partial reset clears its slots' plans and takes their fresh chains.
- **AcquirePositionAction** (NpcRouteAction) queues its one waypoint, so the vehicle drives
  lanelet2's route through a junction (t1, t2 and i3 in `test_npc_acquire_*`, which were
  expected failures or refusals). `ROUTE_PLAN_NOT_PORTED` is gone.
- **Limits:**
  - A lane change's target lanelet is not on the plan. There the plan continues from its state
    when it was made: an approximation, rare with a route.
  - AssignRouteAction is part B, below.
  - The ego's route polyline: `LaneletWorld.route_through` (2026-12-10,
    [route-through.md](../roadmap/092-k23/route-through.md)). From the ego through each
    waypoint, the route runs on the centre lines of lanelet2's shortest path with lane changes
    (`lanelet_route`), crossing at a lane change where it is. Where a junction's lanelets
    overlap, the stops are matched jointly: the shortest whole route over every lanelet each
    stop matches (a dynamic programme over the legs, ranked by the distance driven). A
    slot keeps the chords when a stop is on no lanelet, there is no route, a leg goes
    backwards along one lanelet, or a lane change misses. The progress and the distance left
    change for a route through a junction or a bend; the distance to the goal and
    `goal_reached` do not.

**Part B: AssignRouteAction on default vehicles** (in the story and in Init).

- The action is NpcRouteAction over its waypoints. SSv2's assign_route_action.cpp starts
  setWaypoints on each actor (vehicle_entity.cpp 202-215).
- A WorldPosition waypoint is matched at 1.0 m with no box. When it matches nothing, the slot
  ends as an error with SSv2's "could not be approximated to the proper Lane".
- A LanePosition is taken as given (`storyboard.route_lanes`), so one in a junction keeps its
  lanelet.
- A Route needs 2 or more Waypoints. One from a catalog stays refused by name. A pedestrian, a
  misc object and a non-default entity are refused by name (SSv2 throws for the fork's
  entities; a pedestrian's route is not ported).
- The row moves from EXECUTOR_PENDING to IMPLEMENTED.
- `test_npc_assign_route`: two waypoints through i1's junction, in WorldPositions,
  LanePositions and Init, each against the per-frame reference.

## 16. Traffic signals and StopAtTrafficLight (092 K2.3; built 2026-12-06)

The batch runs RoadNetwork's TrafficSignals, TrafficSignalStateAction and
TrafficSignalControllerAction, and the default vehicle's StopAtTrafficLight, as SSv2 does at
scensim's pin. The plan, its SSv2 sources and its progress are in
`docs/roadmap/092-k23/traffic-signals.md`. The scalar port (`traffic_signals.py`) is the
reference, and every torch form is held to it on the CPU.

- **The map.** A v5 map export carries each traffic-light regulatory element: its lights, its
  stop line, its bulbs. A scenario with signals on an older export is refused, naming the
  export to make again. SSv2 finds a route's lights only through bulbs that name a light
  (`trafficLightIdsOnPath`), so a map without bulbs leaves every NPC driving through, red or
  not. The carla-town-autoware-maps dataset gives every map bulbs from v2026.12b.
- **The state per slot.** `BatchSignals` keeps one stop flag per light per slot, `stop` [N, L].
  The flag is SSv2's own rule (`isRequiredStopTrafficLightState`): the light holds red solidOn
  circle or yellow solidOn circle, an exact lookup, so arrows never count. Adding bulbs ORs the
  flag and clearing drops it, so set, add and clear stay exact. The flag is all an NPC reads.
  **A condition that reads a light's bulbs (TrafficSignalCondition,
  TrafficSignalControllerCondition) stays refused by name; porting one brings back bulb sets
  per light** (133, 2026-12-06).
- **The controllers.** Per controller and slot: its phase (-1 for SSv2's end()), the time it
  started, the referenced begin time. They keep SSv2's order and quirks: the `<=` advance, the
  frame with no phase at a cycle's end, a referenced controller starting strictly after its
  delay, the phase change clearing before it adds, and the int accumulator of cycle times
  (each partial sum truncated). BatchRun evaluates them every frame before the storyboard
  (ScenarioDefinition::evaluate), for live slots, and resets them with the slot before Init's
  actions. V2I and detected states are accepted and change nothing, as for SSv2's NPCs.
- **The actions.** Both are Instants, in the story and in Init. Ids, states, controller and
  phase names are compiled in; an unknown one, or one that differs between slots, is refused
  when the scenario compiles.
- **StopAtTrafficLight** (`npc.DefaultVehicles`, mode 3), in vehicle_entity_behavior.xml's
  order. FollowLane fails, with see_around, when the active stop line is within the horizon,
  `clamp(5 v, 20, 50)` m, after its front-entity test. FollowFrontEntity then runs if any front
  entity is on its trajectory. Otherwise StopAtTrafficLight runs:
  - its target is 0 once `d - (length / 2 + 1.0)` is below the stop distance, else the
    current speed, and the smaller of that and a SpeedAction's target;
  - BT.CPP resumes it alone while it finds the stop line, and it reads no front entity;
  - when it fails, the tree starts again at FollowLane in the same frame;
  - reversing, every one of them fails.
- **Sync-free steps.** A vehicle's stop lines along its route are found on the host only when
  its route is built (a new `Routes`: a re-plan, a lane change's end, a reset). Each is kept as
  (s, the light's column, the line's order), with a mask of the earlier lines of the same light.
  A step gathers the slot's stop flags. It keeps the crossings in `[s, s + horizon]` that no
  earlier line of their light has there, the scalar's first line per light, and takes the
  nearest. The crossings are on the batch route's own cubic, the curve `Routes.pose` drives.
- **Not ported.** The V2I predictions (no NPC reads them). A pedestrian's response to lights:
  SSv2's pedestrian tree has no StopAtTrafficLight. The ego's response: its pilot reads lights
  through its own stack.

## 17. The ego's pose from its sensors (issue 204; built 2026-12-07)

The batch's ego reads its pose through its own sensors, the counterpart of the seats' rule
(issue 202). The rule and its parts are in `scensim_batch.ego_pose`.

- **The receiver.** `scensim_batch.gnss.GnssModel` gives each slot a fix of its antenna
  (gnss_link) and the receiver's dual-antenna heading. It runs at the spec's 10 Hz, on the
  frames whose stamp is a multiple of 100 ms, with the bridges' defaults: 0.02 m horizontal and
  0.04 m vertical noise, 0.2 deg on the heading, no bias. The noise is a counter-based draw from
  (the slot's seed, the fix's index, the component). A replay draws the same noise, and a slot
  draws the same alone or in any batch. The mount comes from the vehicle's spec
  (`gnss.mount`).
- **The filter.** `scensim_batch.pose_filter.BatchPoseFilter` is the seats' pose filter (#202,
  with #218's timing) in torch, held to the scalar one frame by frame within 1e-12. Frame k
  folds in the velocity reports stamped up to k and the fixes and headings stamped before k.
  It gives no pose until it starts: from a fix with a heading within 0.2 s, or else from 2 m
  of motion above 1 m/s.
- **The rule.** `pose_source` is `sensors` by default. `truth_debug` (the batch's own state)
  is allowed only when the project's `testbench.yaml` says `purpose: debug`, and its runs are
  marked `pilot_truth_pose`. A part that reads the truth and has no sensed form yet is refused
  outside `purpose: debug`, naming its issue (`require_debug`), and its runs are marked:
  - the batch search's `aeb_ttc` senses the walker through the car's lidar by default (#225,
    `scensim_batch.lidar`: seats' ray-cast lidar against the entities' boxes, then seats'
    `lidar_gap`); `--walker-source truth_debug`, the walker's true box, is
    `aeb_ttc_truth_debug`. `--aeb-predict crossing` (scensim #354) is seats' `predict:
    crossing`: `CorridorGap(predict="crossing")` also casts 3 m beside the corridor and keeps
    each side's nearest hit (`lidar.side_edges`), `pointmass.CrossingBatch` tracks it over three
    steps in the map frame (on the truth, the walker's box), and an obstacle moving into the
    corridor before the ego reaches it counts at its gap. The outcome's `system.pilot.kind`
    names it, as `aeb_ttc (lidar, predict crossing)`;
  - the leadbrake task's lead terms (gap, closing speed, the lead's acceleration) come from the
    car's lidar and a lead tracker by default (#227, `LB.SensedLead`): #225's `CorridorGap`
    gives the gap, and `scensim_batch.tracker.LeadTracker`, an alpha-beta-gamma tracker (the
    steady-state Kalman filter of a constant-acceleration target, sigma_jerk 10 m/s^3,
    sigma_meas the lidar's range noise with a 0.01 m floor), gives the closing speed and the
    lead's acceleration (its gap acceleration plus the ego's own). It coasts 0.5 s through a
    missed hit; with no track the terms are the free road (the lidar's range, 0, 0), and each
    episode's frames with no track are in the evaluation's JSON with the tracker's settings.
    `lead_source truth_debug`, the lead's true state, is `lead_truth_debug`;
  - the drift task observes the car through its RealSense D435i by default (#226,
    `scensim_batch.vio`). WheeledLab's real drift car steered by onboard visual-inertial
    odometry (arXiv 2502.07380, section 4.1), so the VIO gives the position, roll/pitch/yaw
    and body velocity at the camera's rate (30 Hz), each sample held to the next, and the gyro
    gives the body angular rate at the IMU's rate (200 Hz). Both rates come from `mushr_nano`'s
    spec. The noise is stock's observation corruption, counter-based as the GNSS receiver's;
    WheeledLab states no VIO error, so there is no drift or latency. `state_source truth_debug`,
    the true state, is `ego_state_truth_debug`. The wiring is first run by the drift task's
    GPU smoke.
- **Where it applies.** The batch search's ego uses `--pose-source` (its rows carry `debug` and
  `pose_source`). With the lidar walker (the default, #225) its `aeb_ttc` brakes on the lidar's
  gap over its own speed and reads no pose, so `--pose-source` changes nothing in that pilot's
  decisions today: tutorial 9's search with `truth_debug` is the default one to the last digit
  (2026-12-08). `truth_debug` still marks the run (`pilot_truth_pose`). The leadbrake task observes the ego's y, yaw, speed and yaw rate through
  `LB.SensedEgo`; its terminations and rewards still read the truth, because they judge the
  episode. Each episode gets its own noise draw, and before the filter starts the task sees y 0
  and yaw 0, the lane's centre line where every episode starts.
- **Where it does not apply: agreement.** K2.4's and K10's agreement replays the seats ego as
  recorded (`TruthPlayback`). That is a replay, not a pilot, so the rule exempts it. It reads no
  sensor and no purpose, and it plays the recorded states exactly in an evaluation project as
  in a debug one. The batch's pose source therefore cannot move the agreement tolerances
  (`test_agreement_pose_source.py`, a guard over the comparison, the playback, the script and
  engine A's env, `env.py`). The seats side cannot move them either. #202
  moved only the simple pilot onto sensors, and none of the seats fixtures
  (`test/data/seats_*.json`) has a simple-pilot ego. Their egos are:
  - CARLA's BasicAgent: k219 and the two k23 fixtures. These egos are truth-fed: carla_basic
    drives on CARLA's true state, debug only and labelled (#229; its runs carry
    `pilot_truth_pose`). That decides whether the recorded run is evaluable, not
    agreement: the batch replays its states as recorded, whichever pilot made them;
  - `replay_pilot`'s open-loop commands: k24;
  - Autoware: town01_pedestrian, and the 225 and k220 fixtures from its run.
  The follow_to_goal fixture holds only the lead's pose (checked 2026-12-09).

## 18. FollowTrajectoryAction in torch (092 K2.3; built 2026-12-10)

The batch's FollowTrajectoryAction and default pedestrians have three engines, chosen per run
(`BatchRun(trajectories=...)`, `scensim_batch.trajectories.Trajectories`). All three give
SSv2's behaviour as the scalar port (`follow_trajectory.py`) does, and that port stays the
reference.

| engine | what it is | a step on the CPU, N = 2 / 16 / 64 / 256 |
|---|---|---|
| `scalar` (the default) | the scalar port per slot and actor, on the host | 8.5 / 39 / 174 / 573 ms |
| `torch` | `follow_trajectory_torch.Rows`, one row per slot and entity; a loop is left as soon as no row is in it, a host read each time | 22 / 29 / 54 / 151 ms |
| `torch_sync_free` | the same rows; no host read in a step: every loop runs to its bound, and an action starts on the device | 1.6 s (N = 2), 4.7 s (64), 15.7 s (256), lazy |

Measured 2026-12-10 on newslab-server243 (32 cores, shared), `ft_straight.xosc` (a default car
on a timed polyline and a pedestrian on an untimed one). `torch` is faster than `scalar` from
N = 16. The default is `scalar` at every N anyway: torch's vectorised atan2, sin and cos
differ from libm's in the last bit for about 2 % of arguments, so a default chosen by N would
make a slot's result depend on the batch it runs in. A run that wants `torch` asks for it.
`torch_sync_free` is for a device run, where a host read is a sync; the CPU numbers above say
nothing about it. On a GPU it does not pay either, at any N up to 4096:

| N | `torch`, lazy | `torch_sync_free`, lazy | ratio |
|---|---|---|---|
| 2 | 109 ms | 6.56 s | 60 |
| 16 | 106 ms | 6.63 s | 62 |
| 64 | 106 ms | 7.33 s | 69 |
| 256 | 140 ms | 6.50 s | 46 |
| 1024 | 111 ms | 6.46 s | 58 |
| 4096 | 109 ms | 6.56 s | 60 |

Measured 2026-12-15 on newslab-server139 (an RTX 5090 with no other user; the host shared, load
about 6), torch 2.11.0+cu128, `ft_straight.xosc`, the mean step of steps 17 to 32 (one window of
`sync_every` 16, its check included; the actions start in the steps before), one run each. `torch`
at N = 256 took 113 ms in a run before the change below, so its 140 ms is likely the shared host. Every
slot is alike, which favours `torch`: its loops end for all rows at once. Neither engine's step
grows with N: the cost is the launches, 1 603 661 ops a lazy step on `torch_sync_free` and 19 640
on `torch` here, whatever N is.

The first GPU run found `torch_sync_free` not free of syncs: 45 189 a lazy step, each a tensor
made on the device from a Python number or list (issue 283). They are gone, but for
`npc.running_distance`'s one, and its step is no faster than the launches allow (6.82 s before,
at N = 2).

- **How the scalar port's control flow becomes tensor work.** Every branch is computed for
  every row and selected with a mask. Each loop whose length depends on the data (SSv2's brake
  until immobile, its acceleration back to zero, and the recursion after a passed vertex) runs
  a fixed number of passes: the brake and acceleration bounds come from the scalar controller
  run from the row's top speed at either acceleration limit, doubled with a margin; the
  recursion bound from the vertices a step can pass (on `torch_sync_free`, from the vertices
  as the host had them at the slot's reset). A row still looping after its bound sets
  `Rows.overflow`, raised at the next check. The candidates of an acceleration search run side
  by side; SSv2's choice among them is not an order (its comparison is not transitive), so it
  is folded column by column in SSv2's order. Where several candidates would raise, the first
  one SSv2 evaluates names the error.
- **The loop bounds, and two ways not to shorten them** (measured 2026-12-11 on
  newslab-server243, k23_follow_trajectory on Town01, the CPU). A lazy step of
  `torch_sync_free` runs about 5.7 million ATen ops whatever N is (N = 2 and N = 64 alike), so
  its cost is the ops' own overhead, and on a GPU it would be one launch each. The ops are the
  bounded loops' passes: the recursion runs R = 5 passes, of which one has a pending row; in
  each, SSv2's search runs its brake loops (`predicted_stop`, `brake_until_immobility`) for
  S = 354 passes and its decay of the acceleration to zero for Z = 276, over 32 candidate
  lanes. At N = 2 the brake loops take about 65 % of the step, the decay 17 % and the lanelet
  distance 17 %. Of the 354 passes, `predicted_stop` has a row left in at most 28, and
  `brake_until_immobility` in none (its mask is the data's: skipping it would read the host).
  - *Bounds from the state at each check are not provably safe.* S comes from the scalar
    controller's worst brake from the top speed, `max_speed` (50 m/s by default) plus a step
    of acceleration. A bound from each row's speed at the check must add the window's
    acceleration and the controller's own look-ahead: the predicted speed keeps rising while
    its acceleration decays to zero, by up to A^2 / Jd (33 m/s with the default A = 10 and
    rates of 3). On k23 that top is 44 m/s and S is 330, about 7 % below 354. A tighter
    bound would need the acceleration to grow at most Jd * dt per step, and
    `clamp_acceleration`'s first branch (a predicted speed about to go negative) breaks that:
    it returns the jerk-limited acceleration to zero speed, capped at A, which can reach A in
    one step. Not built.
  - *The brake loops have no closed form equal to SSv2's.* Each brake step recomputes the
    acceleration from the rounded speeds (`(desired - current) / dt`), and 93 % of the steps
    follow the jerk-to-zero-speed law, which picks its step count by `round(sqrt(...))` from
    the current speed (of 212656 steps from 3000 sampled states, none was the exact jerk ramp
    and 7 % sat at -D). The sequence is a feedback of rounded values, not a profile a formula
    could sum, even in exact arithmetic. A formula would sum the traveled distance and time
    once where SSv2 rounds them at every step, and it could end a loop a step early or late
    where the speed or acceleration crosses the immobility tolerance. Since the search
    compares the candidates' times and distances, that could change the chosen acceleration
    for some rows, not only the last bit. So it would need a tolerance against SSv2, a
    decision for the user. It would remove the brake loops' share of the ops, about two
    thirds (about 3.7 of the 5.7 million per lazy step), and the decay's 17 % with a formula
    of the same kind. CUDA graphs and `torch.compile` cut the launches without changing the
    ops; they wait for GPU time to be measured.
- **Errors on a lazy step.** The row's error code and the numbers its message names are kept
  on the device; the slot ends on that step (`Storyboard.fail`), and the message is written at
  the next check, naming the step and the scenario time it happened at
  (`(at t=... s, step ...)`), not the step it was reported at.
- **Lanelets (092 K2.3 part b, built 2026-12-11).** On a world with lanelets (LaneletWorld) the
  torch engines take SSv2's distance along the lanelets (`distance_along_lanelet`) in torch,
  `lanelet_distance_torch.LaneletDistance`, bit for bit the scalar port's
  (`follow_trajectory.lanelet_distance`); `torch_sync_free` starts an action on the device there
  too, its legs from the same distance. Three parts:
  - *Route tables*, built once per map and kept with it: for every pair of lanelets, the sum of
    the route's steps (a follower's centre-line length, a lane change's mutual s) and of its
    lane changes' offsets, NaN where there is no route or a lane change matches nothing. One
    Dijkstra per source over `lanelet_route`'s costs, run to the end, pops what the scalar's
    search stopped at its target pops, in the same order, and a popped lanelet's predecessor
    never changes after; a target's sums are its predecessor's plus the last step, the scalar's
    additions in its order. Town01: 300 lanelets, two 300 x 300 tables (1.4 MB).
  - *The match* (`nearbyLaneletIds`, then `toLaneletPose`), per point: a 4 m grid's cell gives
    the lanelets that can be within 0.1 m of it (an exact superset); a polygon's distance uses
    only the edges near the cell, and its inside test the scalar's ray cast on those edges plus,
    for the edges wholly to the right of the cell, the parity of their endpoints above the point
    (an edge straddles a horizontal line iff one endpoint is above it), which is exact
    comparisons. Town01: at most 9 lanelets a cell, 40 edges and 2 parity breakpoints a
    lanelet. The spline's s is SSv2's polynomial solver over every curve of up to 5 lanelets
    (at most 173 a lanelet on Town01), op for op as `catmull.py` writes it, its inf and NaN
    included: a curve far along the normal can match when the normal is within rounding of an
    axis, so no curve is left out.
  - *The distance*: the longitudinal and lateral sums from the tables, less `from.s` plus
    `to.s` and the offsets, the Euclidean distance (`hypot3`) wherever the scalar port takes it.
  Python's `math.hypot`, which the polygon distance calls, is ported too (`py_hypot`,
  CPython 3.10's compensated sum). The offset and the last step take SSv2's own math (the
  user's ruling, 2026-12-11), in the scalar port and both engines alike: the offset is
  toLaneletPose's `sqrt` of the squared distance (`sqrt(dx * dx + dy * dy)`), the last step
  `std::hypot` of two, glibc's `hypot` (the scalar port's `follow_trajectory.hypot2` calls it
  through ctypes, the torch form `torch.hypot`). Python's `math.hypot` differs from either in
  the last bit for some arguments: 730 of 6677 Town01 lanelet poses changed their offset by at
  most 1.11e-16 m, and 5 of 20000 lanelet distances on the curved lane test world by at most
  1.8e-16 relative; k23's poses did not change. On the CPU, a torch call matches glibc's only
  with `ATEN_CPU_CAPABILITY=default` (as in part a; `torch.hypot` too), and `torch.pow(x, 3)`
  is `x * x * x`, so the cube takes a tensor exponent.
  In Isaac's Python (torch 2.11.0+cu128) the default-capability `cos`, `sin` and `acos` are
  1 ulp off glibc's for some arguments, so the Isaac lane runs these comparisons, and part a's,
  under the user's ruling of 2026-12-14 (issue 290, `subtest.ISAAC`): the ops within 1 ulp,
  the lanelet distance within 1e-12 and the trajectories within 1e-8, relative with a floor
  at 1; the outcomes, their steps and the NaN patterns exact. A seeded trajectory whose
  controller search flips to a neighbouring acceleration (case 30) is skipped by name until
  the user rules on the closed-form loops. The system lane stays bit for bit. CUDA is not
  covered: its tolerance is set when someone measures it on a GPU.
  Not ported, as in the scalar port: the alternative lanelet poses of a pose at a lanelet's end
  (CanonicalizedLaneletPose's), and the entity's bounding box in the match.

  A step on the CPU, k23_follow_trajectory on Town01 (a default car and a pedestrian, each on
  a FollowTrajectoryAction along the lanelets), the median of steps 60 to 160 (lazy: 60 to
  108, at N = 256 60 to 76), measured 2026-12-11 on newslab-server243 (shared, load about 20;
  N up to 64 with `torch.hypot` as the torch form's last step, N = 256 with `py_hypot`, the
  offset `py_hypot` throughout):

  | N | `scalar` | `torch`, the host's distance (`HostDistance`) | `torch` | `torch_sync_free`, lazy |
  |---|---|---|---|---|
  | 2 | 10.5 ms | 25.6 ms | 29.7 ms | 1.8 s |
  | 8 | 38.9 ms | 37.4 ms | 39.9 ms | 2.3 s |
  | 16 | 65.1 ms | 52.7 ms | 49.9 ms | 2.4 s |
  | 32 | 130 ms | 93.7 ms | 74.7 ms | 3.4 s |
  | 64 | 243 ms | 142 ms | 139 ms | 5.2 s |
  | 256 | 1.17 s | 450 ms | 428 ms | 16.9 s |

  The torch distance overtakes the host's from N = 16; `HostDistance` stays for a test's use.
  A held pedestrian's lanelet match is taken at its slot's reset, where its pose is set.
- **The distance.** The scalar port's Euclidean distance and norm are now libstdc++'s
  `std::hypot` of three (`follow_trajectory.hypot3`: the largest magnitude times the root of
  the scaled squares), which SSv2's `math::geometry::hypot` and `norm` call; Python's
  `math.hypot` rounded differently in the last bit. The k23 fixture's worst errors are the
  same to every digit; the tracker's last pose on Town01 moved by 2.4e-10 m.
- **Tests.** `test_follow_trajectory_torch`: the rows against the scalar port, bit for bit
  with torch on libm (`ATEN_CPU_CAPABILITY=default`, in a subprocess) over k23's car and
  walker, 100 seeded random polylines (timed and untimed, relative and absolute, open and
  closed, SSv2's errors with their messages) and Town01's lanelet distance; to 1e-9 on torch's
  own math. `test_follow_trajectory_executor` runs its k23 cases on all three engines.
  `test_no_host_reads` is `test_device.NoHostSync`'s CPU twin: in a subprocess it makes every
  host read of a tensor raise (an `if` on a tensor, `float`, `int`, `item`, `tolist`, `numpy`,
  `cpu`, `nonzero`, a mask as an index), and every tensor made from a host value (`torch.tensor`,
  `as_tensor`, a list as an index; issue 283), during the lazy steps of a `torch_sync_free` run of
  `ft_straight.xosc`. None reads the host but the default car's own planner
  (`npc.running_distance`, the 2.5 syncs a step above), which the guard lets through and
  counts. The lazy run equals the eager one bit for bit. The same guard runs 8 s of
  k23_follow_trajectory on Town01 (part b): nothing of the trajectories reads the host, the
  actions start on the device, and the lazy run equals the eager one; it lets through the
  default car's planner and the truth playback's component, a numpy one (host arrays each
  step, `core.BatchRun._sensors`). `test_lanelet_distance_torch`: the route tables against the
  scalar port's sums (Town01, and every pair of a curved three-lane world with lane changes),
  and, bit for bit on libm in a subprocess, the match and the distance on both worlds (a small
  draw in CI, 4000 points on Town01 in the gate). The subprocess tests of the guard, the large
  draw and part a's random polylines are gate-only (skipped on GitHub's lanes,
  pr-workflow-and-github-issues.md); the executor's torch cases and the small draw run in CI
  too.

## 19. A pedestrian's non-step SpeedAction (issue 299; built 2026-12-13)

A SpeedAction on a default pedestrian used to compile only as a step to an absolute speed.
Since issue 299, a linear change (and cubic or sinusoidal, which SSv2 turns into LINEAR) at a
rate or over a time compiles too. i2's form, in i2_ped_dart, the tour and k9f's goal_stop, is
linear at 1.5 m/s^2 to 1.5 m/s, in the same event as the pedestrian's FollowTrajectoryAction
and before it.

What SSv2 does (scenario_simulator_v2 at the fork's pin, f8f3a1a43):
- `SpeedAction::start` hands an AbsoluteTargetSpeed to the entity with `continuous = true`
  (openscenario_interpreter `syntax/speed_action.cpp` 118-148). The action ends when the speed
  equals the target, to epsilon (48-109).
- `EntityBase::requestSpeedChangeWithConstantAcceleration` (traffic_simulator
  `entity/entity_base.cpp` 219-268):
  - LINEAR sets the status acceleration to the rate (`setLinearAcceleration`), then takes the
    AUTO path.
  - AUTO, at a speed at most the target, sets the acceleration limit to the rate; at a speed at
    least the target, it sets the deceleration limit instead.
  - It then appends a LINEAR_ACCELERATION job. Appending inactivates the active job of that
    type, and that job's cleanup resets the constraints right after the set (`job_list.cpp`
    22-32).
- After each update the job checks the speed. Once the speed passes the target, it resets
  every constraint to the pedestrian's defaults: 1.0, 1.0, 1.0 and 1.0, with max_speed 50
  (`pedestrian_entity.cpp` 114-123). Until then the message's 10/3/10/3/50 hold.
- `requestSpeedChange(target, continuous)` (473-511) sets the target speed and keeps it. A
  change over a time of at most epsilon is a step (270-342).
- The pedestrian's FollowTrajectory reads the target speed and the constraints every tick
  (`follow_polyline_trajectory_action.cpp` 57-100, `pedestrian_entity.cpp` 296-300).

In the batch:
- **`ped_speed.PedestrianJobs`** holds, per slot and pedestrian, the constraints, the status
  acceleration a linear change set, the job and its target, and `read` (a non-step SpeedAction
  ran on that pedestrian since its reset).
- **`storyboard.PedestrianSpeedChange`** runs SSv2's start on them and ends on SSv2's rule.
- **Both trajectory engines:**
  - A pedestrian's FollowTrajectory starts with that pedestrian's constraints and status
    acceleration (the acceleration is then consumed).
  - Where `read`, it takes the constraints and target every tick.
  - After the update, the jobs reset the constraints once the speed passes the target.
  - A change during a running trajectory sets its status acceleration at once.
- **The torch rows' loop bounds.** On the host at the action's start, the action registers the
  constraint sets the rate can give (`Rows._bounds`), so lower limits after a reset stay inside
  the bounds.
- **Pedestrians with no non-step SpeedAction** take the code paths of before, and their runs are
  bit for bit the same: the full float traces of k23, issue 225's walker and issue 51's parked
  car, on both engines.

**What SSv2 does that may surprise.** A linear deceleration during a trajectory sets the status
acceleration to +rate while lowering the deceleration limit to the same rate. SSv2's controller
then finds its acceleration limits contradictory and throws. The batch ends the slot with the
same message, in the same update (test t5).

**A step during a running trajectory** (issue 315, built 2026-12-14). A step SpeedAction sets
the pedestrian's speed (setLinearVelocity) and its target speed (requestSpeedChange, continuous)
at once, as it does outside a trajectory, and the running trajectory reads both from the next
update. On an untimed trajectory the pedestrian walks on from the new speed toward the new
target. On a timed one SSv2's controller may then find the next vertex's time out of reach and
throw; the batch ends the slot with the same message, in the same update (tests t6 and t7, on
the three engines). Still refused by name: a RelativeTargetSpeed on a pedestrian, and a
non-step change over a distance (SSv2's own error).

**Tests** (`test_pedestrian_speed_action.py`). The reference is the scalar FollowTrajectory
stepped with SSv2's jobs, as transcribed above. Against it, within 1e-9 m, on the scalar,
torch and torch_sync_free engines:
- t1: i2's form, then a timed trajectory;
- t2: the same, untimed, including the braking on the reset limits;
- t3: the action's completion step;
- t4: an acceleration during the trajectory;
- t5: the deceleration error;
- t6: a step during an untimed trajectory (issue 315);
- t7: a step during a timed trajectory, SSv2's controller error (issue 315).
A step then a trajectory checks the harness itself. i2_ped_dart compiles. The tour compiles too.
With i6 alone on a time trigger (scratch), i6's cyclist completes its ride and is deleted in the
same evaluation, so it does not reach `ROUTE_NOT_PORTED`.

**A pedestrian outside its action, absent or finished (issue 307; 2026-12-13).** A pedestrian not
yet added, or deleted, has no behaviour in SSv2, so the batch does not check it: before issue 307
the tour's slot ended at step 0 on `p_west_ego`, whose add position is on lanelet 25678, before it
was added. A pedestrian whose trajectory ended on a lanelet (crosswalks included) ends its slot by
name, from the update after the evaluation that completes the action, as a vehicle with a target
speed does (`ROUTE_NOT_PORTED`); before, it held silently. Issue 308 (section 21) replaces that
error with SSv2's lane following. Tests: `test_pedestrian_presence.py`, on the three engines.

## 20. A continuous RelativeTargetSpeed (092 K2.3; issue #304, #67's port 2; built 2026-12-13)

A step SpeedAction to a continuous RelativeTargetSpeed with a delta runs on default vehicles
as SSv2 at f8f3a1a43 runs it (`storyboard.ContinuousRelativeSpeed`). It is the form of every
continuous RelativeTargetSpeed in this repository's scenarios (town01_truck_pass,
town01_motorbike_body).

- **Start.** `requestSpeedChange(relative, continuous)` appends the continuous relative
  LINEAR_VELOCITY job and leaves `target_speed_` as it is (entity_base.cpp 513-553). Then
  `setLinearVelocity` sets the speed to the reference's speed plus delta, the speed the
  storyboard reads on that tick (STEP, entity_base.cpp 344-447).
- **The job.** It is `BatchRun.velocity_job`'s kind 3, the one SpeedProfileAction's follow mode
  uses. Each POST_UPDATE it sets `target_speed_` from the reference's start-of-frame speed plus
  delta. So the target set in frame k is driven in frame k + 1.
- **The end.** The action completes on its start tick: `endsImmediately` is checked before the
  continuous target's lack of a regular ending (speed_action.cpp 48-109). The job runs on until
  a later SpeedAction on the vehicle appends its own LINEAR_VELOCITY job (job_list.cpp 22-32).
  A non-continuous relative target that is already reached appends none, and leaves the job
  running. SSv2 also ends the job when the reference is gone; a reference that may be absent
  is refused when the scenario compiles, as for every RelativeTargetSpeed.
- **Refused by name.** A linear shape (SSv2's AUTO acceleration job against a moving target)
  and a factor are refused as "batch executor pending".
- **Sync.** The kind 3 job's update reads `vjob == 3` on the host each step, as
  SpeedProfileAction's follow mode does, so a run with one is not sync-free.

## 21. A pedestrian's lane following (issue 308; built 2026-12-13)

A default pedestrian outside its FollowTrajectoryAction runs SSv2's FollowLane. Before issue 308
the batch ended the slot by name when such a pedestrian stood on a lanelet. The user ruled on
2026-12-13 to port it with SSv2's quirks and to keep town01_tour as written; `p_west_ego` and
`p_bottom` are added on a lanelet and start their walk 0.5 s later.

What SSv2 does (scenario_simulator_v2 at the fork's pin, f8f3a1a43; the lines are in
`ped_lane.py`'s docstring):
- **The route.** PedestrianEntity::onUpdate hands the behaviour the route planner's lanelets
  before every update. With no waypoints that is followingLanelets(lane, 100) on the
  vehicle-with-road-shoulder graph. The route requestFollowTrajectory sets is overwritten there,
  so it never reaches FollowLane.
- **The target speed.** The SpeedAction's target, else the lowest speed limit of the following
  lanelets within clamp(5 v, 20, 50) m, taken again every tick. A pedestrian with no target on a
  road heads for the road's limit (11.17 m/s on lanelet 10281); on a walkway, whose limit in
  Town01's export is 0, it stands.
- **The step.** getDynamicStates on the behaviour's constraints: the message's 10 / 3 / 10 / 3
  until issue 299's jobs reset them. The lanelet pose moves (v1 + v) / 2 dt along the route
  (alongLaneletPose, else clamped to the end of the road). The map pose is toMapPose: the
  spline's point at s with the offset, its yaw the tangent's plus the pedestrian's own relative
  yaw, so one facing against its lane still moves along it. The status time becomes
  current + dt.
- **No re-match.** The lanelet pose stays valid, so a lane-following pedestrian is never matched
  to the map again and never leaves its lanelet.
- **The end of its lanelets.** With one following lanelet and s at its length, it stops where it
  is and skips the jobs' POST_UPDATE.
- **Obstacle detection** is off by default (`pedestrian_ignore_see_around` "blind").
- **Off every lanelet** it holds (stopEntity), as before.

In the batch:
- **`ped_lane`** is the scalar step, one pedestrian, on the host. The scalar engine runs it per
  slot and pedestrian.
- **`ped_lane_torch`** is the torch engines' form (241), held to it. Its map tables are built
  once per map: each lanelet's following chain, followers, lengths and speed limits. On the
  sync-free engine the match runs every update and the walk's loop runs to a bound, past which
  `check()` raises.
- **When a pedestrian is matched:** once after a reset or its add, and where its action ended, in
  the update after the evaluation that completes it.
- **What carries into a trajectory, and out of one:** its speed, status acceleration and status
  time. An action's start takes the status acceleration always: a linear SpeedAction's or the
  lane following's.
- **What may surprise.** toMapPose puts even a standing pedestrian on its spline's projection
  (0.5 mm from its spawn on 25678). A walkway pedestrian waiting for its walk starts that walk
  from the current time, not from the 0.0 a held pedestrian keeps (issue 225).
- **Unchanged.** A held pedestrian keeps its speed and status acceleration. SSv2's stopEntity
  zeroes them, which matters only for a SpeedAction on a held pedestrian followed by a
  trajectory in a later evaluation.
- **#51, #225 and k23** stay bit for bit the same on the three engines.

**Tests** (`test_pedestrian_lane_following.py`). The reference is transcribed from the lines
above, on the batch's LaneletWorld and `npc.dynamic_states`. The batch matches it within 1e-9 on
the three engines:
- l1: a road with no target;
- l2: a step target;
- l3: facing against the lane;
- l4: a walkway, standing, then a trajectory from the current time;
- l5: the end of its lanelets;
- l6: lane following after a trajectory that ends on a lanelet.
`test_pedestrian_presence.py`'s a1 and b1 expect lane following. The agreement with SSv2 itself
is a seats run on Town01, its predictions written before the run.

## 22. A default vehicle's SpeedAction before its trajectory (issue 309; built 2026-12-14)

town01_i7_cut_in's `i7_pull_out` runs a linear SpeedAction (3 m/s^2 to 6 m/s) and then a
FollowTrajectoryAction, in one event, on a default vehicle. Before issue 309 the vehicle's
trajectory started at status acceleration 0, under its controller's limits. So the action's
acceleration and its acceleration limit were lost: 3.6 mm off SSv2 one step in
(½ · 3 · dt²), and more after that.

SSv2 (the fork's pin, f8f3a1a43):
- `requestSpeedChangeWithConstantAcceleration` sets the status acceleration to the rate. It
  then sets the acceleration limit (or the deceleration limit) to the rate and appends a
  LINEAR_ACCELERATION job. A vehicle's job resets every constraint to the message's defaults
  once the speed passes the target (`vehicle_entity.cpp` 64-69).
- Every set goes through `VehicleBehaviorTree::setBehaviorParameter`, which clamps it to
  [0, Performance] (`behavior_tree.cpp` 107-138).
- The vehicle's FollowPolylineTrajectoryAction reads the behaviour parameter and the entity's
  status, its acceleration included, every tick (`vehicle_entity.cpp` 143-149).

In the batch:
- **A default vehicle's trajectory starts** with its status acceleration (`vehicles.a`) and its
  current constraints clamped to its Performance (`DefaultVehicles.limits`). Before, it took
  the controller's defaults clamped to its Performance, which ignored a controller's maxSpeed.
- **The constraints are read every tick** (`BatchRun.limits_set`, from the first action that
  sets one), on the three engines. So a job's reset reaches a running trajectory.
- **The job reads the status speed.** That is the speed a running trajectory writes, not the
  planner's (which a held vehicle keeps at rest).
- **Loop bounds.** The torch rows bound their loops for each vehicle's controller set and for
  each rate a linear SpeedAction with a rate may set, registered at a reset. A change over a
  time sets its own limit, added when its trajectory starts on the host. On the sync-free
  engine an unregistered set can overflow, which `check()` raises.
- **The pedestrian branch is unchanged.**

**Rows.** Grepped on 2026-12-14: among the repository's xosc, only `i7_pull_out` (in
`town01_i7_cut_in.xosc`, and in the demo project's `cut_in_rear` suite, which runs it) has a
non-step SpeedAction and a FollowTrajectoryAction in one event on a vehicle. The tour has no i7
event. The tour's other vehicle trajectory, `i6_ride`, follows a step SpeedAction. On i6 alone
(the ego held at its trigger) its traces are bit for bit the same on the three engines.
**#51, #225 and k23** stay bit for bit the same on the three engines too.

**Not changed.** A step SpeedAction during a running trajectory still leaves the trajectory as
it was (section 19's gap, ported next on its own issue). Once its trajectory ends, a vehicle
with a target speed still ends its slot with `ROUTE_NOT_PORTED`.

**Tests** (`test_vehicle_speed_action_trajectory.py`). The reference is the scalar
FollowTrajectory stepped with SSv2's vehicle jobs. Against it, within 1e-9 m and m/s, on the three
engines:
- v0: a step to 6 m/s, then an untimed trajectory (the harness);
- v1: i7's linear change, then an untimed trajectory;
- v2: the same, then a timed trajectory.
