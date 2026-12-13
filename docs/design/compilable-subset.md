# The compilable subset of OpenSCENARIO

Roadmap 092 S2. This note says which OpenSCENARIO constructs a batch executor can run per slot.
A batch executor is an Isaac Lab environment, say (092 K2), stepping N copies of a scenario at
once. Every other construct runs only on seats, which means SSv2 with a simulator. This note
replaces the draft table in [scenario-description.md](scenario-description.md) section 6. The
table is `scensim_sampler/subset.py`, and the checker is `scensim-sample compilable`.

## 1. The classes

| Class | Meaning |
|---|---|
| batch | compiles per slot |
| derived | compiles once rewritten; the refusal names the rewrite |
| conditional | compiles when the slot provides something (a camera and a renderer for weather, a batched form of a behaviour model); the verdict lists each condition |
| seats | never batches; the refusal gives the reason |
| unimplemented | SSv2 does not implement it, so it runs on neither: no seats run executes it, and no batch run of it could be checked against one (K2's acceptance) |

An element the table does not list is refused as "not in the compilable subset". The table
grows by decision, not by default. Containers (Story, Act, ManeuverGroup, Event,
ConditionGroup, Position, the dynamics and target elements) compile when their contents do.

**"batch" is a claim.** Each row stays a claim until K2's adapter runs the construct and
compares it against seats on the same sample. That comparison, row by row, is K2's acceptance.
A batch row the executor does not run yet is **executor pending** (section 8): the checker
lists it as a condition the batch does not meet, so it never says "compiles" for what the
executor refuses.

## 2. The table

**batch**

| Constructs | How |
|---|---|
| TeleportAction; WorldPosition, LanePosition, RelativeWorldPosition, RelativeObjectPosition | a per-slot reset pose; lane positions resolved on the world's map once per slot |
| SpeedAction (step, linear, cubic; absolute or relative target), SpeedProfileAction | a speed profile per slot |
| LaneChangeAction | a lateral profile per slot |
| FollowTrajectoryAction, AssignRouteAction, AcquirePositionAction | precomputed per slot on the world's map |
| RoadCondition; the world knob `world.surface` | friction as a per-slot material |
| the world knob `world.zone_layout`; a MiscObject | a prop set, instanced per slot |
| an entity whose own `Properties` carry `scensim.present = $<boolean parameter>` (092 K8 gap 3) | a per-slot presence mask (section 13's): absent where the parameter is false, as SSv2's never-added entity (seats: its Init `Private`s dropped from the run's copy, `resolved.yaml` `copy.absent`). Refused by name: a literal or non-boolean value, the ego, no Init `TeleportAction`, an Add or Delete on it, an Init position relative to it; in compile, as for any entity that may be absent, a condition other than Speed, ReachPosition, Collision and RelativeDistance on it, and a story reference to its state. A start pool's reset gives each slot its record's presence (`StartPool.write_presence`, issue 271) |
| an entity whose controller has `scensim.static = true` and SSv2's `maxSpeed = 0` (093 D7 gap 4) | SSv2's default vehicle at its controller's `maxSpeed` 0, as seats runs it: SSv2 ignores `scensim.static` and holds the car by `maxSpeed`, its velocity limit and behaviour max_speed (simulator_core.hpp 357-381), so it never moves and other vehicles and conditions read it as any vehicle (092 K2.3). Without `maxSpeed = 0`, and for any motion action on it (SpeedAction, SpeedProfileAction, LaneChangeAction, LaneOffsetAction, FollowTrajectoryAction, AssignRouteAction, AcquirePositionAction, Lateral- or LongitudinalDistanceAction), the checker refuses the scenario by name |
| a default-controlled entity with SSv2's `isBlind = true` (093 D7 gap 5) | SSv2's lane following alone, nothing that reads other entities (npc's `see_around` off), instead of the whole default traffic behaviour (executor pending: scensim_batch does not pass it to its vehicles yet) |
| Distance, RelativeDistance, RelativeClearance, ReachPosition, SimulationTime, TimeHeadway, Speed, RelativeSpeed, Acceleration, and StandStill conditions | vectorised per slot |
| CollisionCondition | contact per slot |
| UserDefinedValueCondition `RelativeHeadingCondition(<entity>)` or `(<entity>, <lane>, <s>)`, matched by the function-call form | SSv2 computes it from the entity's pose against its lane, nothing from outside: a heading per slot |
| StoryboardElementStateCondition; any number of Stories, Acts, Events and ConditionGroups; `maximumExecutionCount`; StopTrigger | the storyboard's state machine per slot, as masks |
| a StoryboardElementStateCondition on a maneuver of a ManeuverGroup with `maximumExecutionCount` > 1, or naming an element by a prefixed name (`group::maneuver`) | as SSv2: ManeuverGroup::start puts every maneuver through startTransition before the group runs any, on each execution, and a later execution reruns no event; a prefixed name is the element whose enclosing elements are the prefixes (issue 190). Any storyboardElementRef resolves as SSv2 resolves it, from the element whose trigger holds the condition (an Event, an Act or the Storyboard) outward, never into a sibling's elements by a bare name, and the nearest element of that name whatever its kind; what SSv2 refuses (no such element, ambiguous, multiple) the checker refuses in SSv2's words (`scensim_sampler.scope`, scensim #194) |
| ParameterCondition; a ParameterAction in Init | a parameter fixed for the slot |
| a story's ParameterAction SetAction on an `integer` parameter | a per-slot integer, set at once and read by each ParameterCondition at its evaluation (092 section 13); another type, a value that is not an integer, or a ModifyAction is refused by name |
| a story's AddEntityAction (at a WorldPosition or LanePosition) | a per-slot presence mask (092 section 13): absent until added, a second add an error as SSv2's; a Relative position, or two adds of one entity at different positions, refused by name |
| a story's DeleteEntityAction | the presence mask cleared; deleting an absent entity is a no-op, a SpeedCondition or a PrivateAction on a deleted entity an error, as SSv2's |
| TrafficSignalStateAction, TrafficSignalControllerAction | a per-slot signal state |
| CustomCommandAction `exitSuccess`, `exitFailure`, `:` | the slot's end |
| CustomCommandAction `test(...)` | SSv2's TestCommand: logs its parameters and ends; the batch logs them per slot (`Storyboard.test_log`). Any other command name is refused by name: SSv2 runs it as a command or a process, and the batch never does |
| CustomCommandAction `scensim.fault` | a sensor fault: a tensor mask over the sensor for the duration (CS4); an actuator fault (#196): the ECU component's per-slot ActuatorFaults for the steps in its window |

**derived**

| Construct | Rewrite |
|---|---|
| TimeToCollisionCondition | a DistanceCondition on a parameter the sampler derives (speed × time to collision). SSv2 implements it only in part, and derived values are the sampler's job, not the trigger's (CS1) |

**conditional**

| Constructs | Compiles only if |
|---|---|
| TimeOfDay, Sun, DomeFile, DomeImage; the knob `world.illumination` | the slot has a camera; costs render time |
| Fog; the knobs `world.fog`, `world.weather` | the slot has a camera, and the renderer supports it per slot |
| Precipitation | the slot has a camera or lidar model with precipitation per slot |
| Wind | a wind force model per slot |
| an ObjectController with `model = scensim.behaviour:<name>` | the model has a batched form |
| a vehicle or pedestrian with no controller (SSv2's default) | a batched model of SSv2's default behaviour: its behaviour tree follows the lane at the target speed its SpeedActions set, and stops for an entity ahead |
| a parameter in an entity's class or model (`vehicleCategory`, `pedestrianCategory`, `miscObjectCategory`, `name`, `model`, `model3d`, a CatalogReference's `catalogName` or `entryName`; 093 D7 gap 6) | the batch has the entity's class and model for each value in every slot; the verdict names the parameter and its values, read from the distribution when the input is one (a DistributionSet, a ProbabilityDistributionSet, a joint model's categorical values), else the declared default. On seats it is the simulator's model for the value, chosen per run |
| any other `world.<knob>` | the world supports the knob per slot |

**unimplemented** (SSv2's support table says so; refused by name)

| Constructs |
|---|
| LaneOffsetAction (and its LaneOffsetActionDynamics, LaneOffsetTarget, AbsoluteTargetLaneOffset, RelativeTargetLaneOffset); RelativeLanePosition; TraveledDistanceCondition |

A LanePosition whose `laneId` is a name (neither a number nor a `$parameter`) is refused the
same way: SSv2 reads a laneId as a lanelet's id, so a name runs nowhere. The fix is the
world's anchor, bound in the FileHeader (`scensim.anchor.<parameter> = <lane>.lanelet_at(<s>)`,
scenario-description.md section 3; roadmap 092 K9b); CS6 and CS7 bind theirs.

These three were batch rows until 243's D7 review (093) found LaneOffsetAction's children
refused; checking every row against SSv2's table then found all three unimplemented there. The
check is now a rule: a batch or conditional row must be a construct SSv2 runs.

**seats**

| Constructs | Why |
|---|---|
| ParameterAction, ParameterSetAction, ParameterModifyAction after Init | a slot's parameters are fixed |
| ControllerAction, AssignControllerAction, ActivateControllerAction, OverrideControllerValueAction (and its Brake, Throttle, Clutch, Gear, ParkingBrake, SteeringWheel) after Init | they swap or override a pilot mid-run |
| VisibilityAction | it changes what an external pilot's sensors see |
| UserDefinedValueCondition naming an autopilot's state (`<entity>.currentState`, `.currentEmergencyState`, `.currentMinimumRiskManeuverState.*`, `.currentTurnIndicatorsState`) or a ROS topic (`/path`) | it reads a value from outside the scenario |
| every other CustomCommandAction (SSv2's FaultInjectionAction, V2ITrafficSignalStateAction, RequestToCooperateCommandAction, a shell command) | it runs as a process on seats |
| a controller `agent`, or a `pilot` property, on a non-ego entity | an external pilot does not run in a batch |
| a controller `simulator_autopilot` (in Entities or an Init ControllerAction) | the simulator's own traffic drives it; a batch has none (issue 229) |
| more than one ego | a batch has one policy per slot |

## 3. The ego

In a batch, the ego is the policy being trained or evaluated. So an ego is accepted as the
batch's policy slot. An ego is an entity whose controller is named `Autoware` or has `isEgo =
true`, in Entities or by a ControllerAction in Init. The verdict says so plainly:

```
compiles with the ego replaced by the batch's policy; the scenario's own autopilot does not run in a batch
```

A batch result is therefore never Autoware's. `--ego seats` refuses an ego with its autopilot
instead, which answers the question of whether the scenario can run with its own autopilot in a
batch. It cannot. `pilot.<name>` parameters (CS3's map variant) go to the batch's policy as
observation inputs.

## 4. The checker

```bash
scensim-sample compilable scenario.xosc [more ...] [--ego policy|seats] [--all] [--json v.json]
```

- It reads `.xosc`, SSv2's YAML scenario format (as the same tree), and a
  ParameterValueDistribution, which it reads through to its ScenarioFile. A distribution
  changes values, not constructs.
- Its exit code is 0 when every scenario compiles and 1 when one is refused.
- For each scenario it prints one line: `compiles`, with its notes and its "compiles only if"
  conditions, or the first refusal:

```
refused: TimeToCollisionCondition at /OpenSCENARIO/Storyboard/Story[@name='main']/Act[@name='act']/ManeuverGroup[@name='dart']/Maneuver[@name='dart']/Event[@name='dart']/StartTrigger/ConditionGroup/Condition[@name='dart']/ByEntityCondition/EntityCondition/TimeToCollisionCondition (SSv2 implements it only partly; fix: write it as a DistanceCondition on a parameter the sampler derives (...))
```

- `--all` lists every refusal, not only the first.
- `--json` writes `scensim.compilable/1`: each scenario's verdict, refusals, conditions, notes
  and counts per class, plus a summary.

## 5. The case studies

Each case study is a real scenario under `src/scensim_sampler/examples/cases/`, with invented
values:

| Case | Verdict |
|---|---|
| CS1, a walker darts out (`cs1_walker_dartout.xosc`) | compiles if the walker's behaviour model has a batched form. Its trigger is written as a derived distance. The TTC form (`cs1_walker_dartout_ttc.xosc`) is refused as derived, with the rewrite named |
| CS2, the lead brakes, wet road, night | compiles if the slot has a camera (illumination) and SSv2's default behaviour has a batched model (the lead). The wet surface is a material |
| CS3, a stale map | compiles with the ego as the batch's policy, the map variant an observation input. Refused with `--ego seats` |
| CS4, a lidar drops out during a cut-in | compiles, with the fault as a mask, if SSv2's default behaviour has a batched model (the cutter) |
| CS5, fog mid-route | compiles if the slot has a camera and a renderer with fog per slot (and TimeOfDay). The fog's ramp over `fog_ramp` is a profile (gap below) |
| CS6, a cut-out reveals a stopped car (093 D7) | compiles if the slot has a camera (the bound `illumination`), SSv2's default behaviour has a batched model (the lead), the batch runs a static entity (the stopped car, `scensim.static`), and the batch has an asset for each `$stopped_kind` (car, truck, motorbike, from its joint model) |

## 6. Measured on SSv2's examples

The checker reads SSv2's own example scenarios: 82 in SSv2's YAML scenario format under
`test_runner/scenario_test_runner/scenario/`, and one `.xosc` under
`openscenario_interpreter/example/`. Its verdicts at the pinned SSv2 (2026-11-21):

| | `--ego policy` | `--ego seats` |
|---|---|---|
| compile | 58 of 83 | 41 |
| unconditionally | 18 | 12 |
| only if the slot provides more | 40 | 29 |
| refused | 25 | 42 |

Of the 40 conditional scenarios, 39 depend on a batched model of SSv2's default traffic
behaviour. The other is the all-weather example: TimeOfDay, Sun, Fog, Precipitation, Wind and
the sky dome.

The 25 refusals (`--ego policy`), by first construct:

| First construct | Scenarios |
|---|---|
| a CustomCommandAction other than the batch ones (V2I signals, FaultInjection, RequestToCooperate, the interpreter's own test commands, shell echoes) | 11 |
| UserDefinedValueCondition: the autopilot's `ego.currentMinimumRiskManeuverState.state` (3), `ego.currentState` (3), a ROS topic (2) | 8 |
| ControllerAction after Init | 2 |
| ParameterAction after Init | 2 |
| TimeToCollisionCondition (derived) | 1 |
| AddEntityAction | 1 |

`RelativeHeadingCondition(...)` compiles (a batch row), but the three examples that use it also
read `ego.currentMinimumRiskManeuverState.state` first, so the counts do not move.

Re-measured after the unimplemented class (2026-11-21): the same counts, since no SSv2 example
uses LaneOffsetAction, RelativeLanePosition or TraveledDistanceCondition (its examples run
only what it implements).

No element in the examples is unlisted. The test checks this, so a new SSv2 element shows up as
a failing test, not as a silent refusal. These counts are a measurement, not a target, and the
test does not fix them.

Re-measured with executor pending (2026-11-21, K2.3): `--ego policy` still compiles 58, but
12 unconditionally (was 18) and 46 only if the slot provides more (was 40): 33 of the 58 use a
pending row, 6 of them nothing else. By row, in how many scenarios: AcquirePositionAction 39
(mostly the ego's goal), FollowTrajectoryAction 8, LaneChangeAction 4, TrafficSignalStateAction
and TrafficSignalControllerAction 3 each, AbsoluteTargetLane, RelativeTargetLane,
RelativeClearanceCondition and AssignRouteAction 2 each, RoadCondition, SpeedProfileAction and
TimeHeadwayCondition 1 each. `--ego seats` does not move (41, 12, 29, 42).

Re-measured after the ego's route goal and LaneChangeAction (2026-11-21, K2.3): `--ego policy`
compiles 56 (the ego's FollowTrajectoryAction is now refused: it would override the policy,
2 examples), 14 unconditionally, 42 only if the slot provides more; 18 of the 56 use a pending
row: AcquirePositionAction 8 (other entities' goals), FollowTrajectoryAction 6,
TrafficSignalStateAction and TrafficSignalControllerAction 3 each, RelativeClearanceCondition
2, RoadCondition, SpeedProfileAction and TimeHeadwayCondition 1 each. `--ego seats` does not
move.

## 7. Gaps

- **Knob profiles.** CS5's fog ramps over a stretch of road. A batch needs the knob as a
  profile along time or route position (scenario-description.md CS5). The checker accepts the
  EnvironmentAction but cannot see the ramp.
- **SSv2's default behaviour.** Almost every example has an entity driven by SSv2's default
  behaviour, so a batched model of it decides most of what compiles: lane following at the
  target speed, stopping for an entity ahead, and the behaviour tree's other states. It is K2's
  largest item.
- **A fully scripted entity.** SSv2's follower ignores obstacles (makeUpdatedStatus reads no
  other entity), so an entity moved only by FollowTrajectoryAction runs in the batch (K2.3,
  `scensim_batch.trajectories`): a default vehicle or a default pedestrian. What SSv2 does
  around the action is the limit: a vehicle's lane following on the action's route after it
  ends, and a pedestrian's lane following outside it, are not ported, and end the slot in an
  error naming them when a scenario needs them (section 8).
- **Storyboard complexity.** No bound for now (133, 2026-11-21); D7 revisits it.

## 8. Executor pending

The "batch" rows and commands the batch executor (`scensim_batch`, K2.3's compiled storyboard)
does not run yet. A scenario using one gets the condition "`<row>`: batch executor pending",
which the executor never meets, so `scensim_batch.compile` refuses it by name.
`scensim_sampler.subset.EXECUTOR_PENDING` holds them; `scensim_batch.storyboard.IMPLEMENTED`
holds the rows it runs. A test (`scensim_batch/test/test_storyboard.py`, `Rows`) requires
every batch row and command in exactly one of the two, and every pending one named here, so
running a row means moving it from one set to the other.

| Pending | What it waits for |
|---|---|
| `RoadCondition` | friction as a per-slot material on the engine |

`scensim.fault` runs (scensim #198, `sensor-faults.md` section 4): its line is seats'
(`scensim_sampler.fault_line`), its `$parameters` per slot; the entity must be the ego and the
sensor the same in every slot (the duration may differ), else it is refused by name. It ends as
it starts, and from that tick the run masks the sensor over the readings stamped in (onset,
onset + duration], in integer nanoseconds as seats stamps them: `obs["sensor_ok"][sensor]` is
False for round(duration / dt) steps from the step after the start, and an `ecu.*` fault clears
the ECU's `valid_wheels` or `valid_imu` for the same stamps. A policy declares the sensors it
perceives through (`AebTtc.sensors = ("top",)`) and is refused when bound to a run that faults
an ego sensor it does not declare (`velocity`, `steering` and `ecu.*` need no declaration).
An actuator fault (scensim #196, `actuator-faults.md` section 3) reads the same way, its
target and kind the same in every slot (its value may differ): from that tick the ECU
component's `step_batch` gets the slot's ActuatorFaults for the steps applied in (onset, onset
+ duration], round(duration / dt) of them from the step after the start, and a component that
takes no `faults=` is refused by name. The point mass engine sums the wheels' torque, so a
per-wheel or per-axle brake loss there is that share of the whole car's braking.

`AcquirePositionAction` runs on default vehicles in the story (`NpcRouteAction`, roadmap
092): it ends on its start tick; a goal on no lanelet ends the slot with outcome `error` and
SSv2's message ("Goal of the vehicle entity should be on lane."); a vehicle off every lanelet
gets no waypoint; the route is lanelet2's shortest path without lane changes
(`world.lane_path`, by the export's `routing_length`), and where it is the default followers
anyway (the goal on them, or unreachable) nothing changes. A route that turns off the default
followers at a junction ends the slot as not ported until the batch keeps the plan through its
route replanning. In Init it is the same action, started on each slot's first tick, before
the story's first evaluation (`Storyboard.start_init`; a masked reset starts it again for the
reset slots); a TeleportAction after it in the same Init Private is refused by name, since
SSv2 would re-place the vehicle after its route was asked for. On a pedestrian or another
role it stays pending, in Init and in the story.

`FollowTrajectoryAction` runs on default vehicles and default pedestrians (a scalar follower
per slot and actor, `scensim_batch.follow_trajectory`, held to a seats run every frame); on the
ego it stays refused (it would drive the ego). At compile time it refuses a Trajectory from a
catalog, a non-Polyline shape, followingMode `follow` (SSv2 refuses both too) and an
initialDistanceOffset other than 0; at run time, ending only that slot with outcome `error`
and the reason in `Storyboard.errors`: a lanelet route that needs a lane change, a vehicle that
would drive on after its trajectory (a target speed other than 0 then), a pedestrian on a
lanelet outside its trajectory, and the errors SSv2 itself raises in the action. A pedestrian's
SpeedAction is a step to an absolute speed or refused.

`SpeedProfileAction` runs on default vehicles (`scensim_batch.storyboard.SpeedProfileAction`,
float64, held to a seats run of `k23_speed_profile`: every frame within 5 cm and 0.01 rad, each
entry's switch and the completion on SSv2's tick, pos's speed SSv2's to the bit through its
stall): followingMode `position` (each entry LINEAR at the default acceleration, or in its
`time`), `follow` without a time, absolute entries, entityRef entries in `follow`, the
profile's DynamicConstraints, negative entries (reversing). An entry advances only when the
speed equals its target to DBL_EPSILON, as in SSv2, so a timed ramp that lands within 0.01 but
not exactly never advances, and the vehicle then runs to the route's speed limit (092's K2.3
records it). At compile time it refuses by name a `follow` entry with a `time`, an entityRef
profile in `position` mode, and an actor that is not a default vehicle.

Inside an implemented row, some attribute forms are refused by name too, as "... (batch
executor pending)" from `scensim_batch.compile`: a freespace distance other than a
RelativeDistanceCondition's in entity coordinates, a routing algorithm, a
lane coordinate system on a world adapter without `lane_st`, a speed, acceleration or relative
speed condition with a `direction`, a continuous RelativeTargetSpeed other than a step with a
delta (batch-executor.md section 20), a SpeedAction on the ego
or on a prop, a story-time TeleportAction, an event priority `skip` (SSv2 leaves it
unimplemented), `selectTriggeringEntities`, a StoryboardElementState other than the standby,
running and complete states and the start, end and stop transitions.

