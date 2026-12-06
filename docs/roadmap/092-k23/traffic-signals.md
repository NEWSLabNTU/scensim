# 092 K2.3: TrafficSignalStateAction, TrafficSignalControllerAction and StopAtTrafficLight

The plan (2026-12-06, 139; approved by 133), moved here from roadmap 092 on 2026-12-06: each
K2.3 item's write-up has its own file under `docs/roadmap/092-k23/` (133).


133 assigned it on 2026-12-06. This section reads SSv2's source (scenario_simulator_v2 f8f3a1a4, the
pin), names what the batch needs, and orders the steps. Each port is scalar first and then batched,
and the CPU stays the reference. Seats runs come only after their predictions are written.
241's RelativeClearanceCondition (branch `k23-relative-clearance`) shares `storyboard.py` and
`world_lanelet.py`. The file boundaries are agreed with 241 below.

## What SSv2 does

**The state model** (traffic_simulator `traffic_lights/traffic_light.cpp`, `traffic_light.hpp`):

- A traffic light (a `type=traffic_light` linestring) holds a set of bulbs. Each bulb is a
  (colour, status, shape).
- A state string is a comma-separated list of bulbs, each `<colour>? <status>? <shape>?`. The
  defaults are green, solidOn and circle (`traffic_light.hpp` 62, 107, 181), so `"red"` means red
  solidOn circle.
- **A light requires a stop** when it holds red solidOn circle or yellow solidOn circle
  (`traffic_lights_base.cpp` 34-42). Green, arrows, flashing and an empty set do not.

**The actions** (openscenario_interpreter `syntax/`):

- **TrafficSignalStateAction** `name` `state` (`traffic_signal_state_action.cpp`) sets the
  conventional channel's ground truth: it clears the light's bulbs, then adds the state's.
  - `name` is a light's id, or a traffic-light regulatory element's id, which means all its lights
    (`utils/traffic_lights.cpp` 50-66). Any other id throws.
  - It is accomplished and ends immediately, on its start tick.
- **TrafficSignalController** (RoadNetwork's TrafficSignals, `traffic_signal_controller.cpp`):
  - It has a list of Phases, each with a name, a duration and TrafficSignalStates (`trafficSignalId`
    `state`).
  - Each frame the RoadNetwork evaluates before the Storyboard (`scenario_definition.cpp`, `evaluate`).
  - Without `reference`, the controller enters its first phase on its first evaluate. It moves on
    when `duration <= now - phase_start`.
  - Past the last phase, `current_phase` becomes `end`: the states are cleared and no phase holds.
    The next evaluate re-enters the first phase. So each cycle has one evaluate with no phase, and
    the plan measures that frame on seats.
  - With `reference` and `delay`, the controller starts `delay` after the referenced controller
    enters its first phase, strictly after (`<`).
  - Entering a phase first clears the previous phase's states, then its own, then adds its own
    (`phase.cpp` 30-46): "add", so two states for one id combine.
  - `cycleTime()` sums the durations into an int (`std::accumulate(..., 0, ...)`): each partial
    sum is truncated, so 2.5 + 2.5 gives 4.
    - It is reachable from a compiled scenario. At load, a controller with `reference` must have
      the referenced controller's cycle time, compared on those truncated sums
      (`traffic_signals.cpp` 46-63, a semantic error otherwise).
    - So two cycles SSv2 calls equal may differ (5.0 and 4.6 both give 4), and the delayed
      controller then drifts against its reference.
    - **Ported for parity** (133, 2026-12-06: quirks included, each with a named test). compile
      accepts or refuses a referenced pair exactly as SSv2 does, and the drift follows. Its other
      reader, the V2I predictions, is not ported.
- **TrafficSignalControllerAction** `trafficSignalControllerRef` `phase` jumps the controller to the
  named phase now (`changePhaseTo`, the same clear-then-add). It is accomplished and ends
  immediately. An unknown phase is a syntax error.
- **The channels.** `trafficSignalId` may carry `v2i` and/or `_detected` (`traffic_signal_state.hpp`
  41-49). NPCs read the **conventional ground truth only** (`entity_manager.hpp` 200,
  `traffic_lights.cpp` 34-38). In the batch, V2I and detected states are accepted and recorded, and
  have no effect, as on SSv2. `unknown` in a ground-truth state is an error, as on SSv2.

**The default vehicle** (`behavior_tree_plugin`, `vehicle_entity_behavior.xml`):

- FollowLane runs first. With `see_around`, it fails when the distance to the **active** stop line
  ahead is within the horizon, `clamp(5 v, 20, 50)` m (`follow_lane_action.cpp`, `doAction`), as
  for a front entity.
- The selector then tries FollowFrontEntity, then **StopAtTrafficLight**
  (`stop_at_traffic_light_action.cpp`):
  - its preconditions: request NONE or FOLLOW_LANE, on a lanelet, see_around, and no right of way
    needed;
  - `rest = d - (length / 2 + 1.0)`. The target speed is 0 when `rest < stopDistance(constraints)`,
    and otherwise the **current** speed: the vehicle holds its speed and does not accelerate toward
    the limit;
  - it keeps the smaller of that and its kept `target_speed_`;
  - it fails, and FollowLane takes over again, when no stop line is active or the line is past the
    horizon.
- **The distance d** (`traffic_lights_base.cpp` 173-195, `lanelet_wrapper/distance.cpp` 183-197):
  - The lights on the route lanelets are found through each lanelet's AutowareTrafficLight
    regulatory elements, and **their `light_bulbs` members' `traffic_light_id` attribute**
    (`lanelet_wrapper/traffic_lights.cpp` 230-243).
  - For each light requiring a stop, d is the first 2D collision of the vehicle's spline (its s to
    s + horizon) with any of that light's stop lines (`ref_line`). The minimum over lights is taken.

## The Town01 finding (to confirm first)

Town01's map in scensim's dataset (`carla-town-autoware-maps` df499322, the one seats loads) has 29
traffic-light regulatory elements, each with `refers` (the light) and `ref_line` (the stop line),
and **no `light_bulbs` member**. carla-scenario-bridge's older copy (36 elements) has none either.

If that holds, `trafficLightIdsOnPath` is empty on every Town01 route. Then SSv2's default vehicle
never stops for a light on Town01, whatever the state. The batch's faithful port then changes no
NPC's driving there. The actions only have to compile and complete on their tick, as in K2.4's
table (both rows ego-only).

Step 0 confirms this on the CPU, before any seats run, with the lanelet2 map loaded as SSv2 loads
it (the autoware extension's `lightBulbs()`). Whether to give Town01's lights bulbs (a map change,
which seats, the ego and the CARLA export share) is **the user's decision**, raised with the
result. The plan below works either way: the port reads the bulbs as SSv2 does, so a map with them
is covered by the same code.

## The steps

0. **The no-bulbs finding, confirmed (2026-12-06).** lanelet2 with the autoware extension
   (1.5.0) on Town01's map (the dataset's, sha256 a85836f5...):
   - 29 AutowareTrafficLight elements on 29 lanelets, each with a light and a stop line;
   - 0 `light_bulbs` members;
   - `trafficLightIdsOnPath` over the whole map is empty.

   So on seats Town01's NPCs never stop for a light, by SSv2's source path (above). Autoware's
   traffic-light module and its map-based detector read `refers` and `ref_line`, not the bulbs.
   The user rules whether Town01's lights get bulbs; the map is untouched until then.
1. **map_export v5** (CPU, with tests). Per traffic-light regulatory element:
   - its id;
   - its `refers` light ids;
   - its `ref_line` stop lines (points);
   - its `light_bulbs` with their `traffic_light_id`.

   Per lanelet: its traffic-light regulatory elements. The format version goes to 5.
   - The oracle test: on Town01, the export's lights-on-path equals lanelet2's, through the
     extension, for every lanelet (empty everywhere, if step 0's reading holds).
   - A small fixture map with bulbs (a test file, not Town01) gives the non-empty case.
2. **The state model, scalar** (`scensim_batch.traffic_signals`, new). The bulb grammar and
   defaults, `requires_stop`, and the id resolution (a light or a regulatory element), each tested
   against SSv2's own test cases (traffic_simulator `test_traffic_lights_internal_common.cpp`
   161-175).
3. **The controller, scalar.**
   - Phases, the `<=` advance, the no-phase evaluate at a cycle's end, `reference`/`delay`, and
     clear-then-add.
   - TrafficSignalControllerAction's jump.
   - The RoadNetwork evaluates before the Storyboard each frame.
   - Red tests from hand-computed timelines.
4. **StopAtTrafficLight, scalar.**
   - The active stop-line distance: the route polyline from s to s + horizon against the stop
     lines' segments, first collision, minimum over lights requiring a stop. It goes in
     `world_lanelet.LaneletWorld` after 241's `relative_s` (agreed below).
   - FollowLane's fail, and the selector's order: FollowFrontEntity before StopAtTrafficLight.
   - The rest rule with the 1.0 m margin, and the speed hold.
   - npc.py's `mode` gets a third behaviour (StopAtTrafficLight), with the BT.CPP non-reactive
     resume as for FollowFrontEntity (section 2).
   - Red tests on the fixture map.
5. **The batch form** (torch).
   - Per-slot light state as a tensor [N, lights] of bulb sets, encoded as bit masks, plus the
     controller's phase index and phase start per slot.
   - In `storyboard.py`: an `Instant` for each action in the action dispatch, and Init's
     GlobalActions. compile.py reads RoadNetwork's TrafficSignals.
   - npc.py's step reads the active stop-line distance per vehicle from the slot's state.
   - Every test is held against the scalar port bit-close (CPU), as K2.2c's.
   - Sync-free: no host read per step. test_device's NoHostSync is extended to a run with signals.
6. **The checker.** IMPLEMENTED gets both rows, and both leave `EXECUTOR_PENDING`. This rebases onto
   241's PR 1, which edits the same sets and compilable-subset section 8. batch-executor.md
   section 15 is written.
7. **Seats acceptance, predictions first.**
   - `k23_traffic_signals.xosc` (new, Town01): an NPC lane-following toward 43763's stop line, red
     set at t0 and green at a fixed time; a second NPC on a route through a TrafficSignalController
     (green, yellow, red phases) with one TrafficSignalControllerAction jump; and a v2i/detected
     state, which has no effect.
   - The predictions are written before the run, and kept with its records:
     - on Town01 without bulbs, neither NPC stops, and every action completes on its tick;
     - with bulbs, if the user rules a map with them, the stop frames and speeds from the scalar
       port.
   - The batch replays the run with start_frames, and every frame is compared as in K2.3's
     SpeedProfileAction (5 cm and 0.01 rad), plus each action's completion tick and the
     controller's phase switches. K2.4's two rows (`town01_traffic_light`, `first_drive
     red_light`) are re-checked with `--ego-from-truth`.
   - The GPU run goes into 241's gpu1 queue after its existing items.

**Not ported, named:**
- the V2I predictions (`updatePredictions`): no NPC reads them;
- a pedestrian's response to lights (`pedestrian_entity_behavior.xml` has no StopAtTrafficLight);
- the ego's response: an ego pilot reads lights through its own stack.

**Size.**
- Steps 1-4: about 350 lines of code and 4 test files.
- Step 5: about 200 lines.
- Step 7: one scenario, its predictions and one seats run.

## File boundaries with 241 (agreed 2026-12-06)

- **241's PR 1 lands first.** This work rebases onto it for IMPLEMENTED, EXECUTOR_PENDING and
  compilable-subset section 8.
- **`storyboard.py`:** 241 adds a module block before `class Context`, a branch in `by_entity` and
  `relative_clearance`. This work adds Instant classes after `NpcRouteAction`, and parsing in the
  GlobalAction branch (about line 1270), which 241 does not touch.
- **`world_lanelet.py`:** the stop-line query goes after 241's `relative_s`.
- **batch-executor.md:** 241's section is 14; this one is 15.
- **Not shared:** map_export.py, npc.py, the new `traffic_signals.py`, and compile.py's RoadNetwork.

## Progress (2026-12-06)

- Steps 1-3 and the scalar half of step 4 are built: map_export v5, the state model, the
  controllers, StopAtTrafficLight's rules (`traffic_signals.py`).
- Step 5, the signals: `BatchSignals` keeps one stop flag per light per slot, not bulb masks.
  133 accepted this on two conditions. The flag is SSv2's own rule (`isRequiredStopTrafficLightState`,
  exact red or yellow solidOn circle, arrows never count, tested). Every condition that reads
  bulbs (TrafficSignalCondition, TrafficSignalControllerCondition) stays refused by name; porting
  one brings the masks back.
- compile reads RoadNetwork's TrafficSignals; both actions run in the story and in Init;
  BatchRun evaluates the controllers before the storyboard each frame.
- Not yet: the default vehicle's stop (after 241's route planner, `route_ahead`), the checker
  rows, batch-executor.md section 15, NoHostSync with signals (CUDA), the seats acceptance.
- The user ruled bulbs for every map (2026-12-06): dataset v2026.12b adds them; it is published
  after a Town01 A/B ego run on seats.
