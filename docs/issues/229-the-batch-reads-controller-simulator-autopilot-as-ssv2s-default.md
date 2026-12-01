# 229: the batch reads controller simulator_autopilot as SSv2's default controller

**Status:** fixed: the subset checker refuses the controller by name, and compile, which runs
the checker first, with it (243, number from 133, 2026-12-01; tests
`scensim_sampler/test/test_simulator_autopilot.py`). **Severity:** medium. A scenario with a
simulator-driven vehicle would compile and run in a batch with that vehicle driven by the
batch's model of SSv2's default controller, which behaves differently, and nothing says so.
**Found:** 2026-12-01, listing what `town01_simulator_autopilot` needs in a batch (roadmap 092,
the Init form of AcquirePositionAction).

## What happens

A `ScenarioObject` whose `ObjectController` names `<Controller name="simulator_autopilot">` is
driven by the simulator, not by traffic_simulator: the SSv2 fork spawns it as a
`SimulatorDrivenVehicleEntity` (`simulator_driven_vehicle_entity.hpp` 29-56) and hands its
AcquirePositionAction and SpeedAction to the simulator (`UpdateEntityGoal`); on CARLA the
Traffic Manager drives it with physics and scensim stops it at its goal
(`scenario_world_bridge/src/backend/remote/mod.rs` 445).

`scensim_sampler.subset.check` sorts a non-ego entity's controller by its name: `autoware` and
`agent` are an external pilot (refused, seats), and every other name falls to
`_default_controller`, SSv2's default controller (a condition the batch meets). `compile`
gives a vehicle the role `default` when its controllers set no property outside
`DEFAULT_PROPERTIES`, whatever their name. `simulator_autopilot`, with an empty
`Properties`, passes both: the subset check calls it "SSv2's default controller" and compile
makes it a default vehicle.

## Effect

In `town01_simulator_autopilot`, npc_autopilot's AcquirePositionAction would route it as an
SSv2 default vehicle, which does not stop at its goal (vehicle_entity.cpp 178-200; the batch's
`NpcRouteAction`), so the success group's `npc_autopilot_stopped` (SpeedCondition < 0.05 on
npc_autopilot) would not hold there, and the slot would end on its 180 s timeout instead. Today
the scenario is refused anyway, for Init's AcquirePositionAction on npc_route (batch executor
pending until roadmap 092's Init form); with that landed it would have compiled.

## The fix

Refuse `simulator_autopilot` by name, as the fork matches it (exactly that name), in the subset
checker: an entity's ObjectController and an Init ControllerAction, seats, "a batch has no
simulator traffic". compile runs the checker before it reads any entity, so it refuses the
scenario with the same words.
