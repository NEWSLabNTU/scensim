# K2.3: AssignRouteAction on default vehicles, part B (2026-12-06, 241)

Built on part A ([route-planner.md](route-planner.md)): NpcRouteAction runs over a route's
waypoints in the story and in Init. The plan, reviewed by 133: `~/nas/home/2026-12-06 K2.3
assign route plan (241)/PLAN.md`. Details: [batch-executor.md section 15](../../design/batch-executor.md).

- **Waypoints.** A WorldPosition is matched at 1.0 m; none ends its slot with SSv2's "could not
  be approximated to the proper Lane". A LanePosition is taken as given. A Route needs 2 or more
  Waypoints.
- **Refused by name.** A Route from a catalog, a pedestrian, a misc object, and a non-default
  entity.
- **Tests.** `test_npc_assign_route`: two waypoints through i1's junction, as WorldPositions, as
  LanePositions and in Init, each against the per-frame RoutePlanner reference.
- **The two S2 examples** (SSv2's `RoutingAction.AssignRouteAction*.yaml`) are ego-only on
  kashiwanoha and gate on `ego.currentState` (SEATS), so neither compiles for the batch.
- **Seats acceptance.** A new Town01 k24_agreement scenario with an NPC routed through a junction
  turn. Its predictions go on the NAS first, and it runs on gpu1 in queue order.
- **Open.** The ego's route polyline is the chords between its waypoints (no `route_through`): a
  separate item, later (133).
