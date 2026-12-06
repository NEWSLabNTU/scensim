# K2.3: AssignRouteAction, part A: default vehicles keep a planned route (2026-12-06, 241)

The plan, reviewed by 133: `~/nas/home/2026-12-06 K2.3 assign route plan (241)/PLAN.md`.
Part A ports SSv2's RoutePlanner for default vehicles (`scensim_batch.route_planner`;
batch-executor.md section 15). A planned route is kept through the batch's re-plans, so
AcquirePositionAction drives lanelet2's route through a junction: t1, t2 and the Init form's
i3, formerly expected failures or refusals. Part B runs AssignRouteAction on default
vehicles, in Init and the story; a pedestrian stays refused by name. The seats acceptance is a
new Town01 k24_agreement scenario, with predictions first, run on gpu1 in queue order.

Open: the ego's route polyline is the chords between its waypoints, because no world
implements `route_through`. That is a separate item, later (133).
