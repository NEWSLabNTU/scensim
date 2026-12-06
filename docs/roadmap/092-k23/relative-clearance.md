# K2.3: RelativeClearanceCondition (2026-12-06, 241)

Built and merged as #189. The batch runs SSv2's RelativeClearanceCondition
(openscenario_interpreter `relative_clearance_condition.cpp`) on the world adapter's lane graph,
host-side per slot. Each of SSv2's quirks is ported and tested by name. The plan, reviewed by
133: `~/nas/home/2026-12-06 K2.3 relative clearance plan (241)/PLAN.md`. What it does and its
limits: [batch-executor.md section 14](../../design/batch-executor.md).

- The lane graph: `LaneletWorld.route_lc` is lanelet2's own router, with lane changes at cost
  10 m. It equals lanelet2 on every pair of the hand-built maps (`test_lane_graph`).
- The rule equals a scalar transcription of the C++ on 600 random pairs and on each quirk
  (`test_relative_clearance`).
- Seats acceptance, part 2: the Town01 scenario `k24_agreement/scenarios/
  k23_relative_clearance.xosc` (studies repo, PR 2). Its predictions are on the NAS
  (`testing-framework/241/k23-relative-clearance/PREDICTIONS_v1.md`); the run is on gpu1's
  queue.
- Named gap: Town01 has no lane-change neighbours, so a real lane count is checked only on the
  hand-built graphs, against lanelet2. A row on a town with adjacent lanes needs 133's go.
- Follow-up: #188, FollowTrajectory's route cost.
