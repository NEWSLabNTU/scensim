# K2.3: the ego's route polyline along the lanes (`route_through`, 2026-12-10, 241)

133 assigned it on 2026-12-10, as the open item of [route-planner.md](route-planner.md) and
[assign-route.md](assign-route.md). The plan and the predictions below were fixed before any
code.

## What changes

The batch's route goal (`storyboard.RouteGoal`; batch-executor.md section 15) measures the
ego's progress along its route and the distance left. When the world adapter has
`route_through`, the route comes from it; otherwise the route is the chords through the ego
and its waypoints. No world implemented it, so every route was the chords. Through a junction
the chords cut the corner, so the progress and the distance left were measured on a line the
car does not drive.

`LaneletWorld.route_through(x, y, yaw, waypoints [N, W, 3], points)` gives, per slot:

- the ego and each waypoint matched to a lanelet (`lanelet_pose`, with its heading);
- each leg's lanelets from lanelet2's shortest path with lane changes (`lanelet_route`, the
  router of RelativeClearanceCondition and FollowTrajectory: `route_lc` on a map's export, the
  centre lines' lengths on a polyline world);
- the centre lines from the ego's s to the last waypoint's s; at a lane change the route moves
  across to the next lanelet where it is (the point projected onto it), which adds less than a
  lane width;
- the polyline resampled to `points` points evenly spaced by arc length.

Where a junction's lanelets overlap, a point matches more than one: lanelet_pose takes the
first, often the straight one, and a turn's waypoint then routes round the block (about 900 m
on Town01's i1, found by prediction 4). So the stops are matched jointly: every lanelet each
stop matches is a candidate, and the route is the shortest whole route over them, by dynamic
programming over the legs. A route's cost is the distance driven along the centre lines; a lane
change adds none (its jump, under a lane width, is in the polyline but not in the ranking).

The first fix matched each waypoint greedily, one leg at a time, to the lanelet nearest along
the lanes. 139's review (#282) found that a waypoint in a junction lanelet's first metres ties
between it and its sibling at the same cost, and the next leg then went round the block: 57 of
Town01's 72 turn paths, for example 149, 35397, 1159 at 754.6 m against 63.0 m. Prediction 4
had put its waypoint at s = 2.0, where i1 happens to pass. The 72-path sweep, with the waypoint
at s 0.5, 1 and 2, is now a test (prediction 4b). The greedy cost also counted the whole
length of a lanelet the route only crosses at a lane change, which could rank candidates
wrongly on a multi-lane map; the joint match ranks by the distance driven.

A slot keeps the chords, named, when the ego or a waypoint is on no lanelet, when two lanelets
have no route between them, when a leg goes backwards along one lanelet, or when a lane
change's projection misses. The polyline world (094 P2's track) is a LaneletWorld too, so it
gets the same route; on one straight lane that is the chords.

The interface changes from `route_through(x, y, waypoints [N, W, 2], points)`, which nothing
implemented, to take the ego's yaw and each waypoint's heading, because the lanelet match
needs them.

## Predictions (fixed before the code; `test_route_through.py`)

1. A straight lane with the ego on its centre line: the route equals the chords (1e-9 m).
2. An ego or a waypoint on no lanelet, or no route between their lanelets: the chords.
3. Town01's i1, where lanelet2 turns 33476, 37233, 9379 and the default followers go straight:
   every point is within 0.05 m of one of those centre lines. The route's length is the
   lanelets' lengths from the ego's s to the goal's within 0.5 m. Its ends are the ego and the
   goal within 0.05 m, and somewhere it is at least 1 m from the chords.
4. Two waypoints: the two legs joined, with the length their sum within 0.5 m.
   4b (added after 139's review, before the fix): on every Town01 turn path A, B, C (72), a
   waypoint on B at s 0.5, 1 and 2 and the goal on C: the length is A's, B's and C's from the
   ego's s to the goal's within 0.5 m.
5. A lane change on two parallel lanes: every point between the two centre lines, x never
   decreasing, and the length between the straight distance and that plus one lane width.
6. RouteGoal takes the world's route when the world has `route_through`. At the start the
   distance left is the route's length, more than the chords' through a bend.

## What reads the metrics

Changed: `obs["route"]["points"]`, `["progress"]` and `["remaining"]` for a route through a
junction or a bend. Not changed: `["to_goal"]` (the straight distance to the goal) and
`["goal_reached"]` (to_goal within the tolerance), so no verdict moves. In scensim, only
`test_storyboard.RouteGoal` reads these values, and it runs on a stand-in world without
`route_through`. No task, reward, outcome, sampler or fixed prediction reads progress or
remaining (searched 2026-12-10: scensim_batch, scensim_sampler, scensim, scensim_examples,
docs; czp's coop measures compute their own arc length on seats). No seats check (133): seats'
ego routes in Autoware, and only the batch's goal metric changes.
