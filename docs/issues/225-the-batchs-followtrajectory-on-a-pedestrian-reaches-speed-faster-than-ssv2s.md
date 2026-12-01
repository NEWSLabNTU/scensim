# 225: the batch's FollowTrajectory on a pedestrian reaches speed faster than SSv2's

**Status:** open (a record). **Severity:** medium: a walker on a timed trajectory is up to a second
ahead of SSv2's in the batch, so any condition on it can fire early. **Found:** 2026-12-01, 139,
checking 092's freespace replay pairing (133). Assigned: 139.

## What was measured

The run: `town01_pedestrian` on CARLA 0.9.16, host 118, scensim 0f8650e2,
2026-12-01T17-09-13_town01_pedestrian_r0. It was replayed in the batch with the seats ego
(`agreement_run.py --ego-from-truth`, S 249) at job-092-freespace 73640c43.

The walker `pedestrian_0` runs a FollowTrajectoryAction, `cross_north`: following mode
`position`, timing relative, vertices at times 0, 12, 40 and 52 s. The first leg is 8 m in 12 s,
0.667 m/s. It starts at SimulationTime > 1.

| | seats | batch |
|---|---|---|
| first step the walker moves | 23 | 21 (2 steps early) |
| lead over seats | - | grows to 0.693 m, then holds (about 1 s at 0.667 m/s) |
| by 77 s | - | 0.064 m |

Agreement over the run: max 0.693 m, rms 0.232 m. The ego and the two barriers are 0.0.

A 2-step early start alone would be 0.07 m. The rest of the 0.693 m comes from how fast the walker
gets up to the leg's speed: the batch's walker gets there sooner.

## Scope

092 K2.3 built and checked the FollowTrajectoryAction port against seats on vehicles only
(k23_follow_trajectory). The pedestrian's dynamics and its start, which tick and whether a
first-frame step, were not compared. SSv2 drives a pedestrian through its own behaviour tree,
with the pedestrian's behaviour parameters, not a vehicle's.

## Effect so far

092's freespace seats check. Of the five truth-value flips of its two freespace conditions,
three are on SSv2's documented pairing (224). The two that come from the walker's lateral position,
lateral < 0.3 at 13.10 and 78.50, are about 1 s early in the batch. Freespace's test keeps those
two as expected failures citing this issue; they come off when it is fixed.

## To do

1. Read SSv2's pedestrian path: the FollowTrajectory on a pedestrian, its behaviour parameters,
   the start tick. Predict the walker's first frames and its speed-up from that reading, then
   compare with this run's trace.
2. Port the difference. The test is this run's walker trace, within 5 cm every frame, and
   freespace's two marked flips passing.
