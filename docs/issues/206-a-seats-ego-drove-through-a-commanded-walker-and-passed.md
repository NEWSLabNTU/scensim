# 206: a seats ego drove through a commanded walker and passed

**Status:** fixed in code and tests (092 E1b row 2; 133, 2026-11-28). The audit of earlier runs
is in progress. **Severity:** high. A run's verdict passed while the ego's box overlapped a
pedestrian's by up to 1.27 m, and nothing in the result said so. **Found:** 2026-11-28, 139, in
the K11c seats replay's lidar column (after issue 205's two fixes). The batch's own score
(`scensim.truth.closest` on each seats run's gap trace) put 13 of 14 runs at gaps of -0.23 to
-1.27 m to the walker. Their verdicts were 13 passed and 1 failed, and the failure was a
static-world contact, not the walker.

## What happens

A seats run's contacts come from one judge only, `physical_verdict`: the contact impulses the
world server reports (issue 189).

A walker commanded on the tick gate (092 K12: scensim.behaviour.seats through the world
server's command channel) is moved kinematically and reports no contact impulse on CARLA. The
ego's body and the walker pass through each other. SSv2's own collision condition is not in
the scenario, so its junit passes. `physical_verdict` sees no contact and passes too.

The batch scores the same records by the box-to-box gap. There a gap at or below 0 is a contact,
so the batch fails exactly these runs. The seats verdict and the batch's score measured
different things, and only the batch's measures the walker.

## The fix

`box_gap` is a built-in judge (`scensim.judges.box_gap`):
- **Measure:** the ego's smallest box-to-box gap to a pedestrian or a vehicle over the run's gap
  trace. That is `scensim.truth.closest`, which now takes `kinds`, the batch's own score, on
  the declared boxes at the entities' poses.
- **Verdict:** a gap at or below 0 fails the run, with a `collision.pedestrian` or
  `collision.vehicle` event and the gap, time and frame in the reason. No gap trace is an error.
- **When it runs:** after SSv2's verdict, whenever the run's attachments command an entity.
- **Where it lands:** its record goes to `judges/box_gap.json` beside the others.
- **No off switch.** A project judge named `box_gap` is refused: a car through a pedestrian
  fails, and that is not a policy choice (133).

Misc objects (the van) are not judged by it; `physical_verdict` covers their contacts as before.

On the 14 lidar runs, offline, it fails the 13 that overlap and passes record 1 (gap +0.46 m,
where the walker rejected the gap). That matches the batch's 14 failures on 13 records.

Tests (`test_box_gap.py`):
- the kinds filter;
- an overlap with a pedestrian fails;
- touching fails and a clear gap passes;
- a misc object is not judged;
- no trace is an error;
- the judge runs only when an entity is commanded;
- a project judge cannot take its name;
- run.py applies it.

## Audit

Earlier seats runs with a commanded entity that passed while their boxes met a pedestrian or a
vehicle: K10, the K12 exit sets and K11c. The audit reads each run's own gap trace, and the
corrections are listed in `092` with their runs. 243's K11c replay is also affected by issue
205's second half (its walkers drew their own thresholds).
