# 208: the lane check maps a cloud by a pose 0.15 s newer than the cloud

**Status:** fixed 2026-11-29 in asv 3cf27b3 (tests 504580f), deps-only through acb
6cf79f9, aib c6058b7 and siw 0ea6517, after issue 180's (e1) and (b2) (133). **Severity:** low on
fixture_c6b, unmeasured where the road bends or crests. **Found:** 2026-11-29, 241, tracing
issue 207.

## What is wrong

asv's `lane_height_check` keeps the newest `/localization/kinematic_state` (`on_pose`) and maps
each concatenated cloud into the map by it. That pose is stamped about 0.15 s after the cloud
(0.15 s in every window measured on R180_B1, R180_NH1 and B2_N1). At 4.17 m/s the cloud lands
0.63 m ahead of where it was taken, less the EKF's own along-track error.

The node maps its published points back to base_link by the same pose, so the cloud that
obstacle_stop reads is not moved. What moves is everything the node looks up in the map:
- the lane mask: which lanelet a point lies on, and its lateral reach to the trajectory;
- the height reference, the map's max-filtered grid under the point;
- the hold's and the persistence's cells.

On c6b's flat straight none of these changes with 0.63 m. On a curve, a point near a lanelet's
edge can be judged on the wrong side of it; on a crest or a dip, against the wrong road height,
which can drop a real point or make a false one.

## How it was found

Issue 207's replays copied the node's pairing and placed the 15 cm rock at 100.17 to 100.33
against its placed near face at 99.827; mapped by the truth pose at the cloud's stamp it lies
at 99.83 to 99.84 (`stamprock207.py`, NAS `home/2026-11-29 issue 207 cause (241)/`).

## The fix

`PoseBuffer` keeps POSE_SPAN (1 s) of the EKF's poses and gives the pose at the cloud's stamp:
the position interpolated linearly, the orientation by slerp, the shorter way round. It never
extrapolates: a stamp past the newest pose takes the newest, one before the oldest the oldest.
The status reports `pose_age`, the cloud's stamp less the stamp of the pose used (0 when
interpolated). No parameter or launch change.

Tests first (504580f): the buffer's interpolation, the shorter way round, no extrapolation,
the oldest for an older stamp, its span and late poses sorted, an empty buffer; and the node,
given two poses 0.15 s apart, the newer 20 m off the road, and a cloud stamped at the older,
publishes the rock (today it does not) with pose_age 0.

## On replay

`replay208.py` replays each run's recorded clouds through the fixed script (3cf27b3) as
landed for issue 180 (min_points 2, persistence 3, the hold, the route reach), each cloud
mapped two ways: by the newest pose (today) and by the pose at its stamp (the fix). "In path"
is within 1.25 m of the trajectory, 1 to 30 m along it. `ages208.py` gives pose_age per
pairing from the stamps alone (p0 / p50 / p100, s).

| run | clouds | published, newest / stamp | in path, newest / stamp | pose_age, newest | pose_age, stamp |
|---|---|---|---|---|---|
| R180_NH1 | 493 | 46 / 47 | 46 / 47 | -0.15 / -0.15 / 0.85 | -0.15 / 0.0 / 0.85 |
| CL_NpC1 | 2362 | 23 / 23 | 0 / 0 | -0.15 / -0.15 / 0.85 | -0.15 / 0.0 / 0.85 |
| CL_NpC2 | 2362 | 44 / 47 | 0 / 0 | -0.15 / -0.15 / 0.85 | -0.15 / 0.0 / 0.85 |
| CL_NpH1 | 7510 | 0 / 0 | 0 / 0 | -0.15 / -0.15 / 3.85 | -0.15 / 0.0 / 3.85 |
| CL_NpH2 | 7441 | 0 / 0 | 0 / 0 | -0.15 / -0.15 / 2.75 | -0.15 / 0.0 / 2.75 |

R180_NH1's first publication on the 15 cm rock is the same under both: t 1014.7, the bumper
9.67 m from the near face, 4.17 m/s. Neither pairing publishes anything on the two Haruna
laps, crests and hairpins included, so the fix neither adds nor drops a detection on these
runs; what it changes is where the node looks the points up.

The tails are the start-up, the car standing. Each run's pose stream has one gap over 0.2 s,
right after the EKF's first poses (1.05 s on c6b, 4.05 s and 2.95 s on Haruna); the clouds in
it take the newest pose with a growing age. The negative tail is the few clouds stamped before
the buffer's oldest pose (the first, and briefly after the gap). Once the poses flow, the
stamp pairing's age is 0 for every cloud and the newest pairing's -0.15 s. Outputs:
`replay208_*.out`, `ages208.out`.

## Follow-ups

- |pose_age| > 0.1 s as "no fresh pose", unproposed; tails seen only at start-up, standing.
