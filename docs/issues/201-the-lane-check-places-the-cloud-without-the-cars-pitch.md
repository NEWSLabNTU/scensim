# 201: the lane check places the lidar cloud without the car's pitch and roll

**Status:** fixed 2026-11-28 in asv dd389bc7 (the test 8fdbe7c first; "The fix"
below); a residual, the EKF's pitch lag, is left to issue 180's clean lap. Before that: open;
plan only (241, 2026-11-28, for 133). **Severity:** high for any road with a
grade: the check marks the road itself as an obstacle, and obstacle_stop stops for it. On a flat
road it shows only while the car pitches (a hard stop). **Found:** 2026-11-28, 241, writing issue
180's clean-lap brief: reading `obstacle_points`, then the step B v2 records.

## What happens

`lane_height_check` (asv `autoware_sim_profile/scripts/lane_height_check`, issue 180's I2) takes
the raw cloud in `base_link` and places it in the map with the EKF's x, y, z and **yaw only**
(`on_pose` keeps `(x, y, z, yaw)`; `obstacle_points` rotates by yaw and adds z). `base_link`
tilts with the car. With the car pitched nose-down by theta (ROS pitch positive), a road return
r ahead of base_link is placed about r * sin(theta) above where it is. The reference is the map's
road at that xy, so the return is an obstacle point once r * sin(theta) > h (0.098 m on the Model
3): beyond 0.098 / sin(theta) ahead. Nose-up, a real obstacle must stand r * sin(theta) higher
before it counts. Roll does the same across the lane.

| nose-down pitch | road counted as obstacle from |
|---|---|
| 0.19 deg | 30 m (the check's far limit) |
| 0.56 deg | 10 m |
| 1.12 deg | 5 m |
| 3.6 deg (haruna_down's median) | 1.6 m (the check starts at 1 m) |

**Seen in step B v2's records** (fixture_c6b, flat; N1, `pitch180.py`, NAS `home/2026-11-28 issue
180 step B v2 reading (241)/`): as the car settled at its emergency stop, the truth's pitch went
to +0.52 deg nose-down for about 0.2 s. The node's obstacle points went from 66 (the boulder)
to 709 and 836 in 14 to 15 detections, and one frame published 836 points to obstacle_stop: road
beyond about 11 m. The car was already stopping for the boulder, so nothing changed here.

**On Haruna** (118's issue 195 H runs on the rebuilt map, rb1 and rb2): haruna_down falls 87 m
in 1468 m, and the truth's pitch while moving is 0.46 to 4.82 deg nose-down (p1 to p99), median
3.54, beyond 1.12 deg 98.3 % of the time. The EKF agrees within 0.094 deg (p99). So with the
check on, nearly every road return from about 1.6 m ahead to 30 m is an obstacle point, for
nearly the whole course. (Corrected 2026-11-28: the first figures, 2.50 to 4.54, median 3.59 and
0.09, took the trace's vx for the speed. vx is the map frame's component, so they counted only
the frames heading +x.)

**Why the test missed it.** `test_a_grade_and_a_crown_are_not_obstacles` feeds a cloud that
already follows the 10 % grade, with the pose level: a car standing level on a sloped road,
which cannot happen. A real car on that grade pitches with it, and its lidar sees the road
ahead about level.

## The plan (for 133; nothing run)

1. A test first, failing today: the same 10 % grade with the car pitched on it (the cloud the
   lidar would give, in base_link, and the pose's quaternion with the pitch): no obstacle point;
   the 15 cm rock on that grade still one. The same for a roll on a cross slope.
2. The fix: keep the EKF's full orientation in `on_pose` and place the cloud with the full
   rotation (a 3 x 3 matrix from the quaternion; numpy only, as the node is).
3. Step B v2's N arm on fixture_c6b is unaffected in its outcome (flat road; the stop was
   already decided), so it stands. Issue 180's clean-lap brief runs N with the fix.

## The fix (241, 2026-11-28; asv dd389bc7, the test 8fdbe7c first)

The node keeps the EKF's quaternion and places the cloud by the whole rotation, both into the
map and back to base_link (`to_map`, `to_base_link`; numpy only). Before its first pose it
publishes `{"pose": false, "points": n}` (issue 180's P8). asv `just check` passes (94 tests).

**Replayed on step B v2's N1** (`replay201.py`, NAS `home/2026-11-28 issue 180 step B v2 reading
(241)/`): N1's raw clouds at its stop (sim 1026 to 1029), with the 3-frame persistence.
- Placed by yaw only, the replay matches the live node: 709, 1031 and 836 obstacle points, and
  757 published off the boulder (the 836 less the boulder's 79).
- Placed by the whole rotation: 0 published off the boulder.

**A residual, for C2's clean lap (133).** Two frames still hold 337 and 356 points. The EKF's
pitch lags the truth's quick settle: 0.15 deg against 0.52 deg at sim 1027.40. The 3-frame
rule drops them today, because they are 2 frames. Haruna's bumps could pitch the car faster
and more often than a flat stop does. Issue 180's clean lap (C2) is the test.
