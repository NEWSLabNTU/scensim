# 196: a lidar scan on Isaac is stamped about 30 ms after the pose it was rendered from

> **On GitHub:** [#46](https://github.com/NEWSLabNTU/scensim/issues/46) since the cutover (2026-12-03). This file is history (doc-196); findings go there as comments.

**Where it ends (2026-12-01): open, measured, not fixed.** The default stays 60 Hz with 8 PhysX vehicle substeps (7ce607b8); 40 Hz with 12 substeps failed V1b and D1. The lidar's lag behind its pose, about 34 ms at 60 Hz, is lived with, as the user chose: measured, not corrected. `frame_end_pose` was **removed, unproven** (aib a692c3f0, pinned here with scensim_isaac_world 75eab14b): one run of five removed the lag and it did not repeat (the reproduction, below); a lidar naming the key is refused. The history below is kept as it was written.

**Status:** open, in diagnosis (2026-11-28): the stamp and the reported sensor pose are right and the lag is in the points; it is (n - 1) substeps at c170's targets and depends on azimuth on full scans (the diagnosis section, last). L2 (aib dda18ad, the stamp back-dated (n - 1) substeps) made NDT drift +1.7 % of the distance and was reverted (L2r, aib 757fb53); L2b failed B1 and stays off main. **Severity:** medium. Localization sits behind the car by
the lag times the speed: -0.29 to -0.35 m at 11 m/s on fixture_c170, -0.05 to -0.15 m at
Haruna's 1 to 5 m/s, in NDT and the EKF alike. **Found:** issue 170 step 4's speed split
(fixture_c170 R1 to R3), and pooled on Haruna's 18 runs, 2026-11-27.

## What happens

On a straight, level road with nothing else to explain it, NDT's and the EKF's along error
against the truth grows with the truth's speed in every 1 m/s bin, from about 0 at 1.5 m/s to
-0.29 / -0.35 / -0.30 m at 11.5 m/s (`speed170.py`). A line a + b v over the bins:

| run | NDT tau | NDT a | EKF tau | EKF a |
|---|---|---|---|---|
| R1 (east) | 30.1 ms | +0.029 m | 29.1 ms | +0.015 m |
| R2 (west) | 36.9 ms | +0.060 m | 36.8 ms | +0.059 m |
| R3 (east) | 32.9 ms | +0.083 m | 35.0 ms | +0.094 m |
| Haruna, 18 runs pooled, 2.5 to 4.5 m/s | | | about 29 ms | about +0.13 m |

A scan whose stamp is later than the pose it was rendered from by tau places NDT's pose, at
that stamp, where the car was tau earlier: -v tau along, nothing across on a straight. NDT has
it, so the scan's time is wrong, not the EKF's.

## Why, from aib's code (not yet confirmed)

Each frame (0.05 s) the lidar prim is put at its pose at each substep's end (`before_substep`,
`_pose_after`), the last substep renders, and the host publishes with `stamp` = the frame's end.
The annotator's data is `latency_frames` (2) renders old when read, so the cloud takes the stamp
saved 2 frames back (`Lidar.publish`, `_msg`): the end of the frame it was rendered in. aib's
own note says the RTX lidar renders a revolution from one pose. If that pose were the frame's
end, tau would be 0; if the delay count were off by whole frames, tau would be 50 or 100 ms
(-0.56 or -1.1 m at 11 m/s). It is neither: 30 to 37 ms, about 0.6 to 0.75 of a frame, and
about the same on Haruna, whose frames ran up to 45 % slower in wall time (51 to 73 ms against
50). So it looks fixed in simulation time, a fraction of the step, not set by load.

Candidates: the RTX lidar takes its pose from part way through the frame (the prim's pose as the
renderer last saw it, or the motion it interpolates for a rotary sensor), or it fires the
revolution over the frame (its per-point `timestamp`, which aib reads only for the
`xyzircaedt` format; the Tesla rig's `xyzirc` drops it) and the stamp is its end.

## The plan (no code)

1. **Measure the annotator's own times** (aib's runner, no Autoware, CPU and the card): for each
   published scan, the annotator's per-point `timestamp` (min, median, max) against the stamp
   aib gives it and the frame's substep times, on the Tesla rig at a constant 10 m/s on
   fixture_c170. *Prediction:* the points' median time is 25 to 40 ms before the stamp (the
   lag seen); if instead the times end at the stamp and start 50 ms before, the revolution is
   fired over the frame and its middle is the pose's time.
2. **A static check of the pose:** the same run, the scan's points against fixture_c170's
   geometry at the stamp and at stamp less tau (the road's edges at a known x along the drive):
   the fit is best at stamp less tau if step 1 is right.
3. **The fix, chosen by what 1 and 2 show:** stamp each scan at the time its points were taken
   (the annotator's median, or its first point with per-point times and the distortion corrector,
   as on a real vehicle), or put the prim at the pose that matches the stamp. A test first in
   aib (the stamp against the annotator's times, on recorded annotator data).
4. **The live check:** fixture_c170 R1 to R3 again; the speed split's tau under 5 ms and the
   along error at 11 m/s under 0.05 m.

Issue 170's across error (c = +0.19 m, car-fixed) is not this: a lag gives no across error on a
straight. That stays in 170.

## Step 1: the annotator's times against aib's stamp (243, 2026-11-27, before the run)

Approved by 133 as a measurement only, no fix. aib's runner (`python -m aib.runner`), no
Autoware, the car standing on fixture_c170 (timing does not need motion), headless, about 20 s
of sim time, 20 Hz frames, the install the runs used (wt-170, fcc01e50). The Tesla rig unchanged
but for one override in the ego config: `sensors: {top: {isaac: {point_format: xyzircaedt,
motion_distortion: false}}}`, so each cloud carries the annotator's per-point times
(`time_stamp`, ns after the header) and its header is the annotator's first point (`point_times`,
`ros.stamp(t0 + to_sim)`), and nothing is distorted. A subscriber logs per scan the header, the
offsets' min / median / max, and the last `/clock` before it.

The frame the scan was rendered in, by aib's code: a cloud built at frame j's `publish` is sent at
frame j+1's, after `/clock` = E(j+1) (the frame's end); it holds the render of frame j - 2
(`latency_frames` 2). So the render frame's end is E_r = clock at receipt - 3 x 0.05 s, and in the
runs' format (`xyzirc`) that is the stamp the scan would have had.

*Predictions:*
- P1: the offsets span one revolution: max 45 to 50 ms (OS1 at 20 Hz), median about 25 ms.
- P2: the revolution is fired over the render frame: its first point t0 = E_r - 50 ms (within
  5 ms), its median E_r - 25 ms. Then the runs' stamp (E_r) is 25 ms after the points' median
  time, the size of L1/2.
- P3, the comparison with the runs' tau (30 to 37 ms): if E_r less the points' median is 30 to
  37 ms, the points' times are the lag, and stamping a scan at its points' median time would
  remove it. If it is 25 ms (P2) the points' times explain most of it and the rest (5 to 12 ms)
  is elsewhere (the pose the render takes). If the offsets are all 0 (P1 fails), RTX renders the
  revolution at one instant and the annotator's times say nothing of the lag; step 2 (the
  geometry) then has to.

## Step 1's result (243, 2026-11-27)

Ran 09:02:59 to 09:03:34 on host 243 (21.6 GB free on the card), `run196.sh`, the runner exited 0
after 40 s of sim time; 739 scans logged (`/var/tmp/aeon/196/scans.jsonl`). The runner's log has
one `ModuleNotFoundError: No module named 'em'` traceback (a ROS message import at start; the
runner went on). The runner steps 20 Hz frames in three physics substeps of 1/60 s (its default
`--physics-dt`), not the world server's split.

- **P1 held.** Every scan's offsets run 0 to 49.977 ms, median 24.37 ms: one revolution at 20 Hz.
- **P2 FAILED, and the other way.** Each cloud arrives 133.3 ms after its first point (`/clock`
  at receipt less the header, every scan). aib's own first-scan log says the same: "first at
  world 0.200 s (clock 0.283 s)", the first point 83.3 ms before the frame the cloud was built
  in. The runs' format stamps a scan at that frame less 2 frames (100 ms): so that stamp falls
  **16.7 ms before** the first point and 41 ms before the points' median, where P2 predicted 50
  ms and 25 ms after.
- **P3:** if the points' times were the time of the pose the scan was rendered from, a stamp
  before them would put localization *ahead* of the car; the runs have it 30 to 37 ms *behind*.
  So the annotator's per-point times are not the render pose's time, and stamping a scan at its
  points' median would move the stamp the wrong way (later, by 41 ms). They do not explain the
  lag. The 16.7 ms is exactly one of this runner's substeps, so the annotator's clock and aib's
  differ by a substep here at least; under the world server (its own substeps) that offset may
  differ.
- *So:* step 1 cannot locate the lag; step 2 (the scan's geometry against the fixture at the
  stamp and around it, while moving) has to, as planned. Nothing changed in code.

## Step 2: where a scan's points put a fixed target, while moving (243, 2026-11-27, before the run)

Approved by 133 as a measurement only. On the straight nothing lies along the road for the lidar
to range against, so the probe adds targets: R1's scenario (`fixture_c170_down_hold.xosc`, the
full stack as the runs, the Tesla, `max_velocity` 11.11) with two parked `tesla_model3` entities
off the road, at (60, -6.0) and (540, -6.0), heading 0, z 0 (2 m beyond the road's 4.0 m edge,
outside every lanelet), so their rear faces look at the ego as it comes. The raw cloud
(`/sensing/lidar/top/pointcloud_before_sync`, the runs' `xyzirc`) is recorded with everything
the runs recorded; the testbench's only other change.

*The measure.* Each scan's points, through the recorded `/tf_static` (top to base_link) and the
truth's pose (the gap trace's `sim_pose`, interpolated) at the scan's stamp, into the map. A
target's rear face is the points within 0.15 m of the nearest point in x, in a box around the
target; X(stamp) is their median x. Points rendered from the sensor at time t_r and placed with
the pose at the stamp land at the true face plus v (stamp - t_r) in x. So with X_0 the face's x
measured while the ego stands at the start (v = 0, no time dependence),
tau = (X(stamp) - X_0) / v for each moving scan, the target at x 60 from the start's
acceleration, the one at x 540 at cruise and in the braking.

*Predictions:*
- Q1: tau from the faces is 30 to 37 ms (the speed split's), constant with v: the scan's stamp
  is that much later than the pose it was rendered from, and the lag is in the cloud's stamp.
- Q2, the alternative: tau from the faces under 5 ms. Then the cloud's stamp is right, and the
  along error the runs show comes from the other side of the comparison: the truth (the gap
  trace's `sim_pose` stamped 30 to 37 ms early for the pose it holds) or from NDT and the EKF
  after the scan.
- Q3: the same tau at x 60 (accelerating, 1 to 8 m/s) and x 540 (11 m/s and braking).

## Step 2's result (243, 2026-11-27)

Run `2026-11-27T09-38-02_fixture_c170_targets_r0` on host 243 (fcc01e50's install), passed; the
raw cloud recorded (2.5 GB). A first attempt refused at the preprocessor (my scenario: the
targets' catalog reference lacked its parameter assignments) and ran nothing. `face196.py`,
`/var/tmp/aeon/170/g1b/face196.json`.

- *The calibration:* standing (119 scans before the first motion), target_a's rear face is
  d = -0.915 m from its pose (spread -0.915 to -0.894 m).
- *target_a* (passed while accelerating, 1.0 to 8.5 m/s, 154 scans): **tau 34.3 ms** (p10 33.2,
  p90 38.5); by speed 34.6 (1 to 4 m/s), 34.4 (4 to 7), 34.0 ms (7 to 10).
- *target_b* (at cruise and braking, 8.0 to 11.1 m/s, 87 scans): **tau 33.7 ms** (p10 33.2,
  p90 34.9); 33.7 ms in both speed bins.
- **Q1 held:** 33.7 to 34.3 ms, inside the speed split's 30 to 37. **Q3 held:** the same at both
  targets and flat with speed (within 0.6 ms from 1 to 11 m/s). A scan's points are placed where
  the sensor was 34 ms before the scan's stamp.
- **Q2 as written was wrong, and is settled another way.** The faces compare the cloud's stamp
  with the truth's time, as the speed split did, so a truth stamped 34 ms early would look the
  same. The GNSS separates them: its pose is computed from aib's vehicle state at the frame it is
  published with, and its along error against the truth is +0.0273 m at every speed (sd 1.3 mm,
  R1 to R3), all of it gnss_poser's lever (170, the GNSS section). A 34 ms offset between aib's
  state and the truth would add 0.37 m at 11 m/s. So the truth and aib's state agree in time, and
  **the lag is in the cloud's stamp:** later than the pose the scan was rendered from by 34 ms.
- *A number to note, not a reading:* 34 ms is about two thirds of the 50 ms frame (33.3 ms), or
  two 1/60 s substeps; step 1 found the annotator's clock one 1/60 s substep off aib's under the
  runner. Which substep's pose the render takes is the open part, and is what a fix needs.

## Step 3: which substep's pose the render takes (243, 2026-11-27; from the code, a plan)

*The frame, from the code.* The world server steps physics at 1/60 s (`max_physics_dt`,
`world.set_simulation_dt`), so a 0.05 s frame is three substeps (`world.py`, `step`'s loop). Before
each substep every ego's `before_substep` runs, and the lidar's (`aib/isaac/sensors.py`) sets its
prim (`translate.Set`, `orient.Set`) to the pose the vehicle will have *after* that substep
(`_pose_after`: the last substep's body moved on at its velocities). Only the third substep's
`world.step` renders (`rendering = render and s == substeps - 1`). So just before the render the
prim holds the frame's end pose E, the time the scan is stamped with (2 frames later, `latency`).
If the render used it, tau would be 0.

*What the numbers say.* tau is 33.7 to 34.3 ms (step 2) and 30 to 37 ms (the speed split): two
substeps, 2/60 s = 33.3 ms. The pose that fits is the one set before the *first* substep, E less
two substeps: as if the renderer takes the prim's transform as it stood after the first write
since the last render, and the writes before substeps 2 and 3 reach it only at the next render.
Under the runner (also 1/60 s substeps) step 1 found the annotator's clock one substep off aib's,
another sign that the renderer's view of time and pose trails the USD writes. Not confirmed;
the code read here does not show where the renderer reads the transform.

*H (stated so it can fail):* the render takes the pose written before substep 1 of its frame, so
tau = (n - 1) x physics_dt for n substeps a frame.
- With physics_dt 1/40 (two substeps of 0.025 s): tau = 25 ms.
- With physics_dt 1/120 (six substeps): tau = 41.7 ms.
- *Not H:* tau stays near 34 ms whatever the substep (a fixed render latency in time), or
  scales with the frame, not the substep.

*The test (one run each, the targets scenario of step 2, the card guard; measurement only):*
the same `face196.py` reading at two physics steps. The world server's physics step comes from
the bridge's Hello (`max_physics_dt`); how a run sets it (a stack argument or the bridge's config)
is checked before the predictions are committed.

*Fix options for after the test (not now):*
- stamp a scan at the time of the pose it was rendered from (E less (n - 1) substeps), if H holds:
  one line in aib, exact for any n;
- or write the prim once a frame, before the first substep, at the frame's end pose (predicted
  over the frame), so the pose the render takes is the stamp's;
- or have the renderer see each write (a USD to Fabric sync before the render), if the render's
  read is the cause; the costliest and the least sure.

## Step 3: how a run sets the physics step, and the runs (243, 2026-11-27, before any run)

*How it is set.* A testbench's `isaac: {physics_hz: N}` (scensim `world.py`, ISAAC_KEYS) goes to
the Isaac world server as `--physics-hz`; the world sets `physics_dt = 1 / N` and announces it
in Hello as `max_physics_dt`; the bridge splits each 0.05 s SSv2 frame into the fewest substeps
of at most that (`physics_steps`, `scenario_world_bridge/src/backend/remote/mod.rs`:
n = ceil(0.05 N), dt = 0.05 / n). So 60 Hz is 3 x 1/60 s (step 2), 40 Hz 2 x 0.025 s, 120 Hz
6 x 1/120 s. The render stays on the last substep and the frame stays 0.05 s.

*The runs.* Step 2's targets testbench (`170/proj`, `fixture_c170_targets.xosc`, the Tesla,
`max_velocity` 11.11, the raw cloud recorded) three times, changed only in `isaac.physics_hz`:
60 (a control: main has moved aib and the Isaac world server since step 2's fcc01e50 build), 40,
120. On 118's GPU0 (133's offer), from main's code, both workspaces built from a clean
environment. Package: NAS `home/2026-11-27 issue 196 step 3 (243)` (three projects, the fixture
copied into each, `face196.py`, SHA256SUMS). Read with `face196.py <run dir>`, as step 2.

*Predictions* (tau from the faces, median over each target's moving scans):
- S0, 60 Hz on main: 33 to 35 ms at both targets (step 2's 33.7 and 34.3); else stop: the build
  moved the lag, and the other two runs would not read against step 2.
- H (above): 40 Hz gives 25 ms (24 to 27), 120 Hz 41.7 ms (40 to 44), flat with speed.
- Not H, a fixed render latency in time: about 34 ms at both rates.
- Not H, two substeps whatever their length: 50 ms at 40 Hz, 16.7 ms at 120 Hz.
- At 40 Hz the car's own dynamics take a coarser step; the run may drive differently, which does
  not touch tau (the faces divide by the truth's speed). A run that errors at the world server
  or the vehicle at 40 or 120 Hz is a result, reported as it stands, not retried with changes.

## Step 3's result (118's runs, 2026-11-27; read by 243)

Three runs on 118's GPU0, main 53b76a47's code (37402fd2 is docs only over it), each passed with
exit 0 and no guard stop: 60 Hz at 10:41, 40 Hz at 10:44, 120 Hz at 10:47. `face196.py`; tau in
ms as median (p10, p90), by speed bin, n scans:

| physics | n substeps | (n - 1) dt | target_a | target_b | face d (m) |
|---|---|---|---|---|---|
| 60 Hz | 3 | 33.3 | 34.4 (32.1, 36.4); 34.2 / 34.7 / 34.2; 154 | 33.6 (33.2, 34.7); 33.7 / 33.6; 87 | -0.9148 |
| 40 Hz | 2 | 25.0 | 26.1 (24.9, 29.5); 26.6 / 26.0 / 25.8; 150 | 25.6 (25.0, 26.4); 25.6 / 25.6; 88 | -0.9166 |
| 120 Hz | 6 | 41.7 | 42.7 (41.4, 45.5); 43.7 / 42.7 / 42.1; 153 | 42.2 (41.7, 43.3); 42.2 / 42.3; 86 | -0.9168 |

Speed bins: target_a 1 to 4, 4 to 7, 7 to 10 m/s; target_b 7 to 10, 10 to 13 m/s. The car
started moving at 7.10, 6.55 and 8.50 s.

- S0 held: 60 Hz on main reads 34.4 and 33.6 ms, as step 2 (34.3 and 33.7).
- H held: 40 Hz 25.6 to 26.1 ms (predicted 24 to 27), 120 Hz 42.2 to 42.7 ms (40 to 44), flat
  with speed at every rate.
- Both alternatives fail: a fixed latency would read about 34 ms at all three; two substeps would
  read 50 and 16.7 ms.
- Each rate reads 0.5 to 1.1 ms above (n - 1) dt, about 0.8 ms on average, the same at all three:
  a constant left over after the substeps, not a part of H.

So the render takes the lidar prim's pose as written before the first substep of its frame, and
a scan stamped at the frame's end is (n - 1) x physics_dt late. Step 1's one-substep offset of the
annotator's clock under the runner fits the same picture. The fix options above stand; the first
(stamp the scan at the frame's end less (n - 1) substeps) is now exact for any physics rate, with
about 0.8 ms left to explain. Logs: NAS `autoveh/logs/2026 SSv2 on CARLA/2026-11-27 issue 196 step 3
(118)` (run dirs without the raw bags, face196's JSON and rows per run, provenance; the bags
stay on 118, `runs_on_118.txt`).

## The fix (batch L, L2): the scan stamped at the pose it was rendered from (243, 2026-11-27, a plan, before any code)

Of the three options above, the first: aib stamps a scan with the time of the pose the render
took, the frame's end less (n - 1) substeps, which step 3 showed exact at 40, 60 and 120 Hz.
The second (one prim write a frame, at a predicted end pose) changes what the render sees and
needs its own measurement; the third depends on the renderer. The first changes only the stamp.

*The change, in aib's `Lidar` (`aib/isaac/sensors.py`).*
- `before_substep` keeps the world clock at the end of the frame's first substep (the pose
  written before it is the one the render takes).
- `publish` records, for the frame just stepped, its stamp less the clock from that first
  substep's end to the frame's end, `(n - 1) dt`: `ros.stamp(sim_time - (clock - first))`, in
  place of the frame's end. A scan read `latency` frames later goes out with it, as now.
- Motion distortion's reference (`t_ref`, the pose the revolution was rendered from) moves the
  same `(n - 1) dt` back, so a point's correction starts from the pose the render used.
- The per-point-time path (`point_times`, `xyzircaedt`) takes its stamp from the annotator's own
  timestamps, which step 1 found one substep off aib's clock under the runner. It is left as it
  is in L2 and named in L3's reading; the Tesla rig scensim runs publishes `xyzirc`, the path
  changed here.
- No setting keeps the old stamp: the old stamp was wrong (no shims).

*Tests first (aib, its fake kit):* a frame of n substeps of dt stamps its scan at the frame's end
less (n - 1) dt for n = 2, 3, 6; the first frame after a teleport (no last body) does the same;
the stamp a scan goes out with is its render frame's, `latency` frames on; motion distortion's
reference moves with it.

*Predictions for L3* (after L1 and L2, the same targets scenario and `face196.py` as step 3):
- tau from the faces under 2 ms at 40, 60 and 120 Hz (step 3's 0.5 to 1.1 ms residual may stay);
- the drive's along error on fixture_c170 at 10 to 12 m/s within 0.05 m of zero (the baseline
  N4: -0.39 m), on the rebuilt and the old map alike;
- NDT's NVTL during the drive no lower than the baseline's (the stamp no longer pairs a scan
  with a pose 34 ms off).

## L3's F: the fix against step 3, and a 40 Hz A/B (243, 2026-11-27; the A/B's predictions before its runs)

*F's results* (118's runs on b1700191, L2's pins: aib dda18ad; `fixture_c170_targets` and, for
120 Hz, `fixture_c170_targets_pass`; `face196.py` unedited; tau in ms, median, target_a /
target_b): 60 Hz +1.0 / +0.6, 120 Hz +1.1 / +0.6, 40 Hz -24.0 / -24.3. L3's P4 (under 2 ms at all
three) holds at 60 and 120 Hz and fails at 40 Hz. Runs on NAS `autoveh/logs/2026 SSv2 on
CARLA/2026-11-27 issue 195 L3 (118)/runs/` (F40b `2026-11-27T14-15-24`, F60 `14-27-33`, F120b
`15-06-04`).

*What the 40 Hz run shows.* Its scans' stamps sit at .025 and .075 s (12072 of 12072 steps 50.0
ms), against .000 and .050 in step 3's 40 Hz run (2203 of 2203): L2 moved each stamp back one 25
ms substep, as designed. A stamp 25 ms earlier turns step 3's +25.6 ms into about +0.6, not
-24. So between step 3's run (main 53b76a47, aib before L1) and F40b, the pose the 40 Hz render
took also moved, by about one substep, and not through the stamp. At 60 and 120 Hz nothing of
the kind shows (the residuals match step 3's 0.5 to 1.1 ms).

*The A/B.* 118's GPU0, back to back on one host and stack configuration, at 40 Hz,
`fixture_c170_targets_pass` (sha256 ee7f4249): A on eb741eda (the pins before L2: aib ca600c4),
B on b1700191 (aib dda18ad). Only L2 differs. Each run also logs, from a debug patch applied
alike to both builds' world server (its diff and sha256 recorded, not landed), per frame for
the first 200 frames and every 100th after: the substep count n, dt, the frame's start time
and the end of its first substep, and on which substep the render was asked for.

*Predictions.*
- AB0: both runs step n = 2, dt = 0.025 s, the render on the second substep, in every logged
  frame.
- AB1, if L2 is the only change: A reads tau +24 to +27 ms (step 3's), B -1 to +2 ms; F40b's
  -24 was then a property of that run or stack, not of L2, and B says which.
- AB2, the alternative: A reads about 0 ms and B about -25 ms. Then the 40 Hz render's pose
  moved by one substep between 53b76a47 and eb741eda, independently of L2, and L2's
  (n - 1) dt overcorrects at 40 Hz on current code. The substep log (AB0) then says whether
  the scheduling changed or the render did.
- If AB0 fails (n or the render substep differ from the above), that is the finding, whichever
  of AB1 and AB2 holds.

## The 40 Hz A/B: results (118's runs, 2026-11-27 15:36 to 15:41; tables by 243)

Both on 118's GPU0, back to back, `fixture_c170_targets_pass` (ee7f4249), physics_hz 40, map A
(9cc1a29f), /clock recorded, each build from a clean environment at its SHA, with
`ab196_debug_patch.py` (sha256 97ce5ce2; world.py 782d17fe patched to 864a2416, removed after
each run; recorded in each run's provenance).

| run | build | result | target_a tau (ms) | target_b tau (ms) | lidar stamps | stamp less the /clock before it |
|---|---|---|---|---|---|---|
| A `2026-11-27T15-37-17` (retry; `15-36-53` refused at the start) | eb741eda (aib ca600c4) | passed | +1.2 (0.1, 4.7); n 150 | +0.5 (0.0, 1.5); n 87 | on the frame grid | -150 ms |
| B `15-40-10`, retry `15-40-33` | b1700191 (aib dda18ad) | both refused at the start (pre-L1b GNSS) | none: the ego never moved | none | 25 ms off the grid | -175 ms |

The substep log: every logged frame of both runs (212 and 203 lines) steps n 2, dt 0.025 s, the
render on the second substep, except frame 1 (no render).

*Against the predictions.* AB0 holds. AB1 fails: A reads +1.2 ms, not +24 to +27. AB2's half that
can be read holds (A about 0); B gave no tau. Between step 3's build (53b76a47: aib 4c6b144,
siw 542cfae) and A's (eb741eda: aib ca600c4, siw 95e7fb4) the only aib and siw commits are A9's
GNSS error (ca600c4, and siw's pin of it), which does not touch the lidar or the render. So the
same 40 Hz schedule (n 2, render on the second substep) gave a 25 ms lag in step 3's run and none
in A's and in F40b's (whose -24 ms under L2 is L2's 25 ms with no lag to remove).

*Reading (243).* At 40 Hz the render's pose differs between runs on the same code: the pose
written before the frame's first substep in step 3, before its second (the frame's end) in A and
F40b. At 60 and 120 Hz every run so far took the first substep's (step 2, step 3, F60 and F120
under L2 at +1 ms). Not shown: what picks it per run. If it is a per-run phase, a stamp that
assumes (n - 1) dt is right only in the runs that took the first substep's pose, and the stamp
should come from the pose the render actually took (the annotator's `info` transform, issue
172's observable) rather than from the schedule.

## The 40 Hz repeat: plan and predictions (243, before any run)

Pre-L2 build (eb741eda) so that a run's tau is its render lag itself, the same scenario and
patch as the A/B, on 118's GPU0, a fresh stack each: six runs at 40 Hz and four at 60 Hz,
in the order 40, 40, 60, 40, 40, 60, 40, 60, 40, 60. Each run's tau, stamp phase and substep log
are read as above.

*Predictions.*
- R1, if the 40 Hz lag is a per-run phase: the six 40 Hz runs split between about 0 and about
  +25 ms (each within 3 ms of one of the two), at least one of each.
- R2, if it is not (step 3's +25.6 the odd one out): all six read within 3 ms of 0.
- R3: the four 60 Hz runs each read within 3 ms of +33.3 ms (no second mode at 60 Hz).

The default physics rate is 60 Hz (`physics_hz`, the world server's), where L2 holds (F60 +1.0
and +0.6 ms); the 40 Hz case does not block L3, which runs at the default. Each repeat run also
records, if the annotator gives it, the pose the render took (its `info` transform), so each
frame's render pose can be timed against the stamp L2 assigns: the basis of a stamp taken from
the render itself.

## The repeat: results (118's runs, 2026-11-27 15:49 to 16:24; tables by 243)

Ten counted runs on 118's GPU0, eb741eda (before L2: aib ca600c4, siw 95e7fb4), a fresh stack
each, `fixture_c170_targets_pass` (ee7f4249), both run-only patches in every try
(`ab196_debug_patch.py` 97ce5ce2, `ab196_render_pose_patch.py` ce84795b; shas in each run's
provenance). S03 and S04 each needed a second try after a refused start. The render-pose patch
printed its pose without the 1000 s base the stamps carry (243's bug); 118 took it off offline
and kept the raw lines. Runs: NAS `autoveh/logs/2026 SSv2 on CARLA/2026-11-27 issue 195 L3
(118)/series/`.

| run | physics | tau target_a / target_b (ms) | first lidar stamp | stamp less the /clock before it | render pose's time less the stamp (above 1 m/s) |
|---|---|---|---|---|---|
| S01 | 40 Hz | +1.3 / +0.5 | 1000.10 | -150 ms | 0.0 ms (p10 0.0, p90 0.0) |
| S02 | 40 Hz | +26.3 / +25.6 | 1000.10 | -150 | 0.0 |
| S03 | 60 Hz | +34.4 / +33.8 | 1015.00 | -150 | 0.0 |
| S04 | 40 Hz | +1.2 / +0.5 | 1015.10 | -150 | 0.0 |
| S05 | 40 Hz | +1.2 / +0.6 | 1015.50 | -150 | 0.0 |
| S06 | 60 Hz | +34.2 / +33.9 | 1000.10 | -150 | 0.0 |
| S07 | 40 Hz | +26.2 / +25.6 | 1000.10 | -150 | 0.0 |
| S08 | 60 Hz | +34.2 / +33.8 | 1015.50 | -150 | 0.0 |
| S09 | 40 Hz | +26.2 / +25.5 | 1000.10 | -150 (16 scans -100) | 0.0 |
| S10 | 60 Hz | +34.3 / +33.8 | 1014.90 | -150 | 0.0 |

In every run the lidar's stamps step 50.0 ms on the frame grid; the substep log is the same in
every run of a rate (n 2, dt 0.025 s or n 3, dt 1/60 s, the render on the last substep); the
annotator's transform matched a pose of the lidar's track to 0.000 m.

*Against the predictions.* R1 holds: the six 40 Hz runs split three at +1.2 to +1.3 ms and three
at +25.5 to +26.3. R2 fails. R3 holds: the four 60 Hz runs read +33.8 to +34.4.

*Reading (243).*
- At 40 Hz the render's geometry comes from one of two poses per run, the frame's end (no lag) or
  the end of its first substep (25 ms), with the same schedule, code and stamps. At 60 Hz all
  runs so far took the first substep's (and at 120 Hz the two runs read so far). What picks
  the mode is per run and not seen here: not the stamp's phase (+1.2 and +26 both start at
  1000.10), not the substep schedule.
- The annotator's `transform` is the pose written last, before the render's substep, in every
  run, including those whose geometry is 26 or 34 ms older. It tells what was written, not what
  the rays were cast from, so a stamp taken from it would be wrong whenever there is a lag. The
  stamp-from-the-render idea is refuted.
- L2's stamp ((n - 1) dt back) is right in the runs that took the first substep's pose and wrong
  by (n - 1) dt in the others. At 60 Hz, the default, no run of the six so far (F60 and the
  repeat's four, step 2) has taken the end's pose; that is evidence, not a guarantee.

*What would make it independent of the mode (a plan for L2b, for 133).* Write the lidar's prim
once a frame, before the first substep, at the pose predicted for the frame's end, and leave it
during the substeps. Whichever substep's write the render picks up is then the same pose, and
the scan is stamped at the frame's end (L2's back-dating removed). The prediction error over a
frame is the car's acceleration's: 0.5 a t^2, about 4 mm at 3 m/s^2 over 50 ms, against 0.37 m
of lag at 11 m/s. This is the second of the three options in "The plan" above; it changes what
the render sees and needs its own measurement: tau within 2 ms at 40, 60 and 120 Hz, in every
run, over six runs at 40 Hz and three each at 60 and 120.

## L2 reverted (L2r): back-dating the stamp breaks the EKF and NDT loop (243, 2026-11-27)

*What L3 found.* With L2 (aib dda18ad: each scan stamped (n - 1) substeps before its frame's
end), NDT's along error grows with the distance driven, and the ego stops short of its goal. On
fixture_c170 at 60 Hz, NDT's along slope against x over the moving scans (118's `l3/along_x.py`,
from the records):

| run | build | map | NDT along slope | ends |
|---|---|---|---|---|
| S06 (the 40/60 Hz repeat) | eb741eda, before L2 | A 9cc1a29f | +0.01 % (flat at +0.69 m) | passed |
| F60 (L3's F) | b1700191, L2 | A | +1.74 % | 9.4 m short, timed out |
| T170_A1 | 2b53c5b5 | A | +1.67 % | 9.3 m short, timed out |
| T170_B1 | 2b53c5b5 | B 2658430d | +1.71 % | 9.5 m short, timed out |

In every run the EKF follows NDT within 0.2 m, the GNSS pose stays on the truth (under 0.06 m
moving), and the twist reads 0.99999 of the truth's speed. NDT's per-scan pull (result less
guess) is about zero (medians -0.4 to +0.4 mm): NDT accepts guesses that are already ahead, so
the drift is in what it is fed, not in the match. 1.67 % is 1/60: one 60 Hz substep's worth of
motion per second. The mechanism is not shown; a stamp that is not the frame's end, against the
EKF's own clock, is the lead.

*L2r* (aib 757fb53, `git revert dda18ad`; siw 54194da): the scan is stamped at its frame's end
again, with the known (n - 1) dt lag. 196 is open again: the lag is real, but moving the stamp
breaks the EKF and NDT loop. The candidate fix is L2b (above: the lidar prim written once a
frame at the frame's end pose, the stamp at the frame's end), to be measured against this drift
first, not only against the faces.

*The check run, predictions before it* (fixture_c170_down_hold120 on map A, after L2r is
pinned, on 118's GPU0):
- K0: the ego reaches the goal; the run passes.
- K1: NDT's along slope against x under 0.1 % of x over the moving scans.
- K2: NDT's along error constant along the road: its median over each 100 m of the drive
  within 0.15 m of the others. Its level is the start's along offset (the align's, pose-free
  since L1; S06 kept +0.69 m) less the old lag, about 0.37 m at 11.1 m/s.

## The L2r check run: results (118's run, 2026-11-27; read by 243)

`2026-11-27T22-20-17_fixture_c170_down_hold120_r0`, map A 9cc1a29f, scensim 23b65448 (aib
757fb53), on 118's GPU0; NAS `autoveh/logs/2026 SSv2 on CARLA/2026-11-27 issue 195 L3
(118)/runs/K_A-...`; the reading by 118's `l3/along_x.py`.

- K0 holds: the ego reached the goal (x 569.6), and the run passed.
- K1 holds: NDT's along slope +0.01 % of x over 1052 moving scans (x 28 to 561), against
  +1.67 to +1.74 % with L2.
- K2 holds as to the spread: the 100 m segment medians of NDT's along error are -0.201, -0.269,
  -0.250, -0.244, -0.238 and -0.143 m (the last the braking into the goal), within 0.126 m of
  each other. Its level misses: the moving median is -0.244 m, against the predicted -0.32 (the
  start's +0.054 less 0.37). The cruise middle (x 100 to 500) reads -0.24 to -0.27, the lag
  at the cruise speed; a prediction error of 0.08 m in the level, recorded as such.

The EKF follows NDT within 0.01 m, the GNSS pose stays within 0.025 m of the truth along, and
NDT's per-scan pull is about zero (median +0.1 mm). L2r removes the drift; the (n - 1) dt lag is
back, as expected.

## Why L2 drifted, from the EKF's code, and L2b: plan and predictions (243, 2026-11-27, before any code or run)

*The mechanism, as far as the code shows it.* Autoware 1.5.0's ekf_localizer (autoware_core,
`ekf_module.cpp`; the reference copy in `third_party/cuda_ndt_matcher/tests/comparison`) keeps
`extend_state_step` past states, one per prediction step. The profile runs it at
`predict_frequency` 20 Hz with `extend_state_step` 20 (`ekf_localizer.param.yaml`), so the
states lie 50 ms apart.
- An NDT pose is applied to one of them: the one whose accumulated delay is closest to
  `t_curr - stamp` (`find_closest_delay_time_index`). On an exact tie it takes the larger delay,
  the older state.
- The EKF's timer runs on the simulation clock, which advances once a frame, so its steps fall
  on the frame ends, every 50 ms. This is assumed from the clock, not checked; the EKF's own
  debug output would show it.
- With the scan stamped at its frame's end (L2r, and before L2), a scan's delay is a whole
  number of steps, and each pose goes to the state of its own time.
- With L2's stamp, (n - 1) dt before the frame's end, the delay is k x 50 ms + (n - 1) dt, and
  the nearest state is off by delta = 50 ms - (n - 1) dt:
  - 16.7 ms at 60 Hz, 33.3 ms back;
  - 8.3 ms at 120 Hz, 41.7 ms back;
  - an exact tie at 40 Hz (25 ms back), resolved to the older state, so +25 ms, unless rounding
    breaks the tie the other way.
- In every case the pose is filed as older than it is. Its position is the car's at the stamp,
  but the EKF compares it with its own state delta earlier, when the car was v x delta behind.
  So the update pulls the estimate forward by about K v delta at each scan, for an effective
  gain K.
- NDT gives no restoring pull along a straight: its per-scan pull was about 0 in every L2 run
  (NDT accepts a guess that is already ahead, the flat along-road score this issue and 195 saw).
  So the lead accumulates. Its slope against distance is the scan rate times K delta, and at
  10 scans a second, 10 K delta.
- F60's +1.74 % with delta 16.7 ms gives K about 0.10, the only number fitted.
- This also explains why L2r's frame-end stamp shows no drift (+0.01 %). It predicts the other
  physics rates, below.

What the code does not settle: K itself (the Kalman gain with the profile's covariances and
`pose_smoothing_steps` 2), and whether a featured road (Haruna) restores some of the lead.

*The general point.* A pose stamped at a fixed phase against the EKF's 50 ms grid is
mis-filed by the same amount at every scan. A real car's lidar and EKF clocks are not locked,
so the phase wanders and the error averages out. In a simulation that locks them, it
accumulates. Any stamp scensim publishes for the EKF should therefore sit on the frame grid,
or the EKF's step should be fine against the offset. It is noted here; no change is planned for
it beyond L2b.

*M, a check of the mechanism from records already on the NAS (no runs).* 118's `along_x.py` on
L3's F runs, which ran with L2 at 120 and 40 Hz (F120b `2026-11-27T15-06-04`, F40b
`14-15-24`):
- M1: F120b's NDT along slope is +0.7 to +1.0 % (delta 8.3 ms, half of F60's).
- M2: F40b's along slope is 2.2 to 3.0 % in size (delta 25 ms, 1.5 times F60's), and positive
  if the tie resolves as the code reads.
- M fails if F120b's slope is about F60's, or about 0, or if F40b's is under 1.5 %. Then the
  mechanism is something else, and L2b's check below matters all the more.
- If a run's drive is too short or too slow for a slope (the targets scenarios), that is
  recorded, and M rests on the other.

*L2b, the change (aib's `Lidar`, `aib/isaac/sensors.py`).* The lidar prim is written once a
frame, before the frame's first substep, at the pose predicted for the frame's end:
- `_pose_after` over the whole frame's dt, from the body's state at the frame's start;
- the writes before the later substeps are dropped.

Whichever write the render picks up is then the frame's end pose. The scan is stamped at the
frame's end, as now (L2r), on the EKF's grid. Motion distortion's reference stays at the
frame's end, `latency` frames back (as before L2). The prediction's error over a frame is the
car's acceleration's, 0.5 a T^2: about 4 mm at 3 m/s^2 over 50 ms, against the 0.24 to 0.37 m
lag.

The other sensors are not changed. Whether a camera prim has the same lag is a separate
question, left open. No setting keeps the per-substep writes (no shims).

*Tests first (aib's fake kit):*
- For n = 2, 3, 6 substeps, the prim's pose is set exactly once per frame, before substep 1, to
  the frame-end pose `_pose_after(frame_dt)` gives.
- The stamp is the frame's end.
- The first frame after a teleport writes the teleported pose's prediction.
- Motion distortion's reference is the frame's end, `latency` frames back.
- The warm-up frames write too.

*Predictions after L2b is pinned* (118's GPU0 or mine, after the current queue):
- B1, the faces: tau within 2 ms of 0 at 40, 60 and 120 Hz (`face196.py`, the targets
  scenarios). Six runs at 40 Hz, since its pose was bimodal per run, and three each at 60 and
  120. Every run, not the median of runs.
- B2, the lag gone: on fixture_c170_down_hold120, maps A and B, 2 runs each, the moving along
  median less the run's own start along offset is within 0.08 m of 0. Under L2r it was about
  -0.30 m (K2: -0.244 against a start of +0.054).
- B3, no drift: NDT's along slope under 0.1 % of x over the moving scans in each of those 4
  runs, as K1.
- B4: the 4 runs reach the goal and pass. The EKF follows NDT within 0.2 m. NDT's per-scan pull
  has a median under 1 mm.
- B5, the 40 Hz mode: the 40 Hz face runs show one mode, not two (step 3's bimodality came from
  which write the render took; with one write a frame there is one).
- If B1 holds and B3 fails, the drift has a cause other than M's, and L2b is not landed.

## M's result: the mis-filed stamp explains L2's drift at all three rates (243, 2026-11-27)

118's `along_x.py` (unedited, from the NAS copy) on L3's F runs, read-only from the NAS
records. The outputs and the script are on NAS `autoveh/logs/2026 SSv2 on CARLA/2026-11-27
issue 196 M (243)/`, with SHA256SUMS. No runs.

| run | physics | delta (predicted) | NDT along slope, moving | 100 m segment medians | per-scan pull, median | K = slope / (10 delta) |
|---|---|---|---|---|---|---|
| F60 (above) | 60 Hz | 16.7 ms | +1.74 % | | -0.4 mm | 0.104 |
| F120b | 120 Hz | 8.3 ms | +0.75 % (987 scans, x 28 to 542) | +0.17, +0.89, +1.83, +2.45, +3.15, +3.69 | -0.1 mm | 0.090 |
| F40b | 40 Hz | 25 ms | +2.55 % (1025 scans, x 28 to 548) | +0.81, +3.13, +5.70, +8.22, +10.77, +12.93 | -0.3 mm | 0.102 |

- M1 holds: F120b's slope is +0.75 %, within the predicted +0.7 to +1.0 %.
- M2 holds: F40b's slope is +2.55 %, within 2.2 to 3.0 %, and positive. The 40 Hz tie went to
  the older state, as the code reads.
- In all three runs the GNSS pose stays on the truth, and NDT's per-scan pull is under 0.5 mm.
- The slope scales with delta, and the implied gain is the same at the three rates (0.09 to
  0.10). So L2's drift is the EKF filing each back-dated pose under the state nearest its delay,
  delta older than its stamp, with no restoring pull from NDT along a straight.
- What remains assumed: that the EKF's steps fall on the frame ends. It is consistent with all
  three numbers, but not read directly.

So L2b, whose stamp stays at the frame's end on the EKF's grid, is not exposed to this. B3
checks it.

## L2b's checks: B6, the Haruna split (243, 2026-11-28, before any L2b run; 133 approved)

*Why.* Issue 195's H (118's runs at scensim 23b65448, L2r, tb-l3h, haruna_down at 60 Hz, 3
substeps, 4.2 m/s) split its runs in two, by neither map nor load: 3 of 4 on each map sit
behind at -0.096 to -0.100 m along while moving, and one pair is level (-0.008, -0.025). Step 5
of issue 195 split the same way. The behind level is 23 to 24 ms of motion, against the 33.6 to
34.4 ms render lag measured at 60 Hz (step 3), about the same fraction NDT shows on c170 under
L2r (24 to 36 ms). So the behind mode may be this issue's lag as NDT sees it. The level mode
has no explanation here.

*B6.* After L2b is pinned, 4 runs of haruna_down on tb-l3h's rebuilt map, beside B1 to B5:
- every run's moving along median is within 0.03 m of 0, and none is near -0.1 m.
- If the runs still split, the split is not this issue's lag. That is recorded in issue 195,
  and L2b's landing rests on B1 to B5 alone.

## L2b's checks: B7, Tsukuba's constant along offset (243, 2026-11-28, before any L2b run; 133 approved)

*Why.* Tsukuba (a) (scensim profile, drift_mustang, cap 8 m/s, the pose-free start) on the
unpublished rebuild of the tsukuba map (issue 198's fix plus the roadside props, tile set
2812386e) passed its pose_error bound (p95 0.286 m). It still sits behind the truth along track:
the moving median is -0.155 m. The published map's run sat at -0.159 m. The offset depends only
weakly on speed: -0.139 m at 3 to 5 m/s and -0.166 m at 7 to 9 m/s. Both runs were at builds
before L2b (4343e3bd and b8f6f92f). The lidar's mount is ruled out: the Isaac rig and Autoware's
calibration are identical (0.9, 0, 1.8 m, yaw 1.575), and the live log confirms it. So is the
truth's reference point: the gap trace's origin_offset is 0, so it is base_link. This issue's lag
is the candidate left. Records and analysis: NAS
`home/2026-11-28 Tsukuba a on the 198 rebuild (243)/` (RESULT.md, MOUNT_CHECK.md).

*B7.* After L2b is pinned, one run of Tsukuba (a) on the same rebuild (tile set 2812386e), with
the same project and recording, beside B1 to B6:
- the moving along median (the truth's heading, samples above 1 m/s, the first 10 s left out,
  as in RESULT.md) is within 0.05 m of 0. It was -0.155 m.
- pose_error still passes (p95 at most 0.5 m).
- If the offset stays, it is not this issue's lag. That is recorded in issue 195, and L2b's
  landing rests on B1 to B5 alone.

## L2b's B1: results (118's runs at 243's local l2b-pin 6852ca7b, 2026-11-28; tables by 243)

The build was aib 6e769a5 and siw 5079d43 (local, unpushed), pinned in scensim's local l2b-pin
6852ca7b. 118 read the running world server's PYTHONPATH: it imports aib from that tree, and
`FrameWrite` is in what it imports. The runs were proj196_hz40, hz60 and hz120 (step 3's
projects), read with `face196.py`, unedited. B1 failed on the first run, so the sequence stopped
there. The 60 and 120 Hz runs were then made as a diagnosis, one each. The records are on the NAS:
`autoveh/logs/2026 SSv2 on CARLA/2026-11-28 issue 196 L2b pre-landing (118)/runs/`.

tau, median in ms (p10 to p90):

| physics | n substeps | L2r, step 3 (target_a / target_b) | L2b (target_a / target_b) |
|---|---|---|---|
| 40 Hz | 2 | 26.1 / 25.6 | 26.3 (25.5 to 29.9) / 25.5 (25.1 to 26.4) |
| 60 Hz | 3 | 34.4 / 33.6 | 34.7 (33.5 to 37.5) / 33.7 (33.2 to 34.5) |
| 120 Hz | 6 | 42.7 / 42.2 | 34.7 (33.2 to 37.2) / 33.8 (33.3 to 34.8) |

Each is flat with speed, as in step 3, and face d is -0.917 m, the same as before.

*Against the predictions:* B1 fails at every rate: tau is 25 to 35 ms, not within 2 ms of 0.
B2 to B7 did not run.

## L2b's B1: the reading (243, 2026-11-28)

- L2b is not landed. Its branches stay local.
- Step 3's H does not survive. H said the render takes the prim's pose as written before the
  frame's first substep. L2b writes the frame's end pose there, and the lag did not go:
  - 40 and 60 Hz are unchanged.
  - 120 Hz fell from 42 ms to 34 ms, the 60 Hz value.

  So the pose the render uses is not the prim's last write before the render, nor its first
  write in the frame. Under L2b it is about 34 ms before the frame's end at 60 and 120 Hz, and
  25 ms at 40 Hz.
- L2b removed one part, the extra substeps at 120 Hz, and left a part tied to the frame, not to
  the substep.
- The annotator hands each scan's own `transform` and per-point `timestamp` (its info fields).
  Neither is read today.
- The next step is a diagnosis, not a fix. Record, per scan:
  - the annotator's transform;
  - the prim's pose at each write;
  - the truth's pose at each substep.

  Then name the pose the render took, at 40, 60 and 120 Hz, under L2b. Its plan and predictions
  go to 133 before any run. Until then the lag is measured, not fixed. Issue 195's along offset
  (B7's question) stays open with it.

## The diagnosis: the lag is in the points (243, 2026-11-28; 118's runs, read by 243)

All runs were made on local, never-landed debug branches:
- scensim l2b-pin 6852ca7b;
- siw 5079d43, or 69a908f9 for OPT1;
- aib l2b-diag: 4640a20, f63af344, 2545a729 or d2cc872.

Each test's plan and predictions went to the NAS before its runs: `home/2026-11-28 issue 196
diagnosis plan (243)/`. Those files are PLAN, RUN, MODES, H_PHASE, HZ20, SLEEP, OPT1, KNOBS,
POINTS, POINTS_RUN, H_TICK and FIRE. The runs themselves are under `autoveh/logs/2026 SSv2 on
CARLA/`: `2026-11-28 issue 196 diagnosis (118)/` and `2026-11-28 issue 196 POINTS (118)/`.

### What the stamp and the reported pose say

An env-gated debug record writes, per scan:
- the annotator's `info.transform` and its per-point `timestamp` range;
- aib's stamp terms;
- the prim's writes.

read196d2.py set those against the truth. The runs cover 20, 40, 60 and 120 Hz physics:
D196_F20, F40, F60, F120 and the X runs.
- The header stamp is the render frame's end F, exactly: S_clock - F = 0 in every scan.
- The sensor transform the annotator reports is the truth at F. The median of tau_direct is
  -0.15 to -0.01 ms, within about +-5 ms.
- The annotator's own clock trails aib's by 9 physics steps at every rate: t0 - F is 225, 150
  and 75 ms at 40, 60 and 120 Hz. This is the warm-up's steps, a constant, and not the lag.

So neither the stamp nor the reported pose carries the lag.

### The lag at fixed targets is (n - 1) substeps, and it is in the points

| physics | n | face196 tau, target_a / target_b (ms) | (n - 1) x dt |
|---|---|---|---|
| 20 Hz | 1 | +1.8 / +0.4 | 0 |
| 40 Hz | 2 | +26.3 / +25.5 | 25.0 |
| 60 Hz | 3 | +34.7 / +33.6 | 33.3 |
| 120 Hz | 6 | +42.7 to +43.1 (11 runs); +34.7 once | 41.7 |

- The target face points themselves carry it: read196p's per-point medians are within 1.2 ms
  of face196 (PTS_F40, F60 and F120).
- The face points all fire 13 to 17 ms into the scan, since the targets sit at one azimuth.
  Within that window the error is flat in every 1 ms bin, at 20 m and beyond (bin196.py).
  - A first bin model ("H-tick", each ray cast from its firing tick's pose) predicted 33 ms
    at 120 Hz, where the window lies in tick 2 of 6. It read 43, so H-tick fails at the
    targets.
  - The apparent jumps at 17 to 18 ms are the face cut failing within 20 m of a target. They
    show at 40 Hz too, where no tick edge is near.

### Ruled out (each with its predictions on the NAS, each failed as written)

- **Whole render frames of pipeline latency.** The lags are substep multiples, not 50 ms
  multiples, and they vanish at 20 Hz (HZ20).
- **The scan's sweep phase (H-phase).** At 60 Hz (t0 - F) mod 50 is 0, yet tau is 34 ms.
- **Wall time.** A 5 ms sleep per scan and no debug write both read 42.8 to 42.9 at 120 Hz
  (SLEEP). An RTF of 0.75 to 0.999 does not move tau (KNOBS, PTS).
- **The render's place in the step.** Option 1 moved the render out of the last substep's
  `world.step` into one `world.render()` after the loop. Tau was unchanged at 40, 60 and
  120 Hz, and the RTF was within 0.02 (OPT1).
- **The prim write (L2b).** Writing the prim once a frame at the frame-end pose leaves 25, 34
  and 43 ms (B1, X runs).
- **The RTX knobs.** D1 reads Kit's live settings: useHydraTimeAlways true,
  raytracingMotion.enabled **false**, supportMultiTickRate true, frame history 3.
  - `useHydraTimeAlways=false` applied (D1 showed it) and tau read 42.7 at 120 Hz. A valid
    null.
  - `raytracingMotion/enabled=false` is the default here, so that run tested nothing.
- **aib's own `motion_distortion`.** It is on only with `point_format: xyzircaedt`, which no
  rig sets (the default is `xyzirc`), so it was off in every run.

### On full scans the lag depends on azimuth, and survives on straights

Tsukuba (a) has no fixed targets. Every 10th scan's world points (D3, through the annotator's
transform) are fitted to the rebuilt map along the truth heading.
- **The first reader (read196m) failed validation.** An injected 34 ms shift read as about
  19 ms (gain about 0.55), so its "lag about 0" on PTS_T1 is void.
- **The second (read196m2) is a point-to-plane least-squares fit** on map normals facing
  along the road, with 15 Gauss-Newton passes and scans with 300 or more such points.
  - It passed: gain -0.96 over injections of 0, +-0.07, +-0.14 and +0.28 m, with a
    nonlinearity of 0.0024 m.
  - Per-sector gains are 0.94 to 1.02.
  - The sign is a lag: a forward injection raises it.
  - 118's read of PTS_T1 equals 243's exactly.

PTS_T1 and PTS_T2 are both 60 Hz, at 4.17 m/s:

| run | whole | ahead | left | behind | right | scans' shift | NDT along |
|---|---|---|---|---|---|---|---|
| PTS_T1 | +21.5 | +23.7 | +18.2 | +7.9 | +24.2 | -0.0896 m | -0.085 m |
| PTS_T2 | +21.9 | +23.1 | +21.3 | +10.0 | +25.6 | -0.0895 m | -0.087 m |

On straights only (|yaw rate| < 0.02 rad/s, 133's check against a stale yaw faking the
pattern), with each subset's own injection gain:
- PTS_T1: ahead +22.7, left +13.0, right +27.4. Behind is not read, since its gain was 0.82.
- PTS_T2: ahead +20.6, left +11.5, behind +13.2, right +22.1. All gains are 0.96 to 1.01.

So:
- **The cloud is not cast from one pose.** The lag differs by azimuth by 10 to 14 ms on
  straights, and the c170 targets' single azimuth hid that.
- **Tsukuba's "behind" localization mode is this lag.** The scans' own shift equals NDT's along
  offset within 5 mm in both runs. NDT adds nothing.
- Neither run was level. The series stopped after two of the planned sixteen, because 118's
  root disk fell under the 25 GB rule. So the level mode (Tsukuba A3_r2, Haruna H pair 3) is
  still unexplained.

### Still open: how the lag follows firing time

The full-scan reader with firing-time bins (read196m3; FIRE.md) is validated. On a synthetic
step built on PTS_T1's real scans, it read +31.1 ms in the first half against 33.6 expected,
and at most 1.2 ms in the second. Its runs are FT1 (Tsukuba) and FC60 (c170 at 60 Hz), with
per-point times (aib d2cc872, D3t). They wait for disk on 118. They decide between:
- steps of a substep (a pose per tick, with an offset not yet modelled);
- a line of slope -1 ms per ms (a pose per firing time on a stale clock);
- the lag set by azimuth for another reason.

### The fix options, as plans (no code before FT1 and FC60)

- **A (in aib, the stamp stays F).** Re-express each point from the sensor pose its cast
  actually used to the sensor's pose at F. This is a full SE(3) correction, since yaw rate
  matters on Haruna's hairpins, taken from the sim's own per-substep body states. It corrects
  a render artefact, so the cloud is what a real sensor at F would see. No pose reaches the
  autopilot.
  - Which pose a point was cast from is the open question above.
  - A must not assume it. A level run cast from F would be mis-shifted. So A measures it per
    run, or the level mode is shown gone first.
- **B (realism, a separate item).** Per-point times, Autoware's distortion corrector on, and
  the stack stock. It cannot remove a lag that every point shares, so it is not 196's fix.
  Taken up later, it needs:
  - `motion_distortion` off under multi-tick, which would otherwise double the distortion;
  - the earliest point first, by a stable sort, with a test;
  - a stamp at that point's time.

  These follow the corrector's 0.48.0 contract: uint32 `time_stamp` relative to the header,
  undistorting to `points[0]`'s time, with the header kept. B must also pass B3 to B7.

**L2b's drift.** Under L2b, NDT on c170 drifts again: its along slope is -0.09 to -0.12 % of x
in all eight X runs, against B3's bar of 0.1 %. L2b stays off main.

## Motion BVH: the c170 pair, the residual, and a confirm pair's predictions (243, 2026-11-30; predictions before any run, 133 asked for them)

**The lead.** With more than one substep a render, Kit warns "Multi-tick is enabled but motion
BVH is not active. This is not supported." and "MotionBVH for lidar model not enabled. This will
result in an incorrect point cloud without motion effects!". Every Kit log of ours that reached
the lidar at n > 1 carries both lines, and none at n = 1. SimulationApp's `enable_motion_bvh`
adds three Kit args; for the stack they go through `ISAAC_KIT_ARGS`, with no code. Predictions
M1 to M4 were fixed before the runs (NAS, home/2026-11-28 issue 196 diagnosis plan (243)/MBVH.md).

**The pair** (118, 2026-11-29): scensim beb37548 on its own pins, fixture_c170 at 40 Hz (n = 2),
the step 3 testbench as is. The two runs differed only in the three args, and in MB_ON Kit logged
"Creating SceneRenderer 0 with raytracing motion 'ON'".

| run | face tau target_a, target_b | the two warnings | RTF | frame wall p90 |
|---|---|---|---|---|
| MB_OFF | 25.9, 25.6 ms | 1, 1 | 1.000 | 53.8 ms |
| MB_ON | 11.6, 10.1 ms | 0, 0 | 1.000 | 54.2 ms |

As written: M1 ("face tau within 3 ms of 0") fails; M2 (the warnings gone) holds; M3 finds no
cost. By the rule fixed with them, motion BVH is not the whole cause. It removes 55 to 60 % of
the lag at no measured cost. M4, the stock repro, is still open: it has not shown the lag yet.

**The residual, from the same two runs.** Each moving scan's face displacement s = X - (x_t + d)
(face196's quantities: X the rear face's median x, x_t the target's x, d the face offset at
rest) is fitted as s = L v + c. L is a constant time lag, c a spatial offset independent of
speed, so tau = L + c / v (`fit196.py`, Huber, 90 % bootstrap intervals):

| run | scans | L | c | rms, both terms | rms, lag only |
|---|---|---|---|---|---|
| MB_OFF, both targets | 231 | 24.9 ms [24.6, 25.1] | +6.8 mm [5.0, 8.6] | 5.9 mm | 6.6 mm |
| MB_ON, both targets | 234 | 9.0 ms [8.4, 9.6] | +8.9 mm [6.4, 11.8] | 18.1 mm | 18.5 mm |
| MB_ON, target_a (1 to 8.5 m/s) | 148 | 5.9 ms [4.7, 7.1] | +22.1 mm [17.4, 27.4] | 11.8 mm | 15.9 mm |
| MB_ON, target_b (8 to 11 m/s) | 86 | 30.5 ms [29.3, 31.7] | -207 mm [-218, -194] | 6.4 mm | 22.1 mm |

- **Off is a time lag.** One substep is 25 ms at 40 Hz, and L is 24.9 ms. The offset term adds
  7 mm and barely improves the fit.
- **On, target_a's falling tau is a lag plus an offset:** 5.9 ms and +22 mm, against lag
  only's worse fit. Its tau falls with speed (13.5, 11.0 and 7.4 ms over 1 to 4, 4 to 7 and 7 to
  10 m/s).
- **But one model does not fit both targets.** target_b's tau rises with speed (8.0, then 11.3
  ms). Over its narrow 8 to 11 m/s, L and c trade off into an implausible pair (30.5 ms, -207
  mm). Pooled, the offset is about 0. Speed and acceleration both move with which target is in
  view: the ego accelerates past target_a (+0.7 to +1.2 m/s2) and slows past target_b (-1.0 to
  0). With an acceleration term (`fit196a.py`) the terms are not separable in these runs.
- **On is noisier:** the residual rms is 18 against 6 mm off, as if motion BVH smears the face.

So these two runs cannot say whether the residual is a lag or an offset. A confirm pair can,
by changing the number of substeps while motion BVH stays on.

**The confirm pair, predictions fixed before any run.** Two runs, both with motion BVH on,
the same pins and the same scenario. MB_ON_20 runs proj196_hz20 (20 Hz, n = 1, no
multi-tick; NAS, the diagnosis plan folder). MB_ON_60 runs proj196_hz60 (60 Hz, n = 3, where
the lag off is two substeps, 33.3 ms; NAS, home/2026-11-27 issue 196 step 3 (243)/). Read by face196 (per-scan rows) and `fit196.py`, on target_a, the target
with the widest speed span, with both targets also reported. Each model predicts:

| model | MB_ON_20 (n = 1) | MB_ON_60 (n = 3) |
|---|---|---|
| T: a time lag, the same share of off's (n - 1) substeps as at 40 Hz (0.40) | L within 3 ms of 0, flat in v | L 13 ms (9 to 17), flat in v |
| F: a fixed render lag, whatever n | L 10 ms (7 to 13) | L 10 ms (7 to 13) |
| S: motion BVH's own spatial offset, whatever n, plus T's lag | c above +15 mm, tau falling as 1/v | c above +15 mm, L 13 ms (9 to 17) |

- T and S are told apart by c at 20 Hz: T says c within 10 mm of 0, S says above +15 mm.
- F is told apart by L at 20 Hz: F says 7 to 13 ms, T and S say within 3 ms of 0.
- If none fits (for example L at 20 Hz outside both ranges), the residual is none of these, and
  is reported as it stands.
- RTF at 60 Hz is reported against the 40 Hz pair's; there is no prediction on its size.

The runs wait for 118's GPU0 and 118's user. A model that fits lands nothing by itself: whether
motion BVH goes into the stack's defaults is the user's call, with the lidar stopgap question.
The readers and the rows are on NAS, home/2026-11-28 issue 196 diagnosis plan (243)/.

## The confirm pair scored: none of T, F and S fits (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 motion
BVH confirm (118)/, 148 files, SHA256SUMS checked). scensim beb37548 on its own pins (aib
c6058b7e, scensim_isaac_world fe85c87e), motion BVH on in both: Kit logged "Creating
SceneRenderer 0 with raytracing motion 'ON'", and neither warning appeared. Besides the brief,
118 set CUDA_VISIBLE_DEVICES=0, ran each with `--stop-stack` (a fresh stack each) and pointed
each at its testbench copy; the 40 Hz pair had none of these.

| run | target_a: scans, L, c | both: scans, L, c | face tau target_a | RTF, frame wall p90 |
|---|---|---|---|---|
| MB_ON_20 (n = 1) | 174, -18.2 ms [-19.0, -17.4], +16.5 mm [14.1, 18.9] | 259, -16.2 ms, +9.9 mm | -13.0 ms | 1.000, 53.7 ms |
| MB_ON_60 (n = 3) | 154, +15.0 ms [13.9, 15.9], +18.8 mm [15.0, 23.3] | 239, +17.4 ms, +8.7 mm | +19.9 ms | 1.000, 54.0 ms |

**Scored as written,** on target_a:
- T fails: at 20 Hz L is -18.2 ms, not within 3 ms of 0. At 60 Hz L 15.0 ms is inside 9 to 17.
- F fails: L is -18.2 and +15.0 ms, both outside 7 to 13.
- S fails: c is above +15 mm in both (+16.5, +18.8), L at 60 Hz is inside 9 to 17, and tau at
  20 Hz falls with speed (-10.8, -13.7, -17.2 ms over 1 to 4, 4 to 7 and 7 to 10 m/s); but S
  carries T's lag, L within 3 ms of 0 at 20 Hz, and it is -18.2.
- So the residual is none of these, and is reported as it stands. RTF at 60 Hz is 1.000,
  against the 40 Hz pair's 1.000 (frame wall p90 54.0 against 54.2 ms).

**As it stands.** At 20 Hz, one substep a render, the face is ahead of the pose: tau -13.0 ms,
L -18.2 ms. No run before showed a lead. Seen after the runs, so a reading and not a result:
from n = 1 to n = 3, L moves by 33.2 ms on target_a (33.6 ms on both), two 60 Hz substeps
being 33.3 ms; and the 40 Hz pair's MB_ON target_a (5.9 ms) is 24.1 ms above 20 Hz's, one
40 Hz substep being 25 ms. Read so, motion BVH removes none of the (n - 1) substeps' lag and
adds a lead of about 18 ms whatever n. This needs its own predictions and runs before it is
believed: the motion BVH off runs at 20 and 60 Hz were not made, and 118's three added settings
differ from the 40 Hz pair's. Whether motion BVH goes into the stack's defaults stays the user's
call, with the lidar stopgap question.

## The stock repro never rendered on 139 (host setup), and check 1's predictions (243, 2026-11-30; predictions before the run)

**What the repro's runs showed.** The stock repro (repro196.py, NAS, the diagnosis plan folder)
gave 0 points and an all-zero transform from frame 0 in runs 3, 4 and 5 on 139, whatever the
scene: an implicit cube, a mesh wall, Town01. Run 5's predictions W1 and W2 both failed as
written, which ruled out the geometry.

**Why, from run 5's Kit log files** (NAS, logs/196-repro/139/run5-v5/, info level). On 139 Kit's
RTX renderer never finished its start:
- after "carb.graphics optional features library path" the sequence stops, with no
  "UsdManager::initializeHydraEngineInstance" and no "createViewport - handle";
- SimulationApp logs "Timeout waiting for viewport" after 120 frames and goes on, and each
  world.step(render=True) then takes about 2 ms;
- the lidar's annotator is attached, but "Sensor Type is eOmniLidar" never appears.
In the stack's Kit log of the motion BVH pair (118) the same sequence runs through, and the
engine is initialized 24 frames into the wait. So run 5 never rendered, and its 0 points say
nothing about the lidar. Runs 3 and 4 had the same symptom; their Kit log files were not read.
The run logs' Kit console lines print late, so the order was read from the Kit log files only.

**139's no-render is a host setup question,** kept apart from the lag. It gets no fix until
check 1 is in. What is known (139, 2026-11-30, from the newest six Kit log files of its Isaac
install, the same app, driver 580.105.08 and Vulkan library each time):
- the renderer initialized in the two runs at 16:26 local on 2026-11-29, and failed with
  "Timeout waiting for viewport" in all four since 20:10, run 5's two among them;
- in the 20:10 run Vulkan's init came 13.1 s into the start, against 0.23 s at 16:26;
- 139's /home was found at 100 %, 0 bytes free, on 2026-11-30. It holds ~/.cache/nvidia/GLCache,
  the driver's shader cache.
When it filled (139, 2026-11-30, from the system journal of 2026-11-28 00:00 to 2026-11-30 06:00
and the cache's mtime): the journal's first "No space left on device" is at 02:59 on 2026-11-30,
then 03:24 to 03:28, and there is none on 2026-11-29; GLCache was last written at 00:32 on
2026-11-29, before both the run that rendered (16:26) and the first that failed (20:10). So /home
was most likely not full at 20:10, and the full disk does not explain the no-render. The journal
holds only the processes that log a failed write, and there is no history of free space, so
this is likely, not proven. Later on 2026-11-30 /home had 50 GB free again.

**Check 1, fixed before it runs.** The same v5 scripts (repro196.py 6db27cb4, run_repro196.sh
22512d37), one run at n = 1 with the mesh wall, on a host whose Isaac stack renders (118's GPU0,
or 243's when no other user is on it; one of the two only):
- H1: the Kit log file has "UsdManager::initializeHydraEngineInstance" before "Viewport wait
  completed", and no "Timeout waiting for viewport";
- H2: it has "Sensor Type is eOmniLidar";
- H3: the run log's warm-up line reads "points after k frame(s)", with k at most 60.
If all three hold, the repro is valid there, and its lag runs (n = 1, 2, 3 and 6 and the motion
BVH twins) move to that host. If H1 holds and H3 fails, the repro's lidar setup is at fault. If
H1 fails, the repro's app start fails there too, and it is compared with the world server's
start in the Kit logs. The full text is in REPRO.md (NAS, the diagnosis plan folder).

## Check 1 scored: the stock repro renders on 118 (243, 2026-11-30)

**The run** (118, 2026-11-30 11:08 local, GPU 0, RTX 4090, driver 615.71.09, no other user on it;
NAS, autoveh/logs/196-repro/118/check1/, 8 files, SHA256SUMS checked): repro196.py 6db27cb4 and
run_repro196.sh 22512d37 as they are, `RUNS=1 REPRO_ARGS="--wall mesh" TAG=mesh`,
CUDA_VISIBLE_DEVICES=0, no ISAAC_KIT_ARGS.

**Scored as written,** from the Kit log file (kit_20261130_110858.log) and the run log:
- H1 holds: "UsdManager::initializeHydraEngineInstance" at 4.88 s, before "Viewport wait
  completed" at 5.13 s; no "Timeout waiting for viewport".
- H2 holds: "Sensor Type is eOmniLidar" at 6.92 s.
- H3 holds: "warm-up: points after 3 frame(s)", 3 being at most 60.

So the repro is valid on 118, 139's no-render is its own host-setup question, and the lag runs
(n = 1, 2, 3 and 6 and the motion BVH twins, scored by V1 to V4) move to 118. Also in the log, not
predicted: at 7.03 s both motion BVH warnings ("Multi-tick is enabled but motion BVH is not
active", "MotionBVH for lidar model not enabled") appear in this n = 1 run, and the summary's
lag at k 3 is +0.0 ms (p10 -49.7, p90 +0.1, 50 frames, a 50 ms substep).

## Motion BVH off at 20 and 60 Hz: predictions (243, 2026-11-30; before any run)

**Why.** The confirm pair (above) fitted none of T, F and S, and a reading made after it says
motion BVH removes none of the (n - 1) substeps' lag and adds a lead of about 18 ms. That reading
needs the same two rates with motion BVH off.

**The runs.** MB_OFF_20 (proj196_hz20, n = 1) and MB_OFF_60 (proj196_hz60, n = 3), on 118's GPU
0, after check 1. Everything is the confirm pair's, from 118's mbvhc.sh (sha256 e5f47243) and
mbvhc196.sh (66c18b74) in its NAS folder: scensim beb37548, aib c6058b7e, scensim_isaac_world
fe85c87e, rebuilt clean; the testbench copies with sha256 b178b09a (hz20) and 4c204904 (hz60);
CUDA_VISIBLE_DEVICES=0; `scensim run suites/s3.yaml --project . --stop-stack` under nice 10;
P the run's testbench copy; the readers face196, rtf196, face196_rows and fit196 at the same
sums. One change only: ISAAC_KIT_ARGS is not set, and the run stops if the world server's
environment carries any raytracingMotion key.

**Predictions,** read by fit196 on target_a (L its point estimate), both targets also reported:

| model | MB_OFF_20 (n = 1) | MB_OFF_60 (n = 3) |
|---|---|---|
| O: off is a time lag of (n - 1) substeps, as at 40 Hz (24.9 ms against one 25 ms substep), so motion BVH's effect is a lead of about 18 ms | L within 3 ms of 0 | L 33 ms (30 to 37) |
| N: the lead is not motion BVH's but the runs', so off and on agree | L -18 ms (-21 to -15) | L 15 ms (12 to 19) |

- O and N are told apart at either rate; their ranges do not meet.
- Under O, c is within 10 mm of 0 in both runs, as off at 40 Hz (+6.8 mm).
- In both runs Kit logs no "raytracing motion 'ON'". At 60 Hz both motion BVH warnings appear at
  least once; at 20 Hz their counts are reported, with no prediction (check 1 had them at n = 1).
- If neither fits, the result is reported as it stands. RTF and frame wall p90 are reported
  against the confirm pair's, with no prediction.

The remedy question (motion BVH in the stack's defaults) waits for this pair.

## Motion BVH off at 20 and 60 Hz scored: O holds (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 motion
BVH off (118)/, 150 files, SHA256SUMS checked). The confirm pair's setup, from 118's mbvhoff.sh
(f6cd837d) and mbvhoff196.sh (efd8aee7), whose diffs against mbvhc.sh and mbvhc196.sh are in the
folder and change only the run names, the labels and ISAAC_KIT_ARGS (not passed; the world
server's held scensim's GPU pin only, and no raytracingMotion key). Kit logged "Creating
SceneRenderer 0 with raytracing motion 'OFF'" in both.

| run | target_a: scans, L, c | both: L, c | face tau target_a | rms, both terms (target_a) | RTF, frame wall p90 |
|---|---|---|---|---|---|
| MB_OFF_20 (n = 1) | 156, +0.4 ms [0.1, 0.7], +5.1 mm [3.6, 6.6] | -0.2 ms, +7.2 mm | +1.4 ms | 5.1 mm | 1.000, 53.5 ms |
| MB_OFF_60 (n = 3) | 154, +33.8 ms [33.5, 34.1], +2.8 mm [1.3, 4.4] | +33.4 ms, +4.5 mm | +34.3 ms | 5.0 mm | 1.000, 53.9 ms |

**Scored as written,** on target_a:
- O holds: L at 20 Hz is +0.4 ms, within 3 ms of 0; at 60 Hz +33.8 ms, inside 30 to 37; c is
  +5.1 and +2.8 mm, within 10 mm of 0.
- N fails: +0.4 is outside -21 to -15, and +33.8 outside 12 to 19.
- Kit logged no "raytracing motion 'ON'"; at 60 Hz each warning appeared once. At 20 Hz each also
  appeared once (no prediction), as in check 1 at n = 1; with motion BVH on at 20 Hz neither did.
- RTF 1.000 and frame wall p90 53.5 and 53.9 ms, against the confirm pair's 53.7 and 54.0.

**What it says.** Off, the lag is a pure time lag of (n - 1) substeps, at 20, 40 and 60 Hz
(0.4, 24.9 and 33.8 ms against 0, 25 and 33.3). Motion BVH on, at the same rate and setup, moves
L by -18.6 ms at 20 Hz and -18.8 ms at 60 Hz (target_a): it removes none of the substeps' lag and
adds a lead of about 19 ms whatever n, with an offset of +16 to +19 mm and twice the residual
(10.6 and 11.4 mm against 5.1 and 5.0). So motion BVH is not a remedy for issue 196: at 40 Hz its
19 ms lead happened to cancel most of one 25 ms substep, which is why the first pair looked like
55 to 60 % of the lag removed.

## The repro's lag runs on 118: predictions added before them (243, 2026-11-30)

V1 to V4 (REPRO.md, fixed before v4) stand as written and are scored as written; V4 says the
--motion-bvh twins read within 3 ms of n = 1's. Added now, before any lag run, from the stack's
pairs above:
- V5: the --motion-bvh twin at n = 2 and at n = 3 reads the lag of its own non-bvh run less 15
  to 22 ms (the stack's lead, 18.6 and 18.8 ms), each read at the marked k as the summary's
  median.
- V6: at n = 6, the lag at the marked k exceeds n = 1's by 37 to 47 ms (five 8.3 ms substeps,
  41.7 ms).
V4 and V5 cannot both hold. If V3 holds and V5 holds, the repro shows both the lag and motion
BVH's lead, and the report can name both.

## The repro's lag runs scored: the stock repro does not show the stack's lag (243, 2026-11-30)

**The runs** (118, 2026-11-30 11:33 local, GPU 0, RTX 4090, driver 615.71.09, no other user;
NAS, autoveh/logs/196-repro/118/lag/, 19 files, SHA256SUMS checked): repro196.py 6db27cb4 and
run_repro196.sh 22512d37 as they are, the default set (n = 1, 2, 3, 6, then the --motion-bvh
twins at 2 and 3), `REPRO_ARGS="--wall mesh" TAG=mesh`, CUDA_VISIBLE_DEVICES=0, no
ISAAC_KIT_ARGS, one 20 Hz render a frame. Every run rendered (Hydra engine initialized, no
viewport timeout, eOmniLidar). Kit logged raytracing motion 'OFF' in the four plain runs, with
each motion BVH warning once, and 'ON' in the two twins, with neither.

| run | substep | marked k | lag at the marked k (p10, p90) |
|---|---|---|---|
| n1 | 50.0 ms | 3 | +0.0 ms (-0.1, +0.1) |
| n2 | 25.0 ms | 2 | +0.0 ms (-0.1, +49.9) |
| n3 | 16.7 ms | 2 | +30.2 ms (+3.7, +30.9) |
| n6 | 8.3 ms | 2 | +13.5 ms (+4.3, +14.3) |
| n2_bvh | 25.0 ms | 2 | +24.6 ms (+24.4, +24.7) |
| n3_bvh | 16.7 ms | 2 | +32.9 ms (+32.7, +33.1) |

**Scored as written** (REPRO.md, the diagnosis plan folder):
- V1 fails, narrowly: points arrive after 3 warm-up frames, but the wall range is not between 28
  and 60 m every frame. It is 60.0007 m at frame 2, and frames 0 to 2 do not fall (59.999,
  59.999, 60.001); from frame 3 it falls 0.5 m a frame to 31.5 m at frame 59, two frames
  repeating (8 and 9, 18 and 19). V1's rule says no lag is read when it fails; the lags below
  are scored for the record, and whether to read them is not mine to settle.
- V2 fails: n = 1 marks k 3, and n = 2 and n = 3 both mark k 2.
- V3 fails: at the marked k, n = 2 exceeds n = 1 by 0.0 ms, not 20 to 30. n = 3 exceeds it by
  30.2 ms, inside 28 to 38.
- V4 does not apply: it is conditional on V3.
- V5 fails: the twins read +24.6 ms above n = 2 and +2.7 ms above n = 3, not 15 to 22 ms below.
- V6 fails: n = 6 exceeds n = 1 by 13.5 ms, not 37 to 47.

**As it stands.** The stock repro does not show the stack's lag of (n - 1) substeps, and motion
BVH does not lead in it. Its lags at the marked k (0.0, 0.0, 30.2 and 13.5 ms at n = 1, 2, 3 and
6) follow no substep count, and the marked k moves from 3 to 2 after n = 1. In the n = 2 run p90
is a frame above p10 (+49.9 against -0.1), so its frames split between two readings. So by its own
rule (V3 failing) the stock scene lacks what the stack has, and the question of an NVIDIA report
returns to the user with the stack's measurements only, or none.

## The NVIDIA report is kept internal (the user, 2026-11-30)

The user chose not to send the report yet. Its final draft, with the stack's numbers only and a
line saying the minimal script does not reproduce the lag, is POST.md in the diagnosis plan
folder on the NAS, marked not posted. No more repro runs.

## A work-around on our side: the lidar written at the frame-end pose (243, 2026-11-30; predictions before any code)

**What the measurements say.** Before each substep aib's `Lidar.before_substep` puts the lidar
prim where its mount will be after that substep (`sensors.py`, `runner.py`'s substep loop). With
motion BVH off the lag is (n - 1) substeps at 20, 40 and 60 Hz (0.4, 24.9 and 33.8 ms on
target_a). That is a cast from the pose written before the frame's first substep, read with the
frame-end transform. In fixture_c170 the targets are parked and only the ego moves, so all of L
is the ego's cast pose.

**The change.** Behind an aib setting, off by default: from the frame's first substep on,
`before_substep` writes the lidar prim at the pose predicted for the frame end, from the
vehicle's state over the substeps left, not each substep's own. The header stamp, the point
times and the per-substep track (motion distortion) stay as they are. This is not a stamp change
(L2 back-dated the stamp and was reverted). At n = 1 it changes nothing. The prediction's error
over (n - 1) substeps is about a t^2 / 2: under 1 mm at 1 m/s2 and 33 ms.

**Predictions, fixed before any code.** The motion BVH off pair's setup exactly (118's
mbvhoff.sh and mbvhoff196.sh), with the setting on, at 20, 40 and 60 Hz; read by fit196 on
target_a (L its point estimate), both targets also reported:
- W1: at 40 and 60 Hz, L within 3 ms of 0, and c within 10 mm of 0.
- W2: at 20 Hz, L within 3 ms of 0 (unchanged).
- W3: the fit's rms, both terms, at most 7 mm in each run (off today: about 5 mm).
- W4: RTF 1.000 and frame wall p90 within 2 ms of the off pair's in each run.
- If L stays near (n - 1) substeps, the cast is not from the first substep's write. If it reads
  about -(n - 1) substeps, the cast already comes from the last write and the lag lies elsewhere.
  Either way the setting stays off.

**Scope.** This removes only the part of the lag that is the ego's own pose. A moving body (an
SSv2 NPC, which SSv2 sets once a frame, not each substep) is not measured by this fixture: if the
render samples the scene at the frame's first substep, an NPC's points could lag its own motion,
which a lidar pose cannot fix. Whether the NPCs are already at their frame-end positions when the
cast happens is checked first, and a moving-target step (a target driven at a known speed, the
ego parked) comes later with its own predictions. The 1-in-8 no-lag mode on a large scene would
be over-corrected by this change; a guard for it also comes later, with its own predictions. The
azimuth-dependent part on that scene stays.

**The setup, corrected before the runs** (243, 2026-11-30). The off pair ran at scensim beb37548,
whose aib (c6058b7e) has no `frame_end_pose`; the key came with aib 51515a07, pinned on main at
c16121ff. So the runs are at c16121ff, not at the off pair's pins, and each rate gets a control
at the same pins with the key off. Everything else is the off pair's: 118's mbvhoff.sh and
mbvhoff196.sh, GPU 0, CUDA_VISIBLE_DEVICES=0, no ISAAC_KIT_ARGS, `--stop-stack`, nice 10, the
readers at the same sums. The key is set through the testbench's `isaac.ego`, an ego config that
is aib's config/ego.yaml with the rig's path made absolute and `sensors: {top: {isaac:
{frame_end_pose: true}}}`; the control's has `sensors: {}`. 40 Hz uses the motion BVH pair's 40 Hz
testbench copy. Added:
- W0: the controls (key off) read L within 3 ms of (n - 1) substeps on target_a: 0 at 20 Hz, 25 ms
  at 40 Hz, 33.3 ms at 60 Hz. If a control fails W0, the pins changed the lag, and its rate's W1
  to W3 are reported but not scored.
- W4 compares each run's RTF and frame wall p90 with its own control, not with the off pair.
W1 to W3 are unchanged.

## The frame-end lidar runs scored: 40 Hz fixed, 60 Hz unchanged (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196
frame-end lidar (118)/, 447 files, SHA256SUMS checked). scensim c16121ff exactly, aib 51515a07
and scensim_isaac_world 184a9431 asserted, rebuilt clean; 139's K2.3 code, which landed on main
after, is not in them. Motion BVH off in all six (Kit's 'OFF' line, no raytracingMotion key).
The stack's isaac_ego.yaml held `frame_end_pose: true` in the three ON runs and no such key in
the three OFF runs. The 40 Hz testbench is the copy the motion BVH pair ran (sha256 abad91e0).

| run | target_a: scans, v, L, c | rms, both terms | RTF, frame wall p90 |
|---|---|---|---|
| FE_OFF_20 | 162, 1.0 to 8.7, +0.3 ms [0.0, 0.6], +6.4 mm | 6.0 mm | 0.995, 56.3 ms |
| FE_ON_20 | 169, 1.0 to 8.7, +0.1 ms [-0.1, 0.4], +7.4 mm | 5.4 mm | 0.987, 55.9 ms |
| FE_OFF_40 | 142, 1.0 to 8.5, +24.7 ms [24.4, 25.0], +8.9 mm | 4.5 mm | 0.993, 54.6 ms |
| FE_ON_40 | 99, 1.0 to 5.8, +1.0 ms [0.6, 1.4], +2.8 mm | 3.6 mm | 0.997, 54.7 ms |
| FE_OFF_60 | 154, 1.0 to 8.5, +33.6 ms [33.2, 34.0], +4.1 mm | 4.9 mm | 0.946, 61.7 ms |
| FE_ON_60 | 153, 1.0 to 8.5, +33.9 ms [33.7, 34.1], +2.0 mm | 4.8 mm | 0.999, 54.4 ms |

**Scored as written:**
- W0 holds: the controls read +0.3, +24.7 and +33.6 ms, each within 3 ms of 0, 25 and 33.3. So
  every rate's W1 to W3 is scored.
- W1 fails: at 40 Hz L is +1.0 ms and c +2.8 mm, both inside; at 60 Hz L is +33.9 ms, not within
  3 ms of 0.
- W2 holds: +0.1 ms at 20 Hz.
- W3 holds: 5.4, 3.6 and 4.8 mm, each at most 7.
- W4 fails: no run's RTF is 1.000 (0.987, 0.997, 0.999), and at 60 Hz frame wall p90 is 54.4 ms
  against its control's 61.7 (another user's builds had the host at load 17 during the
  control). At 20 and 40 Hz p90 is within 2 ms of the control's.
- By the rule written with W1, the key stays off.

**As it stands.** At 40 Hz the frame-end write removes the lag (+24.7 to +1.0 ms). At 60 Hz it
changes nothing (+33.6 to +33.9 ms), though the key was on. The 60 Hz result is the failure
branch "L stays near (n - 1) substeps": at n = 3 the cast does not come from the first
substep's write, or the writes are not what the key should make them. With the key on, every
write of an n = 3 frame is the frame end's pose, so the cast's source cannot be any of those
writes; the next step is to log what FrameSubsteps returns at each substep in one 60 Hz run,
before any other change. FE_ON_40 also differs from the others in its drive: 2587 frames
against about 2050, and target_a seen at only 1.0 to 5.8 m/s (99 scans); its 40 Hz L stands,
but on a narrower speed range.

## Why 60 Hz did not change: a logged run, predictions before it (243, 2026-11-30)

W4's 60 Hz frame wall comparison is confounded: the control ran with the host at load 17 from
another user's builds, the ON run did not.

**The run.** One FE_ON_60, the frame-end runs' setup exactly (118's fe196.sh and fe196run.sh,
scensim c16121ff, the key on), with a scratch aib: 51515a07 plus a patch that, when
AIB_DEBUG_FRAME_END names a file, appends a line for each lidar write (clock, the substep index
i, FrameSubsteps' n, frames and ahead, the key, the x of the substep's own pose and of the pose
written) and one for each frame (`publish`: the clock, the substeps counted, the Lidar
object's id). Patch: aib-196-debug-frame-end.patch, NAS diagnosis plan folder; never on aib main.
The only other change is AIB_DEBUG_FRAME_END in the run's environment.

**Predictions** (from the fourth frame after the warm-up on):
- Hw, the writes are not the frame end's at n = 3: in more than 1 % of frames the log shows
  something other than ahead 3, 2, 1 with n 3 and the key on, or a written x more than 1 mm from
  the frame's last substep's own x, or more than one Lidar id.
- Hc, the cast has another source: in at least 99 % of frames ahead reads 3, 2, 1 with n 3, the
  key on and one id, every written x is within 1 mm of the frame's last substep's own x, and L on
  target_a is again within 3 ms of 33.3 ms.
- If the log is as Hc says but L is within 3 ms of 0, FE_ON_60 did not reproduce, and that is
  the result.

## The logged 60 Hz run scored: Hw holds as written, by its 1 mm bound (243, 2026-11-30)

**The run** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 frame-end
debug (118)/, 79 files, SHA256SUMS checked). FE_ON_60's setup, aib 51515a07 plus the patch
(sha256 a9a3ac6f), applied with `git apply` and reverted after: gate-c5c and its aib were clean at
c16121ff and 51515a07 before and after. The world server imported the patched file from the
source tree and had AIB_DEBUG_FRAME_END set. The stack's ego config held `frame_end_pose: true`;
motion BVH off. Other users had the host at load 43, and RTF was 0.738.

**The log** (frame_end.log, 8778 lines: 6586 writes, 2192 frames, one Lidar id), from the fourth
frame on (2189 frames):
- every frame reads ahead 3, 2, 1 with n 3 and the key on: 0 frames otherwise;
- the written x is within 1 mm of the frame's last substep's own x in 1806 frames; 383 frames
  (17.5 %) are over 1 mm. Over all frames the largest gap is 0.17 mm at the median, 1.87 mm at the
  99th percentile and 14.5 mm at most (67.17 s, the car stopped and settling).
- L on target_a is +34.2 ms [33.9, 34.5], c +1.3 mm.

**Scored as written:** Hw holds and Hc fails, both on the written x: 17.5 % of frames are more
than 1 mm off, above Hw's 1 %. The rest of Hc holds (the sequence, n, the key, one id, and L
within 3 ms of 33.3).

**What the bound measured.** The 1 mm is the error of predicting the frame end from the last
substep's velocities, not a sign of the wrong writes Hw was meant to catch: the sequence was
right in every frame, and a 33 ms lag at 1 to 8.5 m/s is 33 to 280 mm, a hundred times the
writes' 1.87 mm at the 99th percentile. So the writes are the frame end's to within 2 mm, the
lag is unchanged, and at n = 3 the cast does not come from these writes. Why it does at n = 2
(the 40 Hz fix held) and not at n = 3 is open; the next step is the user's and 133's to choose,
and nothing changes in the meantime (the key stays off).

## Which write the cast sees: a marker test at 40 and 60 Hz, predictions before it (243, 2026-11-30)

**The runs.** MK_40 and MK_60: FE_OFF_40's and FE_OFF_60's setup exactly (118's fe196.sh and
fe196run.sh, scensim c16121ff, the key off), with a scratch aib: 51515a07 plus
aib-196-debug-marker.patch (NAS diagnosis plan folder; never on aib main). With
AIB_DEBUG_MARKER naming a file, once the ego has moved (over 1 m/s) and stands again (under 0.02
m/s at a frame's start), every other frame writes the lidar prim at substep i at its pose plus
(i + 1) x 0.5 m to its left, and the frames between at its pose; each frame's end is logged with
whether it was marked. The only other change is AIB_DEBUG_MARKER in the run's environment. The
ego stands for about 40 s at the end of fixture_c170, about 30 m past target_b.

**The reader** (marker196.py, NAS, the same folder). Per scan in that phase, target_b's points
into the map through the truth's ego pose (which the marker does not move), and Y their median
y. A scan cast from a marked write at substep i sees target_b (i + 1) x 0.5 m to the right. The
shift is a marked scan's Y less the unmarked scans' median Y; the scans are matched to frames by
stamp. On FE_ON_60's recording (no marker) the reader finds 848 standing scans with Y's p10 to
p90 within 4 cm.

**Predictions,** the marked scans' median shift, within 0.15 m, with at least 80 % of the marked
scans within 0.15 m of it:
- C1, the cast is the frame's first write (i = 0): -0.5 m at both rates.
- Cn, the last write (i = n - 1): -1.0 m at 40 Hz, -1.5 m at 60 Hz.
- Cm, the middle write at 60 Hz (i = 1): -1.0 m.
- Cp, the previous frame's last write: the marked scans see an unmarked frame and the unmarked
  scans a marked one, so the shift reads +1.0 m at 40 Hz, +1.5 m at 60 Hz.
- C0, no write reaches the cast: 0 m.
The lag runs already speak against some: with the key off, a cast from Cn gives no lag and Cm a
16.7 ms lag at 60 Hz, and Cp a lag of n substeps; only C1 gives (n - 1) substeps. The 40 Hz fix
working says C1 at 40 Hz. My expectation, not a prediction to score: C1 at 40 Hz and C0 at 60
Hz. If neither rate shows any of these, the marker reached no cast in a way this reader can see,
and that is the result.

## The marker test scored: the last write at 40 Hz; none as written at 60 Hz (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 marker
(118)/, 169 files, SHA256SUMS checked). FE_OFF_40's and FE_OFF_60's setup at c16121ff, the key
off (no `frame_end_pose` in either stack's ego config), aib 51515a07 plus
aib-196-debug-marker.patch (0780fad0), applied once with `git apply` for both runs and reverted
after: gate-c5c and its aib clean at c16121ff and 51515a07 before and after. The world imported
the patched file and had AIB_DEBUG_MARKER set, a fresh log per run. Marked frames: 426 of 2205
log lines at 40 Hz, 425 of 2185 at 60 Hz.

**The reader, corrected before scoring.** marker196.py as first written keyed each frame by the
lidar's own clock, which runs one substep ahead of the frame's sim time (the warm-up's extra
substep), so no scan found its frame (118 found it on MK_40). The method as written matches scans
by stamp, which is the frame's sim time; marker196_v2.py (b927a03c, NAS) does that. The change,
verbatim:

```
--- marker196.py
+++ marker196_v2.py
@@ -7,7 +7,7 @@
 (/sensing/lidar/top/pointcloud_before_sync) in that phase: its points through /tf_static (top to
 base_link) and the truth's ego pose at the stamp into the map; target_b's points in a box (x within
 4 m, y within 3.2 m, z 0.2 to 1.6 m); Y = their median y (needs 15 points). With the marker log,
-each scan is marked or not by the frame whose clock is its stamp, and the shift of a marked scan
+each scan is marked or not by the frame whose sim time is its stamp, and the shift of a marked scan
 is its Y less the median Y of the unmarked scans.
 Usage (ROS sourced): marker196.py <run dir> [marker log]"""
 import bisect
@@ -47,7 +47,9 @@
         w = line.split()
         if w and w[0] == "frame":
             d = dict(zip(w[1::2], w[2::2]))
-            marked[round(float(d["clock"]) * 1000)] = d.get("marked") == "True"
+            # keyed by the frame's sim time, which is a scan's stamp less BASE (1000 s); the
+            # lidar's own clock runs ahead of it by the warm-up's extra substep (118, MK_40)
+            marked[round(float(d["sim"]) * 1000)] = d.get("marked") == "True"
 
 
 def ego_at(t):
```

Before v2 ran, a look at v1's unkeyed MK_40 output (its Y spread) was a peek only and was not
read into anything.

**v2's output** (the marked scans' shift, the median over the unmarked scans' Y as zero):

| run | standing scans | unmarked, marked | unmarked p10, p90 | marked shift median (p10, p90) | within 0.15 m of |
|---|---|---|---|---|---|
| MK_40 | 849 | 425, 424 | -0.022, +0.021 m | -0.908 m (-0.913, -0.899) | -1.0: 417 (98.3 %) |
| MK_60 | 848 | 425, 423 | -0.013, +0.077 m | -1.360 m (-1.442, -1.324) | -1.5: 283 (66.9 %) |

**Scored as written:**
- 40 Hz: Cn holds (the median -0.908 m is within 0.15 m of -1.0, and 98.3 % of the marked scans
  are within 0.15 m of it). C1 (-0.5), Cp (+1.0) and C0 (0) fail.
- 60 Hz: none holds. The median -1.360 m is within 0.15 m of Cn's -1.5, but only 66.9 % of the
  marked scans are within 0.15 m of it, not 80 %. C1 (-0.5), Cm (-1.0), Cp (+1.5) and C0 fail.
- My unscored expectation (C1 at 40 Hz, C0 at 60 Hz) was wrong at both rates.

**What the test measured, read after it.** A static target's hits lie on its surfaces whatever the
ray origin, so moving the origin cannot move them 0.9 to 1.4 m off the car (half its width is
about 0.95 m). The shift is therefore the transform the points were placed with, not the cast's
origin: the test measured the placement transform, and the predictions named it the cast. Read
that way, the points are placed with the last write's transform at both rates, at about 0.91 of
its offset (0.908 of 1.0 m, 1.360 of 1.5 m). With the key off the last write is the frame end's
pose, so the placement alone does not make the (n - 1)-substep lag; the cast's origin is still
unmeasured. These readings are not results; the next step needs its own predictions.

## The cast's origin from ring heights: predictions before the runs (243, 2026-11-30)

**Why ring heights.** A placement transform translated along x moves a point's x and leaves its z.
The cast's origin sets z: a ring at elevation e hits a vertical face at z = z_s + tan(e) d, with d
the horizontal distance from the origin. With the origin o nearer the face, z moves by -tan(e) o.
Range does not separate the two: if the points are placed through the placement transform, their
range is from its origin too.

**The runs.** RG_40 and RG_60: MK_40's and MK_60's setup exactly (FE_OFF_40 and FE_OFF_60 at
c16121ff, the key off, the same hygiene), with aib-196-debug-ring.patch (NAS diagnosis plan
folder; never on aib main), which is the marker patch with the offset along the car's x: every
other frame, once the ego stands after its drive, the lidar is written at substep i at (i + 1) x
0.5 m toward its rear, where target_b's front face is (about 26 m behind). A pure translation:
the patch composes it with the identity rotation.

**The reader** (ring196.py, NAS). Per standing scan, target_b's front face (points within 0.15 m
of its largest x) through the truth's pose into the map; per channel with at least 4 face
points, the median z. Per ring and marked scan, o_cast = -(z - z_unmarked) / tan(e), with tan(e) =
(z_unmarked - z_sensor) / d from the unmarked scans; and the face's x shift, which is o_place if
the points are placed through the placement transform. Checked on FE_ON_60's recording (no
marker), as 133 asked before predictions:
- two rings (66 and 67) on the face in at least 80 % of the 848 standing scans, their z medians
  0.3731 and 0.5241 m, p10 to p90 within 0.3 mm (the bar was 1 cm);
- the face leans 1.75 cm over the 15 cm between them (about 6.6 degrees), which biases o_cast by
  about 0.6 %;
- the ego's yaw while standing is 0.30 degrees, steady: the offset is along the face's normal to
  within 0.5 %.
At about 26 m, tan(e) is about -0.05 and 0.5 m of origin moves a ring by about 2.8 cm, a hundred
times its spread.

**Predictions,** o_cast's median over the marked scans' ring estimates, within 0.2 m, with at
least 80 % of the estimates within 0.2 m of it:
- C1, the first write: +0.5 m at both rates;
- Cm, the middle write at 60 Hz: +1.0 m;
- Cn, the last write: +1.0 m at 40 Hz, +1.5 m at 60 Hz;
- Cp, the previous frame's last write: -1.0 m at 40 Hz, -1.5 m at 60 Hz;
- C0, no write: 0.
The face's x shift is reported beside it with no prediction (the marker test put the placement
at the last write). Timebox (133): if this does not localise the cast at 60 Hz, 196's state goes
to the user for a decision, with no further probe.

## The ring test scored: no estimate, so the cast is not localised (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 ring
(118)/, 166 files, SHA256SUMS checked). MK's setup and hygiene with aib-196-debug-ring.patch
(f2c8539b); gate-c5c and its aib clean at c16121ff and 51515a07 before and after; the key off.
Marked frames: 427 at 40 Hz, 426 at 60 Hz. ring196.py (5d2551c0) as written.

| run | standing scans | rings in 80 % of unmarked scans | o_cast estimates | o_cast median | face x shift median |
|---|---|---|---|---|---|
| RG_40 | 852 | 2 (66, 67) | 1 | +5.101 m | +0.064 m |
| RG_60 | 848 | 3 (65 to 67) | 0 | none | +0.157 m |

**Scored as written:** no hypothesis holds at either rate. At 40 Hz the one estimate (+5.1 m) is
in no window and is not 80 % of anything; at 60 Hz there is none. By the timebox, there is no
further probe.

**Why there is no estimate** (a look at RG_60's first standing scans, after scoring). A marked
scan holds about half of target_b's points (40 to 46 in its box, against 87 to 97 unmarked), and
its face points fall on other rings (67 to 69, one to seven each, against 64 to 66 with five to
eight each), so no ring is on the face in both. Moving the lidar 0.5 to 1.5 m within one frame is
also a sensor moving at 30 to 90 m/s, which the RTX lidar may render as such; the test assumed a
pose per write. That is a reading, not a result.

## Issue 196's state, for the user's decision (243, 2026-11-30)

**Measured.**
- The lag is (n - 1) physics substeps a render, exactly, with motion BVH off: 0.4, 24.9 and 33.8
  ms on target_a at 20, 40 and 60 Hz, and again at main's pins (0.3, 24.7, 33.6). On fixture_c170
  it is flat in speed and all of it is the ego's pose (the targets are parked).
- Motion BVH is no remedy: it adds a lead of about 19 ms whatever n and leaves the lag.
- aib's `isaac.frame_end_pose` (on main, off by default) removes it at 40 Hz (24.7 to 1.0 ms) and
  not at 60 Hz (33.6 to 33.9 ms), though its writes were right in every frame. Why is not known:
  the marker test measured the points' placement (the last write, at both rates), and the ring
  test could not read the cast's origin.
- The stock NVIDIA repro does not show it; the report is drafted and kept internal.
- Not measured here: the large scene's azimuth-dependent part and its 1-in-8 no-lag mode, and the
  lag of moving bodies (SSv2's NPCs).

**The options,** each with its cost:
1. **Physics at 40 Hz with `frame_end_pose` on.** Measured lag about 1 ms on c170. Cost: the
   vehicle's dynamics, the ECU's controllers and the tyre contact are tuned and checked at 60 Hz,
   so vehicle_check, the physical verdicts and the T3 references are redone at 40 Hz; and the
   large scene's modes are unmeasured under it.
2. **Physics at 20 Hz.** Lag about 0, no key needed. The same re-validation at a 50 ms step, which
   may be unstable at speed or on rough ground.
3. **A correction in aib by the known lag.** Since the lag is exactly (n - 1) substeps with
   motion BVH off, aib could correct each scan by the ego's motion over that time (the stamp
   unchanged, unlike L2). Cost: aib code with tests and a gate; on the large scene the azimuth
   part stays and the no-lag mode would be over-corrected unless it is detected.
4. **Live with it, named in every result.** No code; each Isaac result carries its measured lag,
   and comparisons stay within a rate and mode.
5. **Send the NVIDIA report** (kept internal now), with the stack's numbers only.

## The fix chosen: physics at 40 Hz with `frame_end_pose` on; the plan and its predictions (243, 2026-11-30; before any code)

The user chose option 1 (2026-11-30, in 243's session and in 133's). Nothing below changes until
this section is on main; then the code lands in order (aib, scensim_isaac_world, scensim's pins),
each with tests, the gate and 133's OK at each push.

**The defaults that change.**
- aib: `Lidar`'s `frame_end_pose` defaults to `auto`: on only when a frame has exactly 2
  substeps, the one case measured to work, and off otherwise (it did nothing at 3, and 6 or 12
  are unmeasured). An explicit true or false in a rig wins. The value chosen is logged once, when
  the frame's substeps are first counted. Tests for 1, 2, 3 and 6 substeps a frame, and for an
  explicit true and false. `aib.runner`'s `--physics-dt` defaults to 1/40 (the runner under
  `just isaac-ego` and `just vehicle-check`).
- scensim_isaac_world: `world_server.py`'s `--physics-hz` and `launch/world_server.launch.py`'s
  `physics_hz` default to 40; world.py's comment.
- scensim: the pins; `component.py`'s fallback for a component's per-call budget (60.0) to 40.0;
  the justfile's usage line for `just isaac-world`; the defaults named in
  docs/how-to/configure.md and docs/reference/project-file.md.
- A testbench that sets `isaac.physics_hz` keeps it: in this repository drift_lap (240) and the
  RoboRacer car's testbenches (240, its README). 241's W-series and issue 217 build their own
  World at 240 Hz and read neither default (241, 2026-11-30). W20 runs aib.runner at an explicit
  1/240 s, 6 or 12 substeps a frame, where `auto` is off. So none of them changes in this step.

**Continuity.** Every Isaac number before this change that ran at the default rate was made at
60 Hz: 180's lap, the issue 196 measurements, the T3 Isaac references, 054's manoeuvres and the
Isaac studies on default testbenches. A testbench or tool that sets its own rate is unchanged. A
study comparing across the switch re-runs its reference at 40 Hz or names the rate of each side.
No reference is re-recorded without 133's OK.

**The re-validation, fixed before the runs.** Each check runs at 60 and at 40 Hz on the same pins
(the change's own, with `isaac.physics_hz` set for the 60 Hz side), on a GPU no other user is on.
- V1, vehicle_check (`just vehicle-check`, autoware_sim_check's steps: the start, accelerations
  +1, +2, +3 and brakings -1, -2.5, -4 m/s2 against the 0.35 m/s2 tracking limit, the steering
  sweep against 0.02 rad and the yaw share 0.15): every step that passes at 60 Hz passes at 40.
- E1, an emergency stop: manoeuvres.py `brake` on the dry pad (8 m/s2 asked from 40 km/h, the
  ECU's default calibration): at both rates `mean_decel` at least 4.0 m/s2 (EV8's car bound,
  params.yaml `b_bound`), `distance_m` at 40 Hz within 5 % of 60 Hz's, and `heading_change_deg`
  within 1 degree of 0.
- E2, split-mu braking: `brake` on the split pad (left wheels in mud): at 40 Hz
  `heading_change_deg` within 2 degrees of 60 Hz's, `sideways_m` within 0.3 m of it, and
  `distance_m` within 10 %.
- E3, an ESC lane change: `dlc` on the dry pad at 80 km/h with `ECU='{"esc_enabled": true}'`:
  it completes at both rates, and at 40 Hz `max_path_error_m` is within 0.2 m of 60 Hz's and
  `peak_sideslip` within 1 degree of it.
- T1, the T3 Isaac references (isaac_basic, isaac_road_physics, isaac_rough_road; 243's): each
  passes at 40 Hz against its 60 Hz reference by its own compare rules. isaac_rough_road at speed
  is the stability case. A failed band is reported; the reference is not re-recorded without
  133's OK.
- D1, the lag at the new defaults: fixture_c170 with no ego config and no `physics_hz` in the
  testbench: L on target_a within 3 ms of 0 and c within 10 mm (fit196); RTF and frame wall p90
  reported.

**Not covered.** The ECU's controllers (ABS, ESC, traction control) run once a substep, so at 40
Hz their step is 25 ms, not 16.7. E1 to E3 cover braking, split-mu and a lane change on flat
pads; mud, ice, rough ground under braking and the drift sequence (roadmap 057) are not re-run
here. The large scene's lag (its azimuth part and its no-lag mode) and the lag of moving bodies
stay unmeasured.

## The 40 Hz ECU checks scored: E1 and E2 hold, E3 fails as written (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 40 Hz ECU
checks (118)/, 28 files, SHA256SUMS checked). scensim c2b55cf4 (aib ee539fb3, scensim_isaac_world
ca02386a), rebuilt clean; scensim_isaac_world's spikes/manoeuvres.py through run_spike.sh, with only
PHYSICS_HZ (60 or 40), PADS, MANOEUVRES and, for E3, ECU='{"esc_enabled": true}' set.

| case | 60 Hz | 40 Hz |
|---|---|---|
| dry brake: distance_m, mean_decel, heading_change_deg | 8.31, 7.71, 0.0 | 8.36, 7.53, 0.0 |
| split brake: heading_change_deg, sideways_m, distance_m | -4.37, -0.148, 10.95 | -4.19, -0.142, 11.10 |
| ESC lane change: max_path_error_m, peak_sideslip, error | 0.70, +2.407, none | 0.67, -2.380, none |

**Scored as written:**
- E1 holds: mean_decel 7.71 and 7.53 m/s2 (at least 4.0), distance_m +0.6 % (within 5 %),
  heading_change_deg 0.0 at both rates (within 1 degree of 0).
- E2 holds: heading_change_deg 0.18 degrees apart (within 2), sideways_m 0.006 m apart (within
  0.3), distance_m +1.4 % (within 10 %).
- E3 fails: it completes at both rates and max_path_error_m is 0.03 m apart (within 0.2), but
  peak_sideslip is +2.407 at 60 Hz and -2.380 at 40 Hz, 4.79 degrees apart, not within 1.

**What the failing number is.** manoeuvres.py's `peak` returns the signed value of the largest
magnitude. A double lane change swings the car both ways with near-equal sideslip, so which side
wins is a near tie: the magnitudes are 2.407 and 2.380 degrees, 0.03 apart. The prediction named
the signed peak, which cannot tell a sign flip of a near tie from a different car. As written E3
fails; the decision on the revert the plan names for a failed check is the user's.

## V1 scored: it fails at 40 Hz (243, 2026-11-30)

**The runs** (118, 2026-11-30; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 vehicle_check
(118)/, 60 files, SHA256SUMS checked). One aib workspace at 87f63206 (deps autoware_sim_vehicle
7c4c721c, sim_vehicle_ecu 99505b05, sim_vehicle_spec 9ceb8cbc), `just vehicle-check` with the stock
ego and only `physics_dt:=` changed: V1_60 at 1/60 s (3 substeps, frame_end_pose off) and V1_40b at
0.025 s (2 substeps, frame_end_pose on). The planned V1_40 on scensim's tree was dropped for this
like-for-like pair.

| step | 60 Hz: measured (error) | 40 Hz: measured (error) |
|---|---|---|
| accel +2.0 m/s2 | 1.996 (-0.004), pass | 1.054 (-0.946), **fail** |
| brake -2.5 m/s2 | -2.377 (+0.123), pass | -0.582 (+1.918), **fail** |
| brake -4.0 m/s2 | -3.673 (+0.327), pass | -3.627 (+0.373), **fail** |

Every other step passes at both rates: the contract, the start, accel +1.0 and +3.0, brake -1.0,
and all six steering steps (yaw_share_off at most 0.040 in size).

**Scored as written: V1 fails.** Three steps that pass at 60 Hz fail at 40 Hz.

**What the failures are.** Brake -4.0 is the same error at both rates, 0.327 against 0.373, on
either side of the check's 0.35 m/s2 bound. Accel +2.0 and brake -2.5 are not: the car reached about
half of the +2.0 step and a quarter of the -2.5 step at 40 Hz, while the steps either side of them
(+1.0, +3.0, -1.0) track within 0.005. That is one run per rate; whether it repeats, and where in
the drive unit or the brake path it comes from, is not yet known. The decision on the revert the
plan names for a failed check is the user's.

## The 40 Hz drive and brake failure: the PhysX substep, scored (243, 2026-11-30)

**The repeat** (118; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 vehicle_check (118)/,
V1_40c and V1_60b; the same aib workspace at 87f63206, nothing rebuilt). Predictions in 243's brief
before the run: R1, accel +2.0 fails again within 10 % of 1.054; R2, brake -2.5 fails again within
10 % of -0.582; R3, brake -4.0's error in [0.30, 0.45]; R4, every other 40 Hz step passes; R5, the
60 Hz repeat passes every step. **Scored as written:** R1 fails (1.221: it failed again, 16 % off),
R2 fails (-0.692: failed again, 19 % off), R3 holds (0.313), R4 holds, R5 holds (V1_60b repeats V1_60
to within 0.01). The 40 Hz failure repeats in kind, not in size.

**The cause, read from the code** (243 and a read-only helper; a reading, then tested below). The
PhysX vehicle runs a fixed 8 substeps in each physics step (aib `vehicle.py`, the spec's
`isaac.physx.substeps`), so 40 Hz makes each 3.125 ms against 2.08 ms. The wheel's spin against the
tyre has a time constant of 0.221 ms x (v + d) (wheel inertia 1.116 kg m2, longitudinal stiffness
45.2 kN per unit slip, d the spec's `min_active_slip_denominator`, 1.0 since the spec's 21bf3dc for
issue 100, 4.0 before). If PhysX integrates it explicitly (assumed, not verified), a substep longer
than twice that is unstable: below about 3.7 m/s at 2.08 ms and 6.1 m/s at 3.125 ms, where
vehicle_check judges at 0.5 to 5.5 m/s. The tyre's force saturates past its linear slip, so the wheel
chatters within bounds rather than diverging, and the chatter grows with the substep: the claim is
that at 3.125 ms it crosses the onboard computer's slip thresholds (traction control 0.25, ABS 0.2,
regen slip control 0.15), which cut drive or regen, and one ABS trip holds regen off for the rest
of a stop. Nothing inside a frame reads the wall clock or a random source; the run-to-run spread
comes from the phase at which vehicle_check's wall-clock publisher starts each step.

**The test** (118; NAS, the same folder's diag/, 187 files, SHA256SUMS checked). Spec copies with one
line changed, rigs regenerated by `aib.gen`, two runs each. Predictions in the brief before the run:

| run | physics | PhysX substeps (each) | d | prediction | result |
|---|---|---|---|---|---|
| A | 40 Hz | 12 (2.08 ms) | 1.0 | A1: both exit 0; A2: every longitudinal error within 0.05 of V1_60's; A3: accel +2.0 within 0.02 between runs | A1 **fails** (both exit 1, on brake -4.0 alone: 0.376, 0.365); A2 holds (0.049, 0.038); A3 holds (0.001) |
| B | 60 Hz | 5 (3.33 ms) | 1.0 | B1: both exit 1; B2: in each, accel +2.0, brake -2.5 or accel +3.0 off by more than 0.35 | B1 holds; B2 holds (accel +2.0 1.271, 1.172; accel +3.0 1.824, 1.467) |
| C | 40 Hz | 8 (3.125 ms) | 4.0 | C1: both exit 0 | C1 **fails** (C1 exits 1 on the lidar rate contract alone; every drive and brake step passes in both) |

**What it shows** (read after the runs). A against B separates it: the PhysX substep's length decides,
not the onboard computer's step. 40 Hz with 2.08 ms substeps tracks as 60 Hz does, and 60 Hz with
3.33 ms substeps fails as 40 Hz did, worse. C, the denominator back at 4.0 with 8 substeps at 40 Hz,
tracks too, which fits the link to issue 100's change; it is weaker evidence, since d also moves the
tyre's low-slip behaviour (every steering step's yaw share moved to -0.019 in C). A 40 Hz default
would need the 2.08 ms substep, 12 a step (the same 480 PhysX vehicle substeps a second as 60 Hz with
8), and is the user's choice for later.

**Open, separate from the rate.**
- **Brake -4.0 sits on its bound at every setting**, 0.31 to 0.38 against 0.35, the default 60 Hz
  included (V1_60 0.327, V1_60b 0.307). Its pass or fail is noise about the bound, not a rate
  effect; it is a finding of its own.
- **The low-speed margin at 60 Hz.** By the same reading, 60 Hz with 8 substeps is below its
  stability speed under about 3.7 m/s since issue 100's d = 1.0. It tracks there today; a change
  that lengthens the PhysX substep or softens the wheel would meet it first. Runs at higher rates
  (W20 at 240 Hz) have shorter substeps and are not affected.
- **The lidar's rate contract** failed in B2 (10.9 Hz) and C1 (15.7 Hz, against at least 16) and in no
  other run. Unexplained and not scored.

## Plan: 40 Hz physics with 12 PhysX vehicle substeps, predictions fixed before the runs (243, 2026-11-30)

The user's choice (2026-11-30): try 40 Hz physics with 12 PhysX vehicle substeps a physics step,
then decide on the results. Each vehicle substep is then 2.08 ms, as at 60 Hz with 8 (480 a second
either way), run A above tracked as 60 Hz does, and the lidar's frame-end pose applies (2 physics
substeps a frame). **No default changes before the user decides.**

**The setup.** One pin set for every check and both sides: scensim main once aib d36e3037 (the
runner's per-frame wall times, which the cost check needs) is pinned there, over the 60 Hz revert;
built once, nothing changed between runs. The brief names the SHAs. The 60 Hz side is the
stock car (8 substeps) at 60 Hz. The 40 Hz side is a copy of the spec with only
`isaac.physx.substeps: 12`, its rig from `aib.gen` and an ego config naming that rig, at 40 Hz:
`physics_dt:=0.025` for vehicle_check, `PHYSICS_HZ=40` and `EGO_RIG=<the rig>` for
scensim_isaac_world's spikes/manoeuvres.py, and `isaac: {ego: <the ego copy>, physics_hz: 40}` in a
copy of each testbench. `frame_end_pose` stays `auto`: on at 2 physics substeps a frame, off at 3.
Every other setting is the default. Runs on 118, under its user's OK, with no other user on its GPU.

**Checks and predictions.** Scored as written; a setup failure (a rig refused, a runner that does
not start) is recorded and not scored, and the run is repeated once the setup is fixed.

| check | runs | prediction |
|---|---|---|
| V1, vehicle_check | 2 at each setting | V1a: every step except brake -4.0 passes in all four runs. V1b: each longitudinal step's error at 40 Hz is within 0.05 of the mean of the two 60 Hz runs' (brake -4.0 included). Brake -4.0 is judged by V1b alone: it sits on its 0.35 bound at every setting (above), so its pass or fail is not scored |
| E1, emergency stop (dry) | 1 at each | mean_decel at least 4.0 m/s2 at both; distance_m within 5 % of 60 Hz's; heading_change_deg within 1 degree of 0 |
| E2, split-mu braking | 1 at each | heading_change_deg within 2 degrees of 60 Hz's; sideways_m within 0.3 m; distance_m within 10 % |
| E3, double lane change with ESC at 80 km/h | 1 at each | completes at both with no error; max_path_error_m within 0.2 m of 60 Hz's; the magnitude of peak_sideslip (its absolute value: `peak` returns the signed value of the largest magnitude, which cannot tell a near tie from a change) within 1 degree of 60 Hz's |
| D1, the lidar's lag on fixture_c170 | 1 at each | fit196's L within 3 ms of 0 and c within 10 mm at 40 Hz; L between 28 and 40 ms at 60 Hz (two substeps of 1/60 s, as measured before) |
| T1, 243's Isaac references | isaac_basic, isaac_road_physics, isaac_rough_road, once at each | every reference passes its own compare rules (scenarios/t3-references) at both settings |
| cost | the aib runner headless, flat ground, not paced, 120 s of sim time, 3 at each | the 40 Hz side's real-time factor at least 0.95 of 60 Hz's (median of three), and its p90 frame time at most 1.05 of 60 Hz's |

The cost check needs the runner to write each frame's wall time: a small aib change (an option for
a per-frame time file, tests first, gated) lands before those runs. The real-time factor is the sim
time over the wall time between the runner's first and last frames.

**What each result leads to.**
- Every prediction holds: recommend 40 Hz with the 2.08 ms vehicle substep as the default; the lidar's
  lag at the default rate falls from about 34 ms to about 1 ms at the same vehicle cost.
- V1 or E1 to E3 fails: recommend staying at 60 Hz. A safety check outranks the lidar.
- D1 fails (the lag is not removed): recommend staying at 60 Hz; the change would buy nothing.
- Only T1 fails: recommend no change until the user decides whether the references are re-recorded
  (243 owns them; 133's OK first), with the failing comparisons named.
- Only the cost fails: report the measured cost against the lag removed; the user decides.

**One design choice the results leave to the user.** `isaac.physx.substeps` counts substeps per
physics step, whatever the rate. Setting it to 12 in the spec would also make 240 Hz runs (W20)
take 12 substeps of 0.35 ms, half again the PhysX vehicle cost there, and it moves the car's
`isaac_physics_hash` for every Isaac reference. The alternative is for aib to take at least the spec's
count and more when the physics step is longer, so that no vehicle substep exceeds 2.08 ms: 12 at
40 Hz, 8 at 60 Hz and 240 Hz as now, a code change with its own tests and no change to any
reference.
The plan measures the setup either way gives at 40 Hz; which one a default would use is decided
with the results.

## Does the frame-end pose work on fixture_c170? Predictions before the runs (243, 2026-12-01)

**Why.** In the 40 Hz / 12-substep re-validation (above), D1 on fixture_c170's targets (step 3's
proj196_hz40) read L +25.6 ms [25.4, 25.8], c +1.5 mm, with the world server's log showing
"lidar top: frame_end_pose on (auto; 2 substeps a frame)" and "PhysX vehicle: physx_substeps 12/12":
the lag of 40 Hz without the fix (24.9 ms). The fix's only measurement, 24.7 to 1.0 ms
(FE_OFF_40 and FE_ON_40, above), was on target_a in the motion BVH pair's 40 Hz testbench (sha256
abad91e0), at aib 51515a07 with the key set true. D1's prediction carried that result to a scene the
fix was never measured on: an error of the plan, and D1 is scored as written all the same. The code
is not the difference: with the key on, `FrameSubsteps.ahead()` and the lidar's write are the same
in 51515a07 and today's aib; `auto` only decides `on` from 2 substeps a frame, which the log shows.
The whole case for 40 Hz with 12 substeps is the lidar fix, so **the recommendation on it waits for
these runs**, whatever the other checks show.

**The runs** (118, at scensim 357c98a0, after the re-validation's runs; one each, read with fit196
on target_a for (a) and (b), on fixture_c170's targets as D1 for (c)):
- (a) FE_ON_40's testbench (abad91e0) at 40 Hz, the key `auto`, 8 PhysX vehicle substeps.
- (b) the same with `vehicle: {physx_substeps: 12}`.
- (c) proj196_hz40 (D1's scene) at 40 Hz, 8 substeps, the key forced true in the ego config
  (`sensors: {top: {isaac: {frame_end_pose: true}}}`).
Each run quotes its "lidar top: frame_end_pose ..." and "PhysX vehicle: physx_substeps ..." lines;
a run without them is a setup failure and not scored.

**Predictions** (the scene hypothesis):
- F1: (a) L within 3 ms of 1.0 ms, as FE_ON_40.
- F2: (b) L within 3 ms of (a)'s.
- F3: (c) L within 3 ms of 24.9 ms, as D1's scene without the fix.

**What each outcome means.** F1, F2 and F3 hold: the fix works on target_a's scene and not on
fixture_c170's, whatever the substeps; 40 Hz buys the fix only on some scenes, and that goes to the
user before any recommendation. F1 fails (about 25 ms): something since 51515a07 changed the cast,
and the fix as landed works nowhere; diagnosis before anything else. F2 fails with F1 holding: the
12 vehicle substeps undo the fix, which would rule out 40 Hz with 12. F3 fails with F1 holding (c
near 1 ms): the scene is not it, and D12's lag comes from `auto` or the 12 substeps; (b) says which.

## 40 Hz with 12 vehicle substeps, scored: V1 and D1 fail, E1 to E3 and the cost hold (243, 2026-12-01)

**The runs** (118, 2026-12-01; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-11-30 issue 196 40Hz-12
revalidation (118)/, 583 files, SHA256SUMS checked). One build: scensim 357c98a0 (aib 2ba58927,
scensim_isaac_world 8419f022), aib built in its own workspace, every run under `env -i` on GPU 0. The
40/12 side set its substeps through an ego config's `vehicle: {physx_substeps: 12}` (the plan's
spec copy would have changed spec_hash, which the bridge refuses); each ego file differs from aib's
`ego.yaml` in its `rig:` line and that key alone. Every run's proof of its substeps, read back from
the built PhysX vehicle ("PhysX vehicle: physx_substeps 8/8" or "12/12"): V1 and the cost from the
runner's log, E1 to E3 from Kit's log (manoeuvres.py's own log has no INFO lines), D1 from the world
server's log.

| check | 60 Hz, 8 substeps | 40 Hz, 12 substeps |
|---|---|---|
| V1, longitudinal errors, two runs (accel +1, brake -1, accel +2, brake -2.5, accel +3, brake -4) | -0.003, 0.013, -0.005, 0.126, -0.008, 0.278 / -0.003, 0.013, -0.003, 0.124, -0.008, 0.361 | -0.003, 0.015, -0.005, 0.140, 0.001, 0.300 / -0.003, 0.016, -0.003, 0.153, -0.008, 0.395 |
| E1 dry brake: mean_decel, distance_m, heading | 7.71, 8.31, 0.0 | 7.08, 8.36, 0.0 |
| E2 split brake: heading, sideways_m, distance_m | -4.37, -0.148, 10.95 | -4.12, -0.141, 11.10 |
| E3 lane change with ESC: max_path_error_m, peak_sideslip | 0.70, +2.407 | 0.67, -2.391 |
| D1 fixture_c170, both targets: L, c | +33.6 ms [33.4, 33.8], +2.3 mm | +25.6 ms [25.4, 25.8], +1.5 mm |
| cost, three runs: real-time factor; p90 frame time | 1.639, 1.620, 1.629; 35.3, 37.0, 36.5 ms | 1.826, 1.823, 1.859; 33.9, 33.3, 31.7 ms |

**Scored as written:**
- V1a holds: every step but brake -4.0 passes in all four runs, the contract and the six steering
  steps included.
- V1b **fails**: each 40 Hz longitudinal error is within 0.05 of the two 60 Hz runs' mean but brake
  -4.0 in the second 40 Hz run, 0.395 against 0.320 (0.075 off).
- E1 holds: mean_decel 7.71 and 7.08 (at least 4.0), distance +0.6 %, heading 0.0 at both.
- E2 holds: heading 0.25 degrees apart, sideways 0.007 m apart, distance +1.4 %.
- E3 holds: completes at both, the path error 0.03 m apart, the peak sideslip's magnitude 0.016
  degrees apart.
- D1 **fails**: at 40 Hz L is +25.6 ms, not within 3 ms of 0 (c +1.5 mm is within 10 mm); at 60 Hz L
  +33.6 ms is within 28 to 40 ms. The world server's log shows "lidar top: frame_end_pose on (auto; 2
  substeps a frame)": the fix was on and the lag stayed. The prediction carried target_a's result to a
  scene the fix was never measured on (the section before), an error of the plan.
- T1: not run. Every suite failed to start on host 118 at 60 Hz (issue 221), so none ran at 40 Hz;
  a setup failure, not scored. It is to run on host 241, at both rates.
- The cost holds: the median real-time factor at 40 Hz is 1.12 times 60 Hz's (1.826 against 1.629),
  and the median p90 frame time 0.91 times (33.3 against 36.5 ms); every 40 Hz run is better than
  every 60 Hz run on both.

**Read after the runs.**
- V1b fails on brake -4.0 alone, the step that sits on its bound at every setting (above). The two
  60 Hz runs alone differ on it by 0.083, more than V1b's 0.05: the bound was tighter than the step's
  own run-to-run spread. Every other longitudinal step is within 0.03 of 60 Hz.
- E1's 40 Hz stop decelerates 8 % less on average (7.08 against 7.71 m/s2) over the same distance
  within 0.6 %, and its dry peak sideslip is 1.6 degrees against 0.05: within E1's bounds, noted.
- D1's lag at 40 Hz with the fix on equals 40 Hz without it: on fixture_c170 the fix did nothing.
- 40 Hz with 12 substeps is cheaper than 60 Hz with 8, not dearer: fewer render frames are not the
  saving (both render 20 a second); fewer physics steps a second outside the vehicle (40 against
  60) are the likely one.

**What it leads to, by the plan's rules.** V1 failing and D1 failing each lead to staying at 60 Hz.
As 133 noted, the whole case for 40 Hz with 12 substeps is the lidar fix: the recommendation waits
for runs (a) to (c), which say whether the fix works on any scene but target_a's, and goes to the
user with them. Until then the default stays 60 Hz with 8 substeps.

**A correction to the premise, written after the predictions and before the results** (243,
2026-12-01, on 118's note as (a) to (c) started). FE_ON_40 did not run on another scene: its
testbench, "the motion BVH pair's 40 Hz testbench copy" (sha256 abad91e0), is step 3's
proj196_hz40, D1's own 40 Hz project (checked: its testbench.yaml sums to abad91e0a68c18a2), and
its "target_a" is fixture_c170's target_a, which D12 read alone at +26.0 ms. So the scene is not
what separates FE_ON_40 (+1.0 ms) from D12 (+25.6 ms). What does: the pins (FE_ON_40 at c16121ff,
aib 51515a07 and scensim_isaac_world 184a9431; D12 at 357c98a0, aib 2ba58927 and
scensim_isaac_world 8419f022), the key (`true` in the ego config against `auto`), and the PhysX
vehicle substeps (8 against 12). F1 to F3 stand as written and are scored as written; what each
outcome means is read again here:
- (c) is FE_ON_40's setup at today's pins: the key `true`, 8 substeps. Near 1 ms, the pins are not
  it; near 25 ms (F3 as written), something between c16121ff and 357c98a0 undid the fix even with
  the key forced.
- (a) differs from (c) only in the key, `auto` against `true`. With (c) near 1 ms, (a) near 25 ms
  puts it on `auto` (its log says on, 2 substeps a frame; the cause would then be in how it acts,
  not what it decides).
- (b) differs from (a) only in the 12 substeps. With (a) near 1 ms, (b) near 25 ms puts it on them.

## The frame-end runs (a) to (c) scored: the key does nothing at today's pins, even forced (243, 2026-12-01)

**The runs** (118, 2026-12-01; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-12-01 issue 196 frame-end
scene check (118)/, 579 files, SHA256SUMS checked). scensim 357c98a0 (aib 2ba58927,
scensim_isaac_world 8419f022), rebuilt clean; each run a copy of proj196_hz40 (testbench
abad91e0) with only its ego file added; motion BVH off (no ISAAC_KIT_ARGS); 118's GPU 0.

| run | proof lines (the world server's log) | target_a: L, c | both targets: L |
|---|---|---|---|
| (a) `auto`, 8 substeps | frame_end_pose on (auto; 2 substeps a frame); physx_substeps 8/8 | +24.9 ms [24.4, 25.3], +7.6 mm | +24.8 ms |
| (b) `auto`, 12 substeps | on (auto; 2 substeps a frame); 12/12 | +24.9 ms [24.6, 25.2], +6.4 mm | +25.0 ms |
| (c) `true`, 8 substeps | on (the rig's; not yet counted substeps a frame); 8/8 | +25.5 ms [25.2, 25.8], +3.5 mm | +25.2 ms [25.0, 25.4] |

(c)'s lidar line says "not yet counted": with the key forced, `on` is known before the first frame
is counted, so the line is logged then. It is the key working as coded, not a missing proof.

**Scored as written:** F1 **fails** ((a) +24.9 ms, not within 3 ms of 1.0); F2 holds ((b) +24.9,
as (a)); F3 holds ((c) +25.2 on both targets, within 3 ms of 24.9).

**What it shows** (read by the correction above). (c) is FE_ON_40's setup at today's pins, and the
lag stays: the key does nothing now, forced or `auto`, at 8 substeps or 12. Yet between FE_ON_40's
pins and today's the code the key runs through is the same: aib 51515a07 to 2ba58927 changed the
key's default and its log line, and scensim_isaac_world 184a9431 to 8419f022 its default physics
rate, which the testbench sets itself. FE_ON_40 ran on the same host (newslab-118-server, GPU 0, an
RTX 4090 on driver 615.71.09), on the same testbench and target. Left: FE_ON_40's +1.0 ms does not
reproduce (it ran once), or something else between its run and these changed the cast: scensim's
own code from c16121ff to 357c98a0 (the stack, the bridge, how the testbench's ego config reaches
the world server), something on the host outside the driver (Isaac's caches, another library), or
the run setup (118's fe196.sh against fesc.sh).

**By the plan's rules 40 Hz with 12 substeps is already "stay at 60 Hz"** (V1b and D1 failed). What
follows decides only whether the `frame_end_pose` key does anything at all.

**The reproduction, predictions before it** (118, under its user's OK): FE_OFF_40 and FE_ON_40 again
at scensim c16121ff exactly (aib 51515a07, scensim_isaac_world 184a9431), with fe196.sh's setup
unchanged, on the same host and GPU.
- R1: FE_ON_40's target_a L within 3 ms of 1.0 ms.
- R2: FE_OFF_40's target_a L within 3 ms of 24.7 ms.

R1 fails (with R2 holding): FE_ON_40's result does not reproduce; the key is recorded as unproven,
and the work on it stops. R1 holds: the fix worked at c16121ff and not at 357c98a0 on this host; a
bisect of scensim's commits between them (the submodules held at FE_ON_40's pins), timeboxed to a
few hours. R2 failing too would mean the host itself moved since 2026-11-30, and neither run reads.

## The reproduction scored: FE_ON_40's +1.0 ms does not reproduce; the key is unproven (243, 2026-12-01)

**The runs** (118, 2026-12-01; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-12-01 issue 196 frame-end
repro (118)/, 398 files, SHA256SUMS checked). scensim c16121ff exactly (aib 51515a07,
scensim_isaac_world 184a9431), rebuilt clean; 118's fe196.sh and fe196run.sh as they ran on
2026-11-30, changed only in the run list, the paths and the log prefix (diffs on the NAS); the same
host (newslab-118-server, GPU 0, RTX 4090, driver 615.71.09), the same testbench (abad91e0) and the
same ego files (sums as 2026-11-30's). The stack's isaac_ego.yaml held `frame_end_pose: true` in
FE_ON_40 and no key in FE_OFF_40; Kit's motion check read OFF in both.

| run | target_a: L, c | both targets: L |
|---|---|---|
| FE_OFF_40 | +25.8 ms [25.5, 26.0], +1.1 mm | +25.5 ms |
| FE_ON_40 | +24.8 ms [24.5, 25.1], +7.2 mm | +24.8 ms |

**Scored as written:** R1 **fails** (FE_ON_40 +24.8 ms, not within 3 ms of 1.0); R2 holds (FE_OFF_40
+25.8 ms, within 3 ms of 24.7).

**So, by the rule set before the runs:** FE_ON_40's +1.0 ms of 2026-11-30 does not reproduce, at its
own pins, setup, host and testbench. With (a) to (c), five runs with the key on since (D12, (a), (b)
and (c) at today's pins, `auto` or forced; FE_ON_40 again at c16121ff, forced) read 24.8 to 25.6 ms,
the lag of 40 Hz without it. **The `frame_end_pose` key is recorded as unproven: no run but one has
shown it remove the lag, and that one does not repeat.** The work on it stops here, as fixed before
the runs. Why FE_ON_40 read +1.0 ms once is not known and is not pursued.

**Where issue 196 stands.** The default is 60 Hz with 8 substeps (since 7ce607b8), and the lidar's
lag at it, about 34 ms, is unchanged: issue 196 is open, its cause measured, with no fix. aib's
`frame_end_pose` stays `auto`, which is off at 60 Hz; a later change could remove the key, or set
its default to off, as the user decides. Open items from this issue, apart from the lag:
brake -4.0 on its bound at every setting, the low-speed margin at 60 Hz since issue 100, the lidar
rate drops in B2 and C1, and issue 221 (host 118's Town01 crash). T1 at both rates runs on host 241
for the record; it cannot change the recommendation.

## T1 on host 241 scored: it fails as written on stale references, every verdict the same (243, 2026-12-01)

**The runs** (241, 2026-12-01; NAS, autoveh/logs/2026 SSv2 on CARLA/2026-12-01 issue 196 T1 on 241/,
1642 files with t3's work directories added by 241, SHA256SUMS checked). scensim 357c98a0 (aib 2ba58927, scensim_isaac_world 8419f022) in a
fresh worktree, built clean, with the Autoware overlay built and shown loaded (the running
pose_instability_detector maps third_party/autoware_overlay); 241's GPU 1, an RTX 5090 on driver
610.57.04. Three earlier tries are setup failures, not scored: the host's .env with retired names,
a missing Isaac message binding (`scensim isaac msgs` built it, with the user's OK; the listing
before and after differ only by the new package), and no overlay. The 40/12 side ran on local,
uncommitted testbench edits (`physics_hz: 40`, an ego file with `vehicle: {physx_substeps: 12}`),
reverted after. Every stack's world server logged its proof: "physx_substeps 8/8" and
"frame_end_pose off (auto; 3 substeps a frame)" at 60 Hz, "12/12" and "on (auto; 2 ...)" at 40.

**The results.** All six runs passed at both rates (town01_ego_drive, town02_ego_drive,
town01_rear_contact, after_rain, mud_and_gravel, drive_to_goal), each with its physical_verdict
judge passed. `t3.py compare` exited 1 at both rates, each suite "regressed" for one reason only:
"judge physical_verdict passed, the reference absent", on every run (six problems a side). No
verdict differs from the reference and no run is missing; the references (recorded at 36e4da4a)
predate the physical_verdict judge.

**Scored as written:** T1 **fails**: no suite passes its own compare rules, at either rate.

**Read after the runs.** The failure is the references', not the rate's: compare reads the same at
60 Hz and at 40 Hz with 12 substeps, and every verdict both sides have matches the reference. The
four references need recording again with the judge (243 owns them; 133's OK first, on the release
commit, as their rules say). The outcome of the 40 Hz study does not change: 60 Hz stays (V1b and D1).

## The key removed (243, 2026-12-01)

The user chose to remove `frame_end_pose` (aib a692c3f0): sensing.FrameSubsteps and its tests are
gone, and the lidar writes its prim at the pose after each substep, as before aib 51515a07. A rig
or an ego config whose lidar still names the key is refused by name, with why. The lag is lived
with: each Isaac run's record is to carry the lag its physics rate implies (the next change).


## The lidar rate drops: more data (241, 2026-12-01)

Issue 222's M1 ran aib's `just vehicle-check` six times on host 241 (aib 9040d182, the default
60 Hz with 8 substeps, 20 Hz frames) on a GPU 1 shared with two other users' processes (about
14.5 GB of its 32 GB, `ps` at 16:48). Four of the six exited 1 on the lidar's rate contract alone,
`/sensing/lidar/top/pointcloud_before_sync` at 14.2, 14.0, 15.1 and 13.9 Hz against at least 16.0
(runs a2, a3, b1, b3); a1 and b2 passed it. Every dynamics step passed in all six. Like B2 and
C1, unexplained; a GPU shared with other work is the one condition these runs add. NAS: `~/nas/
home/2026-12-01 issue 222 M1 (241)/` (each run's `report.json`, `check.log`, `runner.log`).
