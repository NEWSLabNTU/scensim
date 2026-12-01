# 222: V1 brake -4.0 on its bound: regen-to-friction handover

**Status:** open; a desk reading and its predictions, committed before any run (241, number
from 133, 2026-12-01). **Severity:** low. vehicle_check's brake -4.0 step reads 0.28 to 0.40
m/s^2 against its 0.35 bound at the default 60 Hz, so it passes or fails by run, and issue 196
could not score it. **Found:** 2026-12-01, in issue 196's 40 Hz / 12-substep re-validation
(243).

## What is seen

vehicle_check's dynamics run (autoware_sim_vehicle 7c4c721c, `autoware_sim_check/dynamics.py`)
brakes from 6 m/s at -1.0, -2.5 and -4.0 m/s^2. Each step is judged on a least-squares line
through the reported speed, over the samples with t >= `SETTLE` (0.8 s) and v in [0.5, 5.5]
m/s, within `TRACKING` 0.35 of the request. Issue 196's runs on host 118 (scensim 357c98a0,
aib 2ba58927), the error (measured minus requested):

| setting | brake -1.0 | brake -2.5 | brake -4.0 |
|---|---|---|---|
| 60 Hz, 8 substeps, run 1 / 2 | 0.013 / 0.013 | 0.126 / 0.124 | 0.278 / 0.361 |
| 40 Hz, 12 substeps, run 1 / 2 | 0.015 / 0.016 | 0.140 / 0.153 | 0.300 / 0.395 |

The error is positive (the car brakes less than asked), grows faster than the request, and
at -4.0 it spreads 0.08 between two runs at the same setting.

## The desk reading

Read from sim_vehicle_ecu 99505b05 (`powertrain.py`, the `ev` model), sim_vehicle_spec 9ceb8cbc
(`vehicles/tesla_model3.yaml`) and the check; no run.

1. **The car.** The `ev` model brakes regeneratively first, up to `regen_max_torque` 130 N m
   at the motor (about 2.0 m/s^2 at the wheels on 1760 kg), and fades regen linearly to 0
   across `regen_fade_speeds` [1.0, 3.0] m/s. The friction brakes take what regen gives up,
   open loop, through `dead_time` 0.08 s and `time_constant` 0.06 s: they trail the fade by
   about 0.14 s. The deficit while the car crosses the band is about the regen deceleration
   over the time to cross it, times 0.14 s:

   | request | regen share | time across 3 to 1 m/s | deficit while crossing |
   |---|---|---|---|
   | -1.0 | 1.0 | 2.0 s | about 0.07 m/s^2 |
   | -2.5 | 2.0 | 0.8 s | about 0.35 m/s^2 |
   | -4.0 | 2.0 | 0.5 s | about 0.56 m/s^2 |

   Neither ABS nor the regen slip control should act: issue 196's E1 stops at 7.7 m/s^2 on
   the same dry road, and 2.0 m/s^2 of regen on the rear axle is far from the slip control's
   0.15 release.
2. **The window.** At -4.0 the car is near 3.2 m/s when `SETTLE` ends, so the judged window
   runs from about 3.2 to 0.5 m/s, nearly all of it the fade band. At -2.5 the band is about
   a third of the window, at -1.0 under half. The window does not make the deficit; it decides
   how much of the slope it is.
3. **The spread.** The -4.0 window is about 1 s, with the lagging tail at its end. The step's
   start (t0 is the clock when the step begins; the first brake command follows on a 30 ms
   wall-clock loop, at a real-time factor of about 1.6) shifts how much of the tail the line
   sees.

## What to measure

- **M0, desk, CPU only.** Replay the brake steps through the real `Ecu` (the `ev` model, the
  shipped calibration) on a point-mass car at 480 Hz (60 Hz x 8 substeps), from the accel
  +3.0 step's end at 6 m/s. Sample the speed at the vehicle side's status rate, at 60 Hz and
  at 30 Hz, and score with `judge()`. Cases: (a) as shipped; (b) `regen_max_torque` 0; (c)
  `dead_time` and `time_constant` 0; (d) as shipped, judged with `SETTLE` 0.4 s.
- **M1, GPU, after 133 has seen M0.** vehicle_check dynamics on Isaac at 60 Hz with 8
  substeps: three runs as shipped, three with regen off (a spec copy, run through aib's own
  `just vehicle-check`, which has no bridge to refuse its `spec_hash`). Two diagnostic changes
  first, each with its tests in their own commit: vehicle_check writes each step's samples to
  its `--out`; aib logs the ECU's state (`regen_force`, the axle pressures, each ABS factor,
  the regen slip control's factor, `abs_event`) each frame of a step.

## Predictions

Scored as written once the runs are in.

- **P1 (M1).** In every -4.0 step every ABS factor and the regen slip control's factor stay
  1.0 throughout, and `abs_event` stays false.
- **P2 (M1).** The -4.0 window's first sample is at v between 2.9 and 3.6 m/s.
- **P3 (M1, as shipped).** The -4.0 deficit (the request's deceleration minus the slope over
  0.2 s pieces) is within 0.1 m/s^2 above 3.0 m/s and peaks between 0.4 and 0.8 m/s^2 between
  2.0 and 0.5 m/s.
- **P4 (M1).** With regen off, -4.0's error is within +-0.10 and -2.5's within +-0.05 in all
  three runs; as shipped, -4.0's stays at 0.25 or more in all three.
- **P5 (M0).** (a) gives the 60 Hz errors within 0.06 for -2.5 and -4.0 (the Isaac means
  0.125 and 0.320); (b) and (c) each bring -4.0 under 0.10; (d) lowers -4.0 by at least 0.08.
- **P6 (M1, as shipped).** The three -4.0 errors span at least 0.04; the three regen-off
  runs' span under 0.03.

**What follows.** P1 to P4 holding: the cause is the car's handover, a dip Autoware sees at
every stop below 3 m/s, and the check only shows it. A blending change in the ECU would
change the car's braking for every stack and study; it is the user's decision, with numbers
before and after, and not part of this issue. P1 failing: ABS or the slip control acts, and
the reading is wrong; re-plan. P2 to P4 failing with P1 holding: the window and the sampling
are the suspect; re-plan from M0 (d) and the recorded samples.
