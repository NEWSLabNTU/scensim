# 222: V1 brake -4.0 on its bound: regen-to-friction handover

**Status:** cause confirmed (M1, 2026-12-01): the ECU's regen-to-friction handover. The user
chose to plan a blending fix in sim_vehicle_ecu; landing it is the user's decision on the
numbers before and after (241, number from 133, 2026-12-01). **Severity:** low. vehicle_check's
brake -4.0 step reads 0.28 to 0.40 m/s^2 against its 0.35 bound at the default 60 Hz, so it
passes or fails by run, and issue 196 could not score it. **Found:** 2026-12-01, in issue 196's
40 Hz / 12-substep re-validation (243).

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

## M0, scored (241, 2026-12-01)

**The run.** CPU only, after the predictions (56a51500). The real `Ecu` at sim_vehicle_ecu
99505b05, its calibration from the spec as the Isaac body (`carla-0.9.16`, wheel radius 0.37 m),
on a point-mass car at 480 Hz: no tire slip, no pitch, and exactly the road load the ECU
expects. The check's own `plan`, `command`, `done` and `judge` (autoware_sim_vehicle
7c4c721c) drive it and score it. The speed is sampled at 60 Hz and at 30 Hz; the brake command
starts 0, 17, 33 or 50 ms into each step. NAS: `~/nas/home/2026-12-01 issue 222 M0 (241)/`
(`m0.py`, `m0.json`, SHA256SUMS).

Errors at 60 Hz, over the four command delays (30 Hz is within 0.01 of each):

| case | brake -1.0 | brake -2.5 | brake -4.0 | -4.0 window's first v |
|---|---|---|---|---|
| (a) as shipped | 0.022 | 0.151 to 0.158 | 0.295 to 0.313 | 3.25 to 3.46 m/s |
| (b) `regen_max_torque` 0 | 0.001 | 0.002 | 0.003 | 3.34 to 3.62 m/s |
| (c) no brake dead time or lag | -0.001 | -0.060 to -0.062 | -0.137 to -0.141 | 2.99 to 3.15 m/s |
| (d) as shipped, `SETTLE` 0.4 s | 0.020 | 0.111 to 0.116 | 0.177 to 0.188 | 4.84 to 5.06 m/s |

**P5, scored as written: three of four hold.**
- (a) holds: -2.5 at 0.151 to 0.158 against Isaac's 0.125 (at most 0.033 off), -4.0 at 0.295
  to 0.313 against 0.320 (at most 0.025 off).
- (b) holds: -4.0 at 0.003.
- (c) **fails**: -4.0 at -0.14. It is under 0.10 only as a signed number; the check judges the
  error's magnitude, and 0.14 is past 0.10.
- (d) holds: -4.0 lower by 0.12 to 0.13.

**What (c) corrects in the reading.** With the friction brakes instant, the car brakes more
than asked across the fade: the motor's own torque lag (`motor_time_constant` 0.04 s) keeps
regen above its faded target while the friction brakes already cover the whole gap. The
handover's error is the difference of two lags, the hydraulics' (0.08 s dead time and 0.06 s
lag) against the motor's (0.04 s), not the hydraulics' alone. The cause stands: with regen off,
every step is within 0.003.

**Read, not scored** (M1's predictions are scored on Isaac). In every case every ABS factor
and the regen slip control's factor stayed 1.0 and `abs_event` stayed false (P1's desk
counterpart), and (a)'s -4.0 window starts at 3.25 to 3.46 m/s (P2's). P6's spread is **not
explained by M0**: the command delay moves -4.0 by at most 0.018, against 0.083 between two
Isaac runs at the same setting. The candidates are what M0 leaves out: tire slip, pitch (the
load moving between the axles), the vehicle interface's timing, and the reported speed's real
stamps. M1's recorded samples and ECU states are to say which. The predictions stay as
committed.

## M1, scored (241, 2026-12-01)

**The runs.** aib main 9040d182 (autoware_sim_vehicle 14ee0f85, sim_vehicle_ecu 99505b05,
sim_vehicle_spec 9ceb8cbc), built in its own worktree under `env -i`; `just vehicle-check` on
241's GPU 1, shared with two other users' processes (about 14.5 GB of its 32 GB, from `ps` at
16:48), ROS domain 43, the default rate (20 Hz frames, 1/60 s physics, 8 vehicle substeps), in
the order a1 b1 a2 b2 a3 b3, 16:49 to 16:58. a: as shipped. b: regen off through the ego
config's `ecu: {regen_max_torque: 0.0}`, not the spec copy the plan names (133's OK: the same
one value, no `spec_hash` question). Each run wrote the check's samples (`--out`) and the ECU's
trace (`ecu_trace`). NAS: `~/nas/home/2026-12-01 issue 222 M1 (241)/`, 180 files, SHA256SUMS
checked.

| run | brake -1.0 | brake -2.5 | brake -4.0 | -4.0 window's first v (t, samples) | -4.0 reaches the car |
|---|---|---|---|---|---|
| a1 | 0.014 | 0.122 | 0.286 | 3.71 m/s (0.80 s, 17) | 0.10 s after t0 |
| a2 | 0.014 | 0.085 | 0.166 | 5.32 m/s (1.00 s, 25) | 0.45 s |
| a3 | 0.013 | 0.132 | 0.325 | 3.31 m/s (0.80 s, 15) | 0.05 s |
| b1 | -0.001 | -0.003 | -0.040 | 3.52 m/s | |
| b2 | -0.001 | -0.010 | -0.016 | 3.56 m/s | |
| b3 | -0.001 | -0.001 | -0.062 | 3.50 m/s | 0.05 s |

"Reaches the car": the first trace frame whose request is -4.0, after the check's t0.

**Scored as written.**
- P1 holds: in all six -4.0 steps (32 to 47 frames each) every ABS factor's lowest and the regen
  slip control's lowest stay 1.0, and `abs_event` stays false.
- P2 **fails**: a1's window starts at 3.71 m/s and a2's at 5.32, outside 2.9 to 3.6; the other
  four are inside.
- P3 is **ambiguous as written**: the prediction does not say which samples. On the judged
  window (t at least 0.8 s) it holds: above 3.0 m/s the deficit is at most 0.011, 0.057 and
  0.087, and it peaks at 0.467, 0.465 and 0.430 m/s^2 at v 1.91, 1.92 and 1.56. On the whole
  step it fails: the brakes building at the step's start give deficits of 1.2 to 7.0 above 3
  m/s. The window was chosen after the runs.
- P4 **fails** on its as-shipped half: with regen off -4.0 is within +-0.10 (-0.040, -0.016,
  -0.062) and -2.5 within +-0.05, but as shipped a2's -4.0 is 0.166, under 0.25.
- P6 **fails**: the as-shipped span is 0.159 (at least 0.04 holds), the regen-off span 0.046,
  not under 0.03.

**Read after the runs.**
- The cause stands. With regen off every brake step is within 0.06 of its request, and as
  shipped the deficit sits in the fade band at M0's size. Neither ABS nor the slip control acts.
- The spread is the command's arrival, which no prediction named. The trace shows the car
  holding the accel +3.0 request for 0.05 to 0.45 s after the check's t0; in a2 it went on
  accelerating to 7.29 m/s first. A later start puts more steady braking ahead of the fade into
  the window, and the error falls with it: 0.325, 0.286 and 0.166 for 0.05, 0.10 and 0.45 s.
  Where the delay arises is issue 223.
- Four of the six runs exited 1 on the lidar's rate contract alone, every dynamics step passing;
  recorded under issue 196's lidar rate item.

**What follows.** The handover is the car's, a dip Autoware meets at every stop below 3 m/s. The
user chose to plan a blending fix in sim_vehicle_ecu (plan first, no code); landing it is the
user's decision on before-and-after numbers, and its runs need issue 223's spread controlled.

## Plan: blending the friction brakes ahead of the regen fade (241, 2026-12-01)

The user chose to plan a blending fix in sim_vehicle_ecu (via 133, 2026-12-01): plan first, no
code, the lead a spec key so that `spec_hash` names the new car. Landing is the user's decision
on the numbers before and after.

**The design.** In `EvPowertrain.torques` (sim_vehicle_ecu 99505b05, `powertrain.py`), braking
takes regen first: `available = regen_limit(c, omega, speed)` (line 276; the fade is in
`regen_limit`, lines 97 to 111, linear from `regen_fade_high` down to `regen_fade_low`), and the
friction brakes get the rest through `split_friction(brake, regen_force, decel)` (line 295; the
split at lines 528 to 544), then the hydraulics' dead time and lag (line 323 on). The motor's
request reaches the wheels through its own lag (`motor_time_constant`). The friction request is
the only part to change: it is to take regen as it will be one lead `L` ahead, the motor's
request staying as it is.

- `L = brake_dead_time + brake_time_constant - motor_time_constant` (0.08 + 0.06 - 0.04 = 0.10 s
  for the Model 3). Across the fade, at a steady deceleration, regen falls as a ramp in time; a
  first-order lag delays a ramp by its time constant exactly once its start has passed, and a
  dead time by its length, so the friction brakes then deliver at time T what was asked at T -
  0.14 s, for regen as planned at T - 0.04 s, which is what the motor delivers at T. The sum is
  the request but for the ramp's corners (3 and 1 m/s), where the two lags' transients differ.
- The speed one lead ahead: `v_ahead = max(0, speed - d L)` with `d` the requested deceleration
  as the split already uses it (`decel = min(-req.acceleration, tire_friction g)`): the request,
  not the noisy acceleration sensor.
- Regen for the split: `regen_force` as now (every cap and the slip control's cut applied) times
  the fade's factor at `v_ahead` over its factor at `speed` (1 above the band, 0 below it). Only
  the fade is led: regen given up to the slip control or ABS is handed over as today.
- **A spec key** (the user's choice, via 133: one car, one source): `brakes.blending.lead` in
  the spec's brake section, the friction brakes' lead over the regen fade, in seconds. An
  explicit value, not derived: the Model 3 carries `lead: 0.10` with its basis in `provenance`
  (`dead_time` + `time_constant` - `motor_time_constant`), and sim_vehicle_spec's test checks
  the shipped value against that sum, so a later retune of either lag cannot leave it stale
  unseen. Absent (every other car today), the lead is 0.0: that car's ECU is today's to the last
  bit and its `spec_hash` does not move. sim_vehicle_ecu reads it into a calibration field,
  `regen_blend_lead`; an ego config's `ecu: {regen_blend_lead: 0.0}` gives the old car in the
  same build for the A/B, and every such run's record says so (the override is not in the spec,
  so the run reports the new `spec_hash`).
- Where it sits in the hashes: `brakes.blending` joins `ONBOARD_COMPUTER` (spec.py, beside ABS,
  the estimator, ESC, traction and regen slip control), the onboard computer's tuning that CARLA
  never runs. So `spec_hash` and `isaac_physics_hash` move; `physics_hash`, which keys CARLA's
  pedal maps, does not.
- The batched form, `ev_batch.py` (`_regen_limit` line 325, the split at line 563,
  `_split_friction` line 645), takes the same change, mask for mask; its bit-for-bit test
  against the scalar form (`test/test_ev_batch.py`) covers it.
- Tests first, in their own commit: a scalar car braking at -1.0, -2.5 and -4.0 m/s^2 through
  the fade on a point mass (issue 222's M0 harness, as a test) is within 0.05 of the request
  across the band with the lead and is not without it; the lead 0.0 is today's car to the last
  bit; the batch form matches the scalar.

**Predictions, fixed before any run.**

- **B1 (CPU, M0's harness, case (a) with the fix).** vehicle_check's brake errors: -1.0 within
  +-0.02, -2.5 within +-0.03, -4.0 within +-0.05, over the four command delays and both sampling
  rates; with `regen_blend_lead` 0.0 every number is M0's (a) to the third decimal.
- **B2 (Isaac, vehicle_check at 60 Hz, three runs each with and without the fix, one build).**
  Each step judged twice: as the check judges it, and re-judged from the frame the step's
  command reached the car (the ECU trace; issue 223's delay taken out). Re-judged: with the fix
  every brake step's error is within +-0.10 (-4.0) and +-0.05 (-2.5, -1.0) in all three runs,
  and within 0.05 of issue 222's regen-off runs' mean step for step; without it -4.0 is at least
  0.25. As judged, the fix's -4.0 errors stay within +-0.10 in all three.
- **B3 (Isaac, the manoeuvres, with and without the fix).** E1 dry brake: mean deceleration
  within 2 %, distance within 1 %, heading within 0.5 degrees. E2 split brake: heading within
  0.5 degrees, sideways within 0.02 m, distance within 1 %. E3 lane change with ESC: the path
  error within 0.02 m. (E1 and E2 stop on ABS, which hands every stop to the friction brakes; E3
  brakes little.)
- **B4 (Autoware, a few stops on Isaac, with and without the fix).** town01_ego_drive and
  town02_ego_drive's final stops and one hard stop (the demo pedestrian): the tracking error,
  Autoware's commanded acceleration minus the car's, averaged where the car is between 3 and 1
  m/s. Where the commanded deceleration there is at least 2 m/s^2, the fix halves it or better;
  where it is under 1.5, the change is below what one run shows (the dip there is about 0.07
  m/s^2 by M0) and is recorded, not scored. Every run's verdict is unchanged.

**What else it touches.**

- **Simulators.** Only Isaac runs the ECU: aib's ego, scensim_isaac_world's egos and recorder,
  and scensim_batch's lead-brake environment through `EvBatch`. CARLA does not (acb and
  scensim_carla_world have no sim_vehicle_ecu; CARLA's car is the `ideal` contract in CARLA's
  own physics).
- **Hashes and pedal maps.** The Model 3's `spec_hash` and `isaac_physics_hash` move;
  `physics_hash` stays (the key is the onboard computer's), so the pedal maps (`pedal_maps.yaml`
  records `physics_hash` 47a1043b...) are not measured again and do not change.
- **References that would move.** The isaac T3 suites' references (four, being re-recorded by
  243 for the judge): stops end in the fade, so trajectories near each stop move slightly; their
  verdicts are not to. The lead-brake studies (scensim_batch, EvBatch) brake through the fade at
  their headways: a trained policy's numbers before and after are not comparable. Issue 196's V1
  numbers, and issue 222's, become the old car's.

**The cascade**, each repository to its own main by fast-forward, tests first where code
changes, `check_pins` exact at the end, one gate on the scensim pin commit:

1. **sim_vehicle_spec.** The key: `SECTIONS` (brakes' optional keys), `ONBOARD_COMPUTER`,
   `validate` (a number, at least 0, only with `powertrain.model: ev`), `docs/spec-format.md`;
   `lead: 0.10` and its provenance in `vehicles/tesla_model3.yaml`. Regenerated (its `generate`
   recipe), each carrying the new `spec_hash`: `generated/tesla_model3/carla_physics.yaml`,
   `carla_physics_1.0.yaml`, `carla_sensors.yaml`, `articulation_carla-0.9.16.yaml`,
   `articulation_carla-1.0.yaml`, and `catalogs/vehicles.xosc` and
   `catalogs/carla-1.0/vehicles.xosc` (the Model 3's entries). The Mustang's and the MuSHR's do
   not move.
2. **sim_vehicle_ecu.** The design above, scalar and batch, reading `brakes.blending.lead`
   (`calibration.spec_values`); its tests on a spec copy, as its tests do today.
3. **autoware_sim_vehicle.** `deps/sim_vehicle_spec` to (1); regenerated with the new
   `spec_hash`: the two Model 3 descriptions' `spec_hash.yaml`, `body.param.yaml`,
   `mirror.param.yaml`, `vehicle_info.param.yaml`, and the sensor kit's
   `sensor_kit_calibration.yaml`, `sensors_calibration.yaml`, `urdf/sensor_kit.xacro`.
   `pedal_maps.yaml` unchanged (`check-generated` compares its `physics_hash`, which holds).
4. **aib.** `deps/sim_vehicle_spec` (1), `deps/sim_vehicle_ecu` (2), `deps/autoware_sim_vehicle`
   (3); `config/tesla_model3.rig.yaml` regenerated (it records `spec_hash` and
   `isaac_physics_hash`).
5. **acb.** `deps/sim_vehicle_spec` (1) and `deps/autoware_sim_vehicle` (3); no file of its own
   carries a hash value (its `spec_hash` mentions are the launch arguments and the recipe that
   reads `spec_hash.yaml`).
6. **scensim_carla_world.** `deps/sim_vehicle_spec` (1): it applies the generated
   `carla_physics*.yaml`, whose `spec_hash` its world server reports.
7. **scensim_isaac_world.** `deps/autoware_isaac_bridge` (4).
8. **scensim.** The pins of all seven; `check_pins` exact (10 component dependencies, 0
   mismatches); the full gate on GPU 1.

**The bridge's spec-hash refusal.** The bridge refuses an ego whose world server, vehicle agent
and catalog name different specs, so a stack moves as a whole: one scensim commit carries every
pin, and a host takes it by `just build` (both workspaces where acb is built apart, per
CLAUDE.md) and a restart of its long-lived stack (`just run`, the play_launch on +4), which
otherwise keeps the old binaries and the old installed catalog. Testbenches pick the new car up
through the installed catalog (`SCENSIM_VEHICLES`, the stack's, from sim_vehicle_spec's share)
and the rebuilt descriptions; nothing in a testbench names a hash. A host that builds aib or acb
in its own workspace (vehicle_check, `just ego-isaac`) must rebuild that workspace too, or its
ego names the old spec and the bridge refuses it, by name, before a run starts, which is the
intent. The Isaac references record `isaac_physics_hash`, so `t3.py compare` across the change
says the car changed rather than reading a regression; 243's re-recorded references are to be
recorded on whichever side of the change lands first, and named so.

**The order, against issue 223.** Issue 223's command delay spreads -4.0 by 0.16 between runs,
the size of what the fix is to remove, so B2 does not rest on the check's own judgement alone:
it is re-judged from the frame the command reached the car, which the ECU trace already records.
That makes B2 independent of 223's fix; 223 goes on separately (its plan records the delay's
parts). The order: B1 (CPU) and the tests; the change; B2 and B3 on GPU; B4 last, on the user's
OK, since it runs Autoware.

## B1, scored (241, 2026-12-01)

**The change** (sim_vehicle_ecu, not landed yet): tests first, cdfb66da; the lead, e87e9c4b. A
calibration field `regen_blend_lead`, read from the spec's `brakes.blending.lead` (0.0 when
absent); in `EvPowertrain.torques` the friction split takes regen times fade(v - d lead) /
fade(v), and `ev_batch` the same, mask for mask. Its tests: today's car pinned by the SHA-256 of
a stop's trace at -1.0, -2.5 and -4.0 (Python 3.10's sums), which the lead 0.0 keeps; with the
lead 0.10 the deceleration across 3 to 1 m/s within 0.15 of the request both ways; the batch
held to the scalar car with slot leads of 0.0, 0.1 and 0.04. 193 passed, 1 skipped (the GPU
case); pyflakes clean.

**The run.** CPU only: M0's harness (`m0.py`) at e87e9c4b, its cases replaced by the lead 0.0
and the lead 0.10, the four command delays and both sampling rates as in M0. NAS:
`~/nas/home/2026-12-01 issue 222 B1 (241)/` (`b1.py`, `b1.json`, SHA256SUMS).

| case | brake -1.0 | brake -2.5 | brake -4.0 |
|---|---|---|---|
| lead 0.0 | 0.022 | 0.151 to 0.158 | 0.295 to 0.313 |
| lead 0.10 | 0.005 | 0.006 | 0.007 to 0.008 |

**B1, scored as written: holds.** With the fix -1.0 is within +-0.02 (0.005), -2.5 within +-0.03
(0.006) and -4.0 within +-0.05 (0.007 to 0.008), over the four delays and both rates; with the
lead 0.0 every number is M0 (a)'s to the third decimal (all 24 equal). Every ABS factor and the
slip control's stayed 1.0 in both cases.

**Next:** the spec key's cascade (sim_vehicle_spec first), each push asked; then B2 and B3 on
GPU, B4 on the user's OK.

## B2 and B3, scored (241, 2026-12-01)

**The runs.** One build each, both cars in it, switched by the ECU override (lead 0.10 against
0.0); the new ECU as a local pin, sim_vehicle_ecu 5d1d3ca5 (e87e9c4b's code and its tests).

- B2: aib 9040d182 with `deps/sim_vehicle_ecu` at 5d1d3ca5; aib's `just vehicle-check` on
  241's GPU 1, ROS domain 43, the default rate, the ECU trace on; f1 o1 f2 o2 f3 o3 (f: ego
  `ecu: {regen_blend_lead: 0.1}`, o: 0.0), 19:28 to 19:59. The host's load, logged from 19:37:
  85 to 126 in f2, 49 to 69 in o2, 17 to 62 in f3, 32 to 48 in o3 (33 at 19:28; f1 and o1 not
  logged).
- B3: scensim b7192a54's source tree, scensim_isaac_world's aib 9040d182 with its
  `deps/sim_vehicle_ecu` at 5d1d3ca5; `spikes/manoeuvres.py` through `run_spike.sh` at 60 Hz:
  `brake` on the dry and split pads, `dlc` on the dry pad with `esc_enabled`; ECU
  `{"regen_blend_lead": 0.1}` against 0.0.
- NAS: `~/nas/home/2026-12-01 issue 222 B2 B3 (241)/`, 203 files, SHA256SUMS checked.

**B2.** Errors re-judged from the trace frame the step's command reached the car (as the check
judged them in brackets). Every brake step's command reached the car 0.05 to 0.10 s after t0.

| run | -1.0 | -2.5 | -4.0 |
|---|---|---|---|
| f1 | 0.001 (0.001) | -0.004 (-0.005) | -0.021 (-0.021) |
| o1 | 0.013 (0.013) | 0.143 (0.129) | 0.297 (0.286) |
| f2 | 0.001 (0.001) | 0.002 (0.001) | -0.115 (-0.115) |
| o2 | 0.014 (0.013) | 0.137 (0.137) | 0.278 (0.276) |
| f3 | 0.001 (0.001) | 0.002 (0.001) | -0.066 (-0.060) |
| o3 | 0.014 (0.013) | 0.129 (0.118) | 0.371 (0.337) |

M1's regen-off runs re-judged the same way: -4.0 at -0.050, -0.017, -0.062 (mean -0.043), -2.5
mean -0.005, -1.0 -0.001.

**B2, scored as written: fails, on f2's -4.0 alone.** Re-judged within +-0.10: fails (-0.115).
-2.5 and -1.0 within +-0.05: holds. Within 0.05 of the regen-off mean step for step: fails (f2's
-4.0, 0.072 off). Without the fix -4.0 at least 0.25: holds (0.278 to 0.371). As the check
judges it, the fix's -4.0 within +-0.10: fails (-0.115). Every ABS factor and the slip control's
stayed 1.0, `abs_event` false. Every run exited 1 on the lidar rate contract alone; every
dynamics step passed.

**Read, not shown: f2's failure is the window's near-stop end.** The -4.0 window ends at 0.5
m/s, and where its last sample falls depends on the sample phase: f2's at 0.55 m/s, f1's at
0.87. Across the fade band f2's 0.2 s pieces are f1's (-0.016, -0.046, 0.004 against -0.011,
-0.048, 0.011); the difference is the tail below 1 m/s, where the car brakes past the request
(below).

**B3.**

| case | lead 0.10 | lead 0.0 |
|---|---|---|
| E1 dry brake: mean_decel, distance_m, heading | 7.24, 8.27, 0.0 | 7.71, 8.31, 0.0 |
| E2 split brake: heading, sideways_m, distance_m | -4.37, -0.148, 10.95 | -4.37, -0.148, 10.95 |
| E3 dlc with ESC: max_path_error_m, peak_sideslip | 0.70, 2.407 | 0.70, 2.407 |

**B3, scored as written.** E1 **fails**: mean_decel 7.24 against 7.71, 6 % (the band was 2 %);
distance within 1 % (0.5 %) and heading within 0.5 degrees (0.0) hold. E2 holds, the same to the
last digit (ABS took the stop: abs_share 0.9, so no regen to blend). E3 holds, the same to the
last digit.

**Read: E1's mean_decel drop is the stop frame.** E1's 8 m/s^2 stop does not trip ABS
(abs_share 0.0), so it crosses the fade: through 3 to 0.5 m/s it decelerates 7.48 m/s^2 on
average without the lead and 8.05 with it. `mean_decel` averages every braking frame, the
frame the car stops in included, and that frame's `ax` is -17.97 without the lead and 0.00 with
it. Without that one frame the means are 7.35 (no lead) and 7.49 (the lead).

**Open, not part of the fix: the car overbrakes below about 1 m/s.** With or without the lead,
and with regen off (M1's b runs, -0.02 to -0.06 on -4.0 as a whole), the car decelerates past
the request near the stop: o2's last 0.2 s piece of the -4.0 window, at 0.63 m/s, is 1.29 m/s^2
past it. Whether it is the car's (the hold brake, the hydraulics releasing late) or the check
window's reach into the stop is not known.

## B4, scored (241, 2026-12-01)

**The runs.** One build: scensim b7192a54 with scensim_isaac_world 9b76c5aa (each ego spawn
writes its ECU trace) and sim_vehicle_ecu 5d1d3ca5 in all three copies a stack loads (local
pins), built clean under `env -i` with the Autoware overlay; 241's GPU 1, 20:41 to 21:14, load
20 to 95. Local testbench edits, reverted after: `isaac: {ego: ego_b4.yaml}` in isaac_basic and
isaac_demo (the ego config with `ecu: {regen_blend_lead: 0.1}` or 0.0 and `ecu_trace`), and a
one-scenario suite (town01_i2_ped_dart). Order: towns with the lead, towns without, then i2
lead, none, lead, none. The scoring rule was written before the runs (`score.py`, sha256
3908447c...24a9, sent to 133 before any result): a stop is the consecutive frames with the car
between 1 and 3 m/s and the command braking; its error the mean of the car's acceleration less
the command (positive: short); scored, the stops commanding at least 2 m/s^2, each i2 arm's
mean. NAS: `~/nas/home/2026-12-01 issue 222 B4 (241)/`, 280 files, SHA256SUMS checked.

**The trace per spawn** (scensim_isaac_world 9b76c5aa) holds: each arm wrote one file per ego
spawn, `ecu.preload.<n>.jsonl` (empty) then `ecu.ego.<n>.jsonl` (644 to 1133 frames).

| run | lead | verdict | i2 stop: commanded, error |
|---|---|---|---|
| towns f | 0.10 | town01, town02 passed | |
| towns o | 0.0 | town01, town02 passed | |
| i2 f1 | 0.10 | passed | 3.407, -0.011 |
| i2 o1 | 0.0 | **failed**: undeclared contact with the pedestrian, 7613.8 N s | none (no band stop) |
| i2 f2 | 0.10 | passed | 2.368, -0.034 |
| i2 o2 | 0.0 | passed | 4.588, +0.133 |

**B4, scored as written.** The halving holds on each arm's mean of its qualifying stops: -0.023
with the lead against +0.133 without, a magnitude 0.17 of it; but o1 had no qualifying stop (its
car struck the pedestrian and crossed 3 to 1 m/s in under three frames), so the no-lead mean
rests on o2's one stop, not the two the plan named. "Every run's verdict is unchanged"
**fails**, on o1, the no-lead arm. No ABS acted in any stop.

**Read, not shown.** o1 is today's car, and its braking began as the others' did (the command
first past -1.5 at 10.87 m/s, -5.0 at its peak): the contact is Autoware's stop coming too late
for that dart, issue 190's class, not the handover; whether the dip added to it cannot be
measured, since no band stop formed. The town drives' stops are mostly gentle (0.01 to 0.25
commanded, errors within +-0.03 either way); one 7-frame stop in the lead arm's town01 commanded
6.0 m/s^2 with +0.367 error, with no counterpart in the no-lead run; not looked into.

## Post-hoc: the lead arm's 6 m/s^2 stop in town01 (241, 2026-12-01)

Read after B4's scoring, from the traces and the run's timeline already recorded; no new run.
The user will ask whether the lead caused it.

- **What commanded it: Autoware's emergency stop (MRM).** The run's timeline shows mrm_handler
  "EMERGENCY_STOP is operated." at wall 1796129194.4, then vehicle_cmd_gate "Emergency!", amid
  the world server's slow steps (586 to 1188 ms a frame from sim 28.1 s; the host's load near
  84) and the interpreter's "not powerful enough" warnings; it was cancelled later in the run.
  In the ECU trace the command ramps from 0 to -6.0 m/s^2 in 0.5 s (-0.6 a frame, from sim 29.25
  s, the car cruising at 4.17 m/s), the velocity target falling to 0, and holds -6.0 at
  standstill: an emergency stop, not a planned one. The no-lead run had no emergency stop, so
  there is nothing to set it against.
- **ABS and regen.** Every ABS factor 1.0, the slip control's 1.0, no ABS event. Regen at its
  cap (3514 N) until 2.9 m/s, then fading out to 0 by 0.8 m/s.
- **Where the error sits.** The stop's 7 band frames (2.82 to 1.10 m/s) fall short of the -6.0
  by 1.29, 0.72, 0.28, 0.14, 0.08, 0.03 and 0.03 m/s^2: the +0.367 is the first two frames, the
  end of the 0.5 s ramp, where the friction pressure is still rising (816 of the 1107 N m asked
  at 2.82 m/s, front axle) behind the hydraulics' 0.08 s dead time and 0.06 s lag. That lag is
  the same with and without the lead; through the fade itself (2.3 to 1.1 m/s) the car is within
  0.14 to 0.03 of the request. Within the handover window by speed, the error belongs to the
  ramp's actuation lag, not to the handover; with the lead the friction brakes are asked for
  more, earlier (regen as at v - 0.6 m/s), which can only shorten it.

## Before and after, on one page (241, 2026-12-01)

**What changes.** With the lead, the friction brakes take regen as it will be 0.10 s ahead (the
hydraulics' 0.14 s lag less the motor's 0.04 s), so as regen fades out between 3 and 1 m/s the
two hand over at once. Nothing else changes: not the motor's request, not ABS, ESC or traction
control, not anything above 3.6 m/s.

| measure | today's car (no lead) | with the lead 0.10 s | prediction |
|---|---|---|---|
| B1, desk: vehicle_check brake -1.0, -2.5, -4.0 | 0.022, 0.151 to 0.158, 0.295 to 0.313 | 0.005, 0.006, 0.007 to 0.008 | holds |
| B2, Isaac vehicle_check (3 runs each), re-judged | -2.5: 0.129 to 0.143; -4.0: 0.278 to 0.371 | -2.5: -0.004 to 0.002; -4.0: -0.021, -0.115, -0.066 | fails as written (f2's -4.0) |
| B3, dry emergency stop (8 m/s^2, no ABS) | decel 7.48 through 3 to 0.5 m/s; 8.31 m | 8.05; 8.27 m | fails as written (mean_decel) |
| B3, split-mu brake and ESC lane change | identical | identical | holds |
| B4, Autoware's i2 pedestrian stop (3 to 1 m/s) | +0.133 (one stop) | -0.011, -0.034 | halving holds; verdicts fail (o1) |

**The two failures as written, and why (read, not shown).** B2's f2 overbrakes -4.0 by 0.115:
its window reached nearer the stop, where the car overbrakes whether or not the lead is on. B3's
`mean_decel` falls 6 %: the no-lead stop's last frame reads -17.97 m/s^2; without that frame the
lead brakes harder (7.49 against 7.35), as asked. B4's verdict prediction fails on o1, the
no-lead run, which struck the pedestrian: issue 190's class (Autoware late for a dart), not the
handover.

**What the lead does not fix, and what is open.** The car overbrakes below about 1 m/s with or
without the lead or regen (B2 and B3 above): a near-stop behaviour of its own, open. Autoware's
emergency stops ramp faster than the hydraulics follow (the town01 stop above): the same with or
without the lead.

**What landing it means** (the plan above). The lead becomes the spec key `brakes.blending.lead`
(0.10 s for the Model 3, an onboard-computer key): the Model 3's `spec_hash` and
`isaac_physics_hash` move, `physics_hash` and the pedal maps do not; CARLA is untouched (it runs
no ECU). The cascade: sim_vehicle_spec, then autoware_sim_vehicle, aib, acb,
scensim_carla_world, scensim_isaac_world and scensim's pins, together with issue 223's
diagnostics, one gate; every stack rebuilds and restarts (the bridge refuses an ego naming the
old spec); the four Isaac T3 references are re-recorded once more; the lead-brake studies before
and after are not comparable. Not landing it leaves sim_vehicle_ecu's code in place, inert at
0.0.

## Landed (241, 2026-12-02)

**The decision.** The user approved landing the lead ("Land it", via 133, 2026-12-01), with
issue 223's diagnostics (118) in the same cascade, under one gate.

**What landed**, each repository to its own main, tests first where code changed:

| repository | commits |
|---|---|
| sim_vehicle_ecu | cdfb66da (tests), e87e9c4b (the lead), 5d1d3ca5 (today's car pinned on any Python) |
| sim_vehicle_spec | c9566fe4 (tests), ff8bba47 (`brakes.blending.lead`, the Model 3's 0.10 s, regenerated) |
| autoware_sim_vehicle | 118's 80a9d461 (223), add317f9 (spec bump, regenerated) |
| autoware_isaac_bridge | 118's a327f4d7 (223), 4decc51a (test), 45e15c93 (deps, rig regenerated) |
| autoware_carla_bridge | 0157552f (deps) |
| scensim_carla_world | 1b262cca (deps) |
| scensim_isaac_world | a5da08e0, 9b76c5aa (the per-spawn ECU trace), 90a65f8f (deps) |
| scensim | 0e6d2111, the seven pins |

The scensim pin commit was gated as 3400b55b on 18639283 ("gate ok ... build test check clean;
Isaac lane ran (1144 tests)", 2026-12-02 00:30) and landed as 0e6d2111 on 9eadceb0 after a
docs-only move (range-diff equal). Hashes: the Model 3's `spec_hash` 4d2bbaff to 4087f140 and
its `isaac_physics_hash` moved; `physics_hash`, CARLA's physics and the pedal maps did not.

**Two changes from the plan.**
- sim_vehicle_spec does not refuse `brakes.blending` on a powertrain other than `ev`. The spec
  does not police the other ev-only brake keys either (`dead_time`, `abs`; a test builds a
  component powertrain on the Model 3's brakes), and sim_vehicle_ecu reads the lead only in
  `ev`.
- aib's test that the shipped spec's calibration is `Calibration()` now allows the lead: the
  spec carries 0.10 s, the calibration's default stays 0.0, so a spec without the key keeps its
  car.

**What it means for what was measured before.**
- Every stack must be rebuilt (both workspaces, from a clean environment) and restarted: the
  bridge refuses an ego whose world server, agent and catalog name different specs.
- The Isaac T3 references are recorded once more, on the new car.
- **Lead-brake studies are not comparable across the landing** (scensim_batch's lead-brake
  environment runs `EvBatch`, which now leads the fade): a policy trained or scored before
  0e6d2111 braked a different car through 3 to 1 m/s.
- Issue 196's and this issue's V1, M1, B2 to B4 numbers without the lead are the old car's.

**Still open, not part of the fix.** The car overbrakes below about 1 m/s with or without the
lead (B2, B3); the brakes trail Autoware's emergency ramp (the town01 stop above).
