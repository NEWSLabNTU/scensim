# 223: vehicle_check's step command reaches the car 0.05 to 0.45 s after t0

**Status:** open; a record and a plan, predictions to be committed before any run (241, number
from 133, 2026-12-01). **Severity:** low. Each vehicle_check step is judged on a window timed
from t0, so a command that arrives late moves the window over the step and spreads its result
from run to run. **Found:** 2026-12-01, in issue 222's M1 (ECU trace beside the check's
samples).

## What is seen

vehicle_check's dynamics run (autoware_sim_vehicle 14ee0f85, `vehicle_check.py`) starts a step
by reading t0 from the last `/clock` it took, then publishes the step's Control each pass of a
loop that sleeps 30 ms of wall time (`spin_for(0.03, sim=False)`). aib's Isaac ego (9040d182)
takes the latest Control at each frame's start (20 Hz frames). In issue 222's M1 the ECU trace
shows when the brake -4.0 request first reached the car, after the check's t0:

| run | -4.0 reaches the car | the car meanwhile | -4.0 error |
|---|---|---|---|
| a1 (as shipped) | 0.10 s | holds accel +3.0 | 0.286 |
| a2 (as shipped) | 0.45 s | accelerates on, to 7.29 m/s | 0.166 |
| a3 (as shipped) | 0.05 s | | 0.325 |
| b3 (regen off) | 0.05 s | | -0.062 |

One frame (0.05 s) is the least the frame-start take allows. The rest is unaccounted for. The
judged window starts at t0 + 0.8 s and at 5.5 m/s, so a late brake moves it later into the stop.
On issue 222's handover that alone moves -4.0's error by 0.16 between runs. NAS:
`~/nas/home/2026-12-01 issue 222 M1 (241)/` (each run's `report.json` and `ecu.jsonl`).

## The candidates, none measured

1. **The check's own loop.** Between a step's end (`done`) and its next step's first publish the
   check judges the step, logs, and builds the next; a pause there (Python, a GC, a slow log
   write) leaves the old command standing. Its stamps are from the same stale clock, so its
   Control's stamp would not show it.
2. **DDS delivery.** The Control goes over Cyclone, reliable, depth 10, on a loaded host (GPU 1
   shared, other users' work on the CPU).
3. **aib's frame-start take.** The car runs what was taken at the frame's start
   (`EgoRos.taken_command`): up to one frame late by design, more if a frame runs long.

## Where else it may show

- **vehicle_check's other steps.** Every acceleration and braking step's window is timed from
  t0; -2.5 spread 0.085 to 0.132 in M1, likely for the same reason with a smaller share of its
  longer window (not shown). The steering steps judge their second half (from 1.25 s) and are
  less exposed.
- **Issue 196's V1 comparisons.** V1b compared each 40 Hz step with the two 60 Hz runs' mean
  within 0.05, and failed on brake -4.0 by 0.075 when the two 60 Hz runs alone differed by
  0.083: that spread is of this size and shape.
- **Any check that times a window from a command it sends**, on Isaac or CARLA, the same way.

## Plan (no run yet)

Record, per step, on both sides of the wire, without changing what the check commands:

- the check: the wall time (`time.time()`) and the `/clock` it holds when it decides the step is
  done, at t0, and at the step's first publish, into its report beside the samples;
- aib: in the ECU trace, each frame's wall time at its command take, and the taken command's
  stamp and arrival count (`EgoRos.taken_command`).

Then three runs of the dynamics plan at the default rate. Predictions are to be committed here
before them, naming for each step the share of the delay on each side: the check's (done to
first publish), the wire's (publish to the take that first carries it), and the frame's.

## The record, and predictions (118, 2026-12-01; written before any run)

The record is on the two mains: autoware_sim_vehicle 80a9d461 (each step's `timing` in the report:
`t0_wall`/`t0_clock`, `first_send_wall`/`first_send_clock`/`first_send_stamp`, `done_wall`/`done_clock`)
and aib a327f4d7 (each ECU-trace line's `take_wall`, `cmd_stamp` and `cmd_arrived`). Pins are not
moved for this (one combined cascade with issue 222's, later); the runs use aib's workspace at a327f4d7
with its `deps/autoware_sim_vehicle` checked out at 80a9d461, recorded in each run's provenance.

Runs: three of `just vehicle-check` (aib.runner, flat ground, the dynamics plan, default rate), on
host 118, each with an ego file naming an `ecu_trace`, one GPU to itself. Per step, from the report
and the trace:

- the check's share: from the previous step's `done_wall` to this step's `first_send_wall`;
- the wire and the frame: from `first_send_wall` to the `take_wall` of the first trace line whose
  `cmd_stamp` is at or after `first_send_stamp`;
- the arrival as before (241's measure): that line's `sim_time`, as a stamp, less the step's `t0`.

| # | prediction |
|---|---|
| P1 | The arrival (sim) is 0.05 or 0.10 s for at least 90 % of the accel and brake steps over the three runs. |
| P2 | The check's share is under 0.05 s (wall) for every step of every run. |
| P3 | The wire and frame share is under one frame's wall time (the run's median frame wall time, from consecutive `take_wall`) for at least 90 % of steps. |
| P4 | Any step whose arrival exceeds 0.15 s has most of its excess on the wire-and-frame side, a frame that ran long or a Control the take missed, not in the check (it would break P2). Without such a step in the three runs, P4 is untested. |

If this is the first Isaac run on host 118's GPU 1 (the runs go there only on its owner's OK), that
is a new card for Isaac, and a run that fails to start there is a setup failure, not a result.
