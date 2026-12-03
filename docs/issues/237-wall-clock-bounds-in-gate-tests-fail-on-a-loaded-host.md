# 237: wall-clock bounds in gate tests fail on a loaded host

> **On GitHub:** [#52](https://github.com/NEWSLabNTU/scensim/issues/52) since the cutover (2026-12-03). This file is history (doc-237); findings go there as comments.

**Status:** open (118, number from 133, 2026-12-02): the rule below approved by 133; round 1
(test_soil, the conventions in docs/development.md) landed in 2a418f9b; round 2 (class A) landed;
round 3 (class B, 243, 2026-12-03) landed with stack 9 (050146f5); round 4 (class C, 118) on
branch issue-237-c-r1; both below. Classes D and the polling deadlines stay. **Severity:** medium. A gate can fail on code nobody
changed, which costs a gate (about 50 minutes) and trust in the next red. **Found:** 2026-12-02,
in 241's gate of the testing framework's task 2.

## What happened

`src/scensim_isaac_world/test/test_soil.py::WarpTest::test_compiled_is_fast` (line 351,
scensim_isaac_world 47bfbe55, the test since 15af3c6, 2026-11-17) times 43 steps of the compiled
(warp) soil kernel and asserts a mean under 400 µs a step:

```python
self.assertLess((time.perf_counter() - t0) / n, 400e-6)  # 141 us measured, loaded host
```

In 241's gate it measured **2.82 ms** a step, at a load average of 29 to 35 on 32 cores (133's
report). The kernel did not change; the host was busy. The same mechanism failed one gate of K7
on 2026-12-01 in another component (issue 228: lane_height_check's n2 asserted a lag in seconds,
and a loaded host stretched the whole test process). 228's fix counted frames instead of seconds;
this issue is about the class.

## The inventory

Every assertion on wall time in the suites `just test` runs (this repository and its component
submodules; `git grep --recurse-submodules` at main 7c54d6ce for `perf_counter`, `time.time()`,
`monotonic()`, `Instant::now`, `elapsed()` in test files and Rust test modules, then read by
hand). Polling loops that wait for a condition up to a deadline and fail only if it never comes
are not listed: they are liveness checks, and scensim's already scale with the load
(`src/scensim/test/_ceiling.py`, `ceiling()`, issue 112).

### A. How fast code runs: an absolute bound (the class that failed)

| Test | Bound | Note |
|---|---|---|
| scensim_isaac_world `test_soil.py:351` `test_compiled_is_fast` | mean step < 400 µs | **failed**: 2.82 ms at load 29-35 |
| autoware_sim_vehicle `test_lane_height_check.py:1169` `test_l3_a_live_sized_frame_on_the_route_takes_under_20_ms` | median of 7 < 20 ms | skipped when `SCENSIM_SLOW_CI=1`; the gate does not set it |
| sim_vehicle_ecu `test_fmu.py:203` `test_it_is_cheap_enough` | mean call < 0.1 ms (`component.budget(600)`) | |
| scensim_agent `test_simple_pilot_ros.py:101` | at least 20 controls in 1 s of wall time ("at least 20 Hz") | a rate, the same thing |

### B. "It did not wait": an upper bound on elapsed time with a short margin (2 s or less)

Each asserts that a call returned promptly instead of waiting out a long timeout. The idea is
sound, but a margin of a second or less is inside what a loaded host adds.

| Test | Bound |
|---|---|
| scensim_carla_world `tick_gate.rs:610, 622, 736` | < 250 ms |
| scensim_carla_world `tick_gate.rs:862` | < 100 ms |
| scensim_carla_world `tick_watchdog.rs:262` | < `SHORT` (100 ms) |
| scensim `test_stop_group.py:47` `test_a_group_already_gone_is_nothing_to_stop` | < 1.0 s |
| scensim_agent `test_vehicle_agent_stop.py:73` | < 1.5 s |
| scensim `test_run.py:1800` `test_a_stopped_stack_with_an_error_is_refused_at_once` | < 2 s (against `wait=600`) |
| scensim `test_stack.py:1505` | < 2.0 s |
| scensim_world_server `test_server.py:954` | < 2 s |
| autoware_carla_bridge `tick_follower.rs:358` | < 2 s (against a 5 s drain) |

### C. "It did not wait", with a wide margin (5 s or more)

scensim `test_assets.py:723` (< 5 s), `test_attachments.py:127` (< 5 s), `test_crashloop.py:227`
(< 5 s), `test_stack.py:1534` (< 5 s), `test_signals.py:55` (< 10 s), `test_stop_group.py:39`
(< 18 s), `test_own_world.py:185` (< 20 s), `test_stack.py:1403` (< 20 s), `test_run.py:765,
1047, 1178, 1210, 1242, 1431` (15 to 40 s), `test_simulator.py:505` (< 30 s), `scripts/test_t3.py:406`
(< 30 s); scenario_agent_relay `test_replay.py:91` (within 10 s of now); scenario_world_bridge
`zmq_server.rs:760` (< 5 s); scensim_carla_world `tick_watchdog.rs:257` (< 5 s). None has failed
that we know of; at load 105 on 32 cores (where `_ceiling.py` notes fixed 20-30 s waits failed)
a 5 s margin is not safe either.

### D. Lower bounds ("it waited at least")

scensim `test_settings.py:174` (≥ 0.5 s), `test_stop_group.py:98` (≥ 2 s), scensim_core
`npc_tracking.rs:1304` (≥ its bound). Load only lengthens these: safe.

## Round 1: test_soil (scensim_isaac_world f1bb4d8c, red b5df6d18)

`test_compiled_is_fast` times the warp kernel against the numpy kernel in the same process, three
alternating pairs, and asserts the median numpy / warp ratio above 2. Measured on
newslab-118-server: 4.5 at load 42 on 32 cores (warp 197 µs a step, numpy 893 µs), and 4.3 to
6.1 with the probe pinned to one core shared with 0, 2 or 5 busy loops, while warp's own step went
from 191 to 1223 µs (the old 400 µs bound failed from 2 loops on). The red runs the old check with
a clock 3 times fast: 571 µs a step, failed. Both tests pass idle and pinned with 2 and 5 loops.

## Round 2: class A (autoware_sim_vehicle 1, sim_vehicle_ecu 1, scensim_agent)

- **autoware_sim_vehicle** `test_l3` (median < 20 ms) and **sim_vehicle_ecu**
  `test_it_is_cheap_enough` (< 0.1 ms a call) have no slower path in the process: both are
  marked `perf` (registered in each component's `test/conftest.py`), each component's `just
  test` runs `-m "not perf"` and gains `just perf`. Here, `just test` runs autoware_sim_vehicle's
  suite with `-m "not perf"`, and the new `just perf` runs both components' perf tests and prints
  the load first. asv's skip under `SCENSIM_SLOW_CI=1` goes; the variable is in
  `SCENSIM_RETIRED_ENV`, and `just test` and `just perf` now call `scensim_reject_env`.
- **scensim_agent** `test_simple_pilot_ros`: "at least 20 Hz" asserts the pilot's control period
  (`RosWorld.period`, at most 50 ms) and that 20 commands arrive within a deadline that grows
  with the load, instead of 20 commands in one second of wall time. The old form did not fail
  here, even pinned to one core with 3 or 8 busy loops; the change is preventive.
- **Correction to the inventory**: sim_vehicle_ecu's suite and autoware_carla_bridge's
  `tick_follower.rs` are not run by this repository's `just test`; only by their own
  repositories'. They follow the rule all the same (sim_vehicle_ecu here; acb's in round 3).
- `scripts/test_perf_rule.py` checks the three: the variable refused by name, both recipes
  refusing retired settings, `just test` leaving perf out and `just perf` running it.

## Round 3: class B (243, 2026-12-03; scensim, scensim_agent, three components)

Rule 2, by test. Each red came first: the old stopwatch with `LOAD_SLACK` (2 s, what a loaded
host adds to a short call) added to the measured time, which fails every bound of 2 s or less
deterministically, without loading the host (the stretch of 228's n2b and round 1's fast clock).

- **The path, no stopwatch.**
  - scensim `test_stop_group.py` `test_a_group_already_gone_is_nothing_to_stop`: no signal
    (`killpg` recorded; signal 0, `group_alive`'s probe, passes through) and no sleep.
  - scensim `test_run.py` `test_a_stopped_stack_with_an_error_is_refused_at_once`: `time.sleep`
    raises, so a wait fails the test.
  - scensim_agent `test_vehicle_agent_stop.py` `test_a_stuck_step_costs_the_budget_and_no_more`:
    `close_in_order` returns with the stuck step still running (it ends only when the test
    releases it) and logs that it left it.
  - scensim_carla_world `tick_gate.rs`: the gate counts a wait that ran out its timeout as a
    miss, so the miss count is the path. Every short upper bound goes (610, 622, 736 and 862,
    as listed, and 786, 812 and 846, the same class, missed by the inventory); a `missed`
    assertion stands where there was none, and the follower joining after step N asserts
    `waits == 0`. The lower bounds at 786 and 846 (40 and 70 ms) are class D and stay.
  - scensim_carla_world `tick_watchdog.rs` 262: `Wedged` is returned before any wait (a wait
    ends in `Expired`), so the result is the path.
  - scensim_world_server `test_server.py` 954: waiting out the 30 s block would call `expire`,
    which fails the test; the stopwatch goes. Lines 940 (< 0.9 s against a stream closed at
    1.0 s) and 1000 (< 2.5 s against 3.0 s), missed by the inventory, now keep the pipe open
    until the test has seen `watch` return, and assert it was still open: at the deadline, and
    at the fatal line, not at the stream's end.
- **Time the only witness: half the timeout, with the slack.**
  - scensim `test_stack.py` `test_a_readiness_check_ends_when_the_stop_comes`: the reason and
    the reaped process were already the path; its time is bounded by half the 30 s check, with
    `LOAD_SLACK`.
  - acb `tick_follower.rs` `a_push_wakes_a_waiting_drain`: a drain that waited out its timeout
    returns the pushed frame as well, so only its time tells. The timeout goes from 5 s to
    60 s and the bound to half of it, with the slack; an unwoken drain still fails, at 60 s.

Checked: the new assertions fail against mutants that wait (`check_stack` without its stopped
branch: "waited (1.0 s)"; `close_in_order` joined without its budget: `ok` true after 30 s).
Suites: scensim_carla_world 226 passed, clippy and fmt clean; scensim_world_protocol 211 Rust
and 50 Python tests passed; acb's tick_follower tests 7 passed, clippy and nightly fmt clean.

Landed on the components' mains (2026-12-03): scensim_world_protocol 2420d87 (red 8586ccf),
scensim_carla_world 7954aae (red 4243be9), autoware_carla_bridge a3f8be8 (red ee5eb44). Their
`deps/scensim_world_protocol` follows to 2420d87 (check_pins wants it equal to the pin here):
scensim_carla_world 97aab55, scensim_isaac_world f11181d. This branch moves the four pins.

Left: scensim_agent `test_vehicle_agent_stop.py`'s signal test bounds the close at
`CLOSE_BUDGET + 1` (4 s) against play_launch's 7 s to SIGKILL, between classes B and C; and
class C (5 s or more), not in this round.

## Round 4: class C (118, 2026-12-03; scensim, scensim_agent, the relay, the bridge, one component)

Class C's bounds (5 s or more) had not failed; at load 105 on 32 cores a 5 s margin is not safe
either, so the change is preventive, as round 2's scensim_agent change was. No red: the
`LOAD_SLACK` stopwatch of round 3 (2 s added) does not fail a 5 s bound on an idle host. Each
assertion was checked against a mutant that waits instead. Rule 2, by test:

- **The path, no stopwatch.**
  - scensim `test_assets.py` (fetch without a holder's wait): the lock says "waiting" once,
    before its first wait; its absence is the path.
  - scensim `test_crashloop.py` 227: the reason names the server's exit; the time stays only
    as a witness against the 60 s wait, at most half of it with `LOAD_SLACK`.
  - scensim `test_signals.py` 55: the child waits forever unless it took SIGINT, so its 130 is
    the path; `p.wait` is a liveness deadline through `ceiling()`.
  - scensim `test_run.py` 1047 ("not ready within 1 s", where waiting out the stack would end
    with code 0 after 60 s), 1178, 1210 and 1242 (each reason names the crash, the stuck load
    or the exit, not the 600 s readiness timeout): the reasons are the path, and the
    stopwatches go.
  - scensim `test_simulator.py` 505: the error names CARLA's own `ready_timeout`, not
    `once_timeout`'s 120 s. At 652, a probe comes after one readiness check, not a whole pass:
    the order of probes and checks is recorded and asserted.
  - scenario_agent_relay `test_replay.py` 91: `lost_at` lies between the refusal and the query,
    not "within 10 s of now".
  - scensim_agent `test_vehicle_agent_stop.py`'s signal test (4 s, between classes B and C):
    `rc == 0` and no "close: still in" line, which `close_in_order` writes when it leaves a step
    and spends its budget. `p.wait` goes through `ceiling()`. Mutant: a 0.1 ms budget fails it
    (on SIGINT).
  - scensim_carla_world `tick_watchdog.rs` 257: `run` returns `Expired` while the tick is still
    held, which is the path; the 5 s stopwatch goes and the lower bound (`waited >= SHORT`,
    class D) stays.
- **Time the only witness: half the timeout, with the slack.**
  - scensim `test_attachments.py` 127: SIGTERM after the attachment's 0.5 s and not the default
    10 s differ only in time: at most half the default. Mutant: `stop` ignoring `stop_timeout`
    fails it.
  - scensim `test_stack.py` 1408 (`once_timeout` 30 s), 1540 (a 30 s readiness check), and
    `test_own_world.py` 185 (a server sleeping 30 s): at most half, with the slack.
  - scensim `test_run.py` 765 (a pilot sleeping 60 s, stopped), 1431 (SSv2's 30 s) and
    `scripts/test_t3.py` 406 (a step whose SIGINT stop takes 60 s; `p.wait` raised to 120 s for
    liveness only): the same.
  - scenario_world_bridge `zmq_server.rs` 760: a drain run to `max` answers the same two
    requests, so `max` goes from 5 s to 60 s and the bound is half of it, with 2 s.
  - scensim `test_stop_group.py` 39 bounds the whole stop ladder (1 + 10 + 5 s): through
    `ceiling()`; the stopped group is the path.

`LOAD_SLACK` moved to `src/scensim/test/_ceiling.py`, beside `ceiling()`; `test_stack.py`
imports it. Not changed: class D (lower bounds) and every polling deadline already through
`ceiling()`.

## Check your .env (before round 2)

Round 2 retires `SCENSIM_SLOW_CI` into `SCENSIM_RETIRED_ENV` (scripts/just_lib.bash) and makes
`just test` and `just perf` call `scensim_reject_env`, as the run recipes already do (133's call,
the no-shims rule). From then on, a retired or renamed variable in the environment, or in the
`.env` a gate copies into its worktree, stops the test step, naming the variable. To see in
advance whether a checkout's `.env` would, run this in the checkout (it reads only `.env`, in a
clean environment):

```bash
env -i bash -c 'set -a; [ -f .env ] && . ./.env; set +a; . scripts/just_lib.bash; scensim_reject_env && echo ".env: no retired setting"'
```

It prints `.env: no retired setting`, or each variable with what replaced it; remove those. Your
shell is checked too when a recipe runs: `unset` any it names. (Run on newslab-118-server: the
gate checkout has no `.env`; an old checkout of the bridge still names four `SWB_*` settings.)

## The rule (approved by 133, 2026-12-02)

One rule, by what a test means to show:

1. **Speed (class A) is not asserted in seconds in `just test`.** A test that shows the fast
   path is fast compares it with a slower path **in the same process, interleaved**, and
   asserts a ratio with a margin: load slows both, so it cancels. `test_compiled_is_fast`
   becomes "the warp kernel's step is at most 1/f of the numpy kernel's", the two timed in
   alternating batches, f set from a measurement on an idle host and on a loaded one (to be
   measured before the change; the test's own comment gives 141 µs for warp). Where no slower
   path exists in the process (the FMU's per-call cost, the ROS pilot's rate), the absolute
   check moves to a test marked `perf`, which `just test` deselects and a new `just perf` runs,
   on an idle host, its numbers recorded; the gate does not run it. `SCENSIM_SLOW_CI` is
   retired in favour of the marker.
2. **"It did not wait" (classes B and C) asserts the path, not a stopwatch, where it can:**
   the reason text, the absence of the waiting line, or a fake clock (scensim_agent's tests
   already inject `clock`). Where elapsed time is the only witness, the bound is at most half
   the timeout it guards against and at least `ceiling()`-scaled (a small helper per component,
   since components build on their own; Rust gets the same by reading `/proc/loadavg`). Class
   B's 100 ms to 2 s margins are the ones to change first.
3. **Lower bounds (class D) and polling deadlines stay** (deadlines through `ceiling()`).
4. **New tests follow it**: `docs/design/` gains one paragraph in the testing conventions, and
   the review checklist asks for it.

Order, if 133 agrees: `test_soil` first (it failed; scensim_isaac_world's main, then the pin
here), then class A's other three, then class B. Each red first: a red that reproduces the
failure stretches the process, as issue 228's n2b did (`stretch=2`), rather than loading the
whole host.
