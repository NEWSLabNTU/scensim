# 268: The zenoh lane's echo outlives its timeout and hangs `just test`

**Status:** fixed on branch `issue-268` (243, 2026-12-03); it lands with the next stack.
**Severity:** medium. One echo that ignores SIGTERM stops `just test`, and so the gate, for
good: nothing fails and nothing ends. **Found:** 2026-12-03, by 241, on a gate run.

## What happened

`scripts/test_zenoh_lane.py` (roadmap 096 A) checks that a Cyclone subscriber in the zenoh
pilot's domain does not see the pilot's topic. It runs `exec timeout 8 ros2 topic echo --once
<topic>` through `subprocess.run` and expects returncode 124. On 241's gate that echo ran for
2254 s, and `just test` did not end.

## Cause

- `timeout 8` without `-k` sends SIGTERM once and then waits for its child however long it
  takes. The echo ignored the SIGTERM, so `timeout` never returned.
- `subprocess.run` had no `timeout`, so the test waited on `timeout` for as long as it ran.

Why the echo ignored SIGTERM that time is not known. It passes on newslab-server243 (8 s).

## Fix (`issue-268`)

- Red first: `scripts/test_zenoh_lane_bounds.py` runs the lane's own `_echo` against a stub
  `ros2` on `PATH`, so it needs neither ROS nor rmw_zenoh_cpp, and bounds each call with a
  thread join. On the old `_echo` both tests hung past their bound (30 s and 60 s):
  - a stub that ignores SIGTERM, as the echo did;
  - a stub that exits and leaves a child holding the output pipe.
- `_echo` runs `timeout -k 2 <t>`: 2 s after the SIGTERM, `timeout` sends SIGKILL to its
  whole process group, itself included, so the shell sees returncode -9. The test that
  expects 124 then fails with the echo's output instead of hanging. The SIGTERM stub ends
  in 4 s.
- As a backstop `_echo` runs in its own session and waits at most `<t> + 2 + 20` s. After
  that it kills the process group and fails the test with a message that names the command.
  `subprocess.run(timeout=)` would kill only `timeout` and leave the echo running. The
  pipe-holding stub fails by name in 24 s.

## Audit

The audit covered every shell `timeout` in test code, here and in each component's `main`.
The only other one is in `scripts/test_phase2.py`, a manual test against a live stack that
`just test` does not run. Its `ros2 topic hz` and `ros2 topic echo` calls had the same
`timeout <t>` without `-k`. Their `subprocess.run` has a timeout, so the test did not hang,
but an echo that ignored SIGTERM was left running. Both now use `timeout -k 2 <t>`. Other
tests bound their commands with `subprocess.run(timeout=)` and run no `timeout` command.
