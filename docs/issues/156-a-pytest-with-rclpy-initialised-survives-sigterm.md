# 156: a pytest that has initialised rclpy survives SIGTERM

**Status:** fixed 2026-12-03 (139, branch issue-156: rclpy initialised with its signal handlers off,
in scensim_agent and its tests; see "Fix"). **Severity:** low: test runs only. After a
test has called `rclpy.init()` in the pytest process, a SIGTERM to that process does not end it,
so a gate or script that stops its tests by SIGTERM leaves the pytest running, orphaned once its
parent has gone, until it is killed with SIGKILL.
**Found:** 2026-11-25, scensim 241, stopping a gate of issue 153 by its process group's SIGTERM:
the pytest of the `scensim_agent` and relay group stayed, its parent gone; a side run of the same
group did the same.

## What happens

`rclpy.init()` installs rclpy's own handlers for SIGINT and SIGTERM unless told not to
(`signal_handler_options`). Its SIGTERM handler shuts the rclpy context down and does not end the
process. It is installed below Python: `signal.getsignal(signal.SIGTERM)` still says `SIG_DFL`,
while `/proc/<pid>/status` shows SIGTERM caught (`SigCgt` includes signal 15; `SigIgn` only 13
and 25 for the stopped gate's pytest).

`test_simple_pilot_ros.py`, `test_ros_adapter.py` and `test_autoware_rtc_api.py` call
`rclpy.init()` in the pytest process. From then on, the run survives SIGTERM.

Shown on 241 (Humble, `ROS_LOCALHOST_ONLY=1`):

```
python3 -c 'import os, signal, time, rclpy
rclpy.init()
os.kill(os.getpid(), signal.SIGTERM); time.sleep(1)
print("alive 1 s after SIGTERM; context ok:", rclpy.ok())'
```

prints `alive 1 s after SIGTERM; context ok: False` and exits 0. The same with
`rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` is ended by the SIGTERM (exit 143).
`scensim_agent`'s vehicle agent already passes `SignalHandlerOptions.NO` for this reason
(`adapters/vehicle_agent.py`).

## What a fix would be (done: see Fix)

The tests pass `signal_handler_options=SignalHandlerOptions.NO` to `rclpy.init()`, so a SIGTERM
ends the run as it ends any other test. Until then, a script that stops a test run follows its
SIGTERM with SIGKILL after a grace, as `stack.stop_processes` and t3's `stop_group` do.

## Fix

2026-12-03 (139). `scensim_agent.ros.init()` calls `rclpy.init` with
`signal_handler_options=SignalHandlerOptions.NO`, and every `rclpy.init` in scensim_agent goes
through it or passes the option: `RosNode.start_node`, `simple_pilot` (its node and its
truth-debug context), `replay_pilot`, `autoware_ros`, and the three tests above. SIGINT stays
Python's (KeyboardInterrupt).

The bug was in tests only; production was unaffected and is unchanged. The pilots start through
`scensim_agent.main`, which builds the agent (whose constructor initialises rclpy: simple_pilot's
`RosWorld`, replay_pilot's `RosVehicle`, the Autoware agent's port) and then installs its own
SIGTERM and SIGINT handler, replacing rclpy's: on SIGTERM it closes the relay connection (the
relay frees the entity) and closes the agent. The vehicle agent already passed the option. The
library calls pass it so that no later or other caller (a test, a script) is left with rclpy's
handler.

`test_sigterm.py` holds it: a pytest whose test starts an rclpy node through `RosNode` is sent
SIGTERM and exits within 10 s (before: still running at 10 s), and no `rclpy.init` call in the
package or its tests lacks the option. Out of scope: the hand-run probes in `scripts/` and the
component repos' tests (autoware_sim_vehicle's `test_lane_height_check.py`).
