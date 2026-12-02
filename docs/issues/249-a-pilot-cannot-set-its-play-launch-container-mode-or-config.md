# 249: a pilot cannot set its play_launch container mode or config

**Status:** closed 2026-12-03 by roadmap 096 B (73826f8c, 021a4581, d941ad27, 16e5711c). **Severity:** medium. Every
pilot's nested play_launch runs `--container-mode isolated --composable-respawn on-crash`, with
no way to pass another mode or a play_launch runtime config (`-c <file>`), which `just ego-av`
takes as `container_mode:=` and `play_launch_args:=`. **Found:** 2026-12-02, moving a
safety-island demo (an Autoware ego on rmw_zenoh_cpp) from scenario-world-bridge to scensim
v0.2.1; checked again on main fe81560c.

## What is seen

On main fe81560c, `pilot_argv` (`src/scensim/scensim/stack.py`) builds each pilot's command
with `play_launch_flags=launchermod.ISOLATED_CONTAINERS` for every kind but `carla_basic`
(`launcher.py`: `("--container-mode", "isolated", "--composable-respawn", "on-crash")`). No
pilot key reaches the launcher's own flags: a pilot's `args` become launch arguments only.

`just ego-av` takes both: `container_mode:=<mode>` (default isolated) and
`play_launch_args:="<opts>"` (split on whitespace, before the launch).

## Why it matters

Isolated mode makes each composable a process of its own (about 200 for Autoware 1.5.0), which
is what lets play_launch reload one crashed composable (autoware_universe#12460). On
rmw_zenoh_cpp every process is a zenoh peer, and peers mesh: in the demo's starts in isolated
mode a composable wedged in its constructor (all zenoh net workers in futex waits) and 2 of 5
starts failed, where observable mode (one process per container, about 80) started 6 of 6.
The demo also passes a play_launch runtime config: startup pacing (`startup.max_concurrent`)
and a stalled composable reloaded (`composable_node_loading.stall_*`). Neither can be given to
a pilot, so the demo cannot be a testbench even with issue 248.

## What a fix needs (for the design call)

- A pilot key for the container mode (`container_mode: isolated | observable`), default as
  now; with `observable`, a crashed composable ends its container, and the record should say so
  (as the `ros2` launcher's note does).
- A pilot key for a play_launch runtime config file, relative to the testbench, checked by
  `testbench check` and recorded in `stack.json`; refused with `launcher: ros2`.
- Whether other play_launch flags should pass through at all is part of the call.

No code change is proposed here.

## Closed by roadmap 096 B

| Part above | Status |
|---|---|
| a pilot key for the container mode, default as now; the record says what observable gives up | closed: `container_mode: isolated \| observable` (73826f8c); a run's provenance names each pilot's containers (021a4581) |
| a pilot key for a play_launch runtime config, checked by `testbench check`, recorded in `stack.json`, refused with `launcher: ros2` | closed: `play_launch_config: <path>`, relative to the testbench; its path and sha256 in stack.json; refused when it sets what scensim owns, interception included (73826f8c, d941ad27) |
| whether other play_launch flags pass through | decided: no (096 B, "any other play_launch flag" stays refused) |

The lane, a two-component container in each mode: 16e5711c.
