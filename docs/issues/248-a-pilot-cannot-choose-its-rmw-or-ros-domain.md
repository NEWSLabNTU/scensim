# 248: a pilot cannot choose its RMW or its ROS domain

**Status:** open (the design is the user's call, through 133). **Severity:** medium. A testbench
cannot hold an autopilot that runs on another RMW than Cyclone DDS, or on a fixed ROS domain, so
a project such as a safety island beside an Autoware on rmw_zenoh_cpp has to stay on the
developer recipes (`just run ego_launch:=none`, `just ego-av`, `just scenario-direct`).
**Found:** 2026-12-02, moving a safety-island demo (an Autoware ego on rmw_zenoh_cpp, ROS
domain 10, with an island and takeover nodes on the same zenoh graph) from scenario-world-bridge
to scensim v0.2.1; checked again on main fe81560c.

## What is seen

The developer recipes honour two host settings for the ego: `EGO_RMW_IMPLEMENTATION` (the
justfile's `ego-av` exports it after every setup.bash) and `EGO_ROS_DOMAIN_ID`. The scenario
side stays on Cyclone in the scenario domain, and the two meet only over the agent relay's TCP
port, so another RMW on the ego's side needs nothing from the bridge or SSv2.

A testbench has no such setting. On main fe81560c:

- the stack's environment sets `RMW_IMPLEMENTATION: rmw_cyclonedds_cpp` and `CYCLONEDDS_URI`
  for every process (`src/scensim/scensim/stack.py`, the stack record's `env`);
- an `autoware` pilot runs under `autoware_env.bash`, a `launch` or `command` pilot with
  `overlays:` under `overlay_env.bash`; both save `CYCLONEDDS_URI`, `RMW_IMPLEMENTATION` and
  `ROS_DOMAIN_ID` before sourcing and export them again after the pilot's own workspaces, so an
  overlay that sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp` is undone (on purpose: a pilot on another
  profile than the stack's was never discovered, 2026-11-15);
- a pilot's domain is the seat's next pilot domain (`seat.pilot_domains`), and its readiness
  check (`ego_ready`, `ros_env`) runs in that domain on the stack's RMW;
- `testbench.yaml` has no key for either (`COMMON_PILOT_KEYS`, `KIND_KEYS`).

So an `autoware` pilot is always Cyclone on a seat-derived domain. A `launch` pilot could set
the RMW inside its own launch file (`<set_env>` before its includes), but its vehicle side and
vehicle agent are included before the driver, on Cyclone, and its readiness check would not see
it.

## Why it matters

- rmw_zenoh_cpp is the RMW of the Autoware deployments it is meant to stand in for (the island
  demo's ego, a router at 7447); Autoware's behaviour under it differs (the demo's own traps:
  a composable wedged in its constructor under isolated containers, a 62 MB latched map missed),
  so testing on Cyclone does not test that system.
- Other processes outside the stack (a safety island, an HMI, a gateway) join the ego's graph on
  a fixed domain; a seat-derived domain moves with the seat.

## What a fix needs (for the design call)

- A pilot key for the RMW (`rmw: rmw_zenoh_cpp`) and its settings (a zenoh router endpoint, or
  `ZENOH_*` variables), applied after the pilot's workspaces in `autoware_env.bash` /
  `overlay_env.bash` for that pilot only; the scenario side and the bridge stay on Cyclone.
- The readiness check and `scensim seat env <k>` on the pilot's RMW, not the stack's.
- A pilot key, or a host setting, for a fixed domain, refused when it meets another seat's
  domains.
- `stack.json` and `provenance` record the pilot's RMW and domain.

No code change is proposed here.
