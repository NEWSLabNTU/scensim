# 252: the CARLA world server runs in the ego domain

**Status:** diagnosed 2026-12-02 (241, number from 133): by design, and harmless on CARLA today;
what it means for a pilot on another RMW is roadmap 096's. **Severity:** low. A warning in every
stack's log that reads like a misconfiguration, and a stack description (096's first draft) that
said the whole stack was in the scenario domain. **Found:** 2026-12-02, by rtss laptop, in the
RTSS demo's two-host run (scensim v0.2.1 72939722), reported through NXP 175.

## What is seen

`just run ego_launch:=none` under the demo's environment (`EGO_ROS_DOMAIN_ID=10`,
`SCENARIO_ROS_DOMAIN_ID` unset, so 9) logs, from play_launch:

```
dds-env-split: /scensim_carla_world sets ROS_DOMAIN_ID=10 where the rest of the launch has 9
(inherited)
```

## Cause

`stack.launch.py` (main cd5c4d59) starts the world server in `ego_domain`, on purpose: its
argument reads "ROS domain of the simulator's world server and the ego (0-57); default
EGO_ROS_DOMAIN_ID, else 1". Nested (`nest_side`), the world server is
`nested("simulator", ..., ego_domain, ...)`; included, it is a group with
`SetEnvironmentVariable("ROS_DOMAIN_ID", ego_domain)`. The bridge and the relay get the
scenario domain. play_launch sees one node whose domain differs from the launch's and warns.

The reason is Isaac's: there the world server holds the car's rig, which publishes the ego's
sensors and vehicle interface in the ego's domain (`assign_domains` puts the one pilot with a
vehicle side on the first pilot domain for that). CARLA's world server takes the same domain for
symmetry, but it has no ROS client: `scensim_carla_world` is a Rust binary with no rclrs or r2r
dependency (its Cargo.toml), declared as a launch `<node>` only so that play_launch runs and
logs it. It talks to the bridge over its world port and to CARLA over RPC, so its
`ROS_DOMAIN_ID` reaches nothing.

## What it means

- **On CARLA:** nothing functional. The warning is noise, and the demo's stack row in roadmap
  096 is corrected to say the world server is in the ego domain.
- **On Isaac with a pilot on another RMW (096 A):** the rig publishes on the stack's Cyclone
  profile in the ego domain. An Isaac pilot on zenoh would not see its own car. 096 A has to
  either refuse `rmw: zenoh` on Isaac until the rig follows the pilot's RMW, or run the rig on
  it; noted there.

## Fix

None proposed for CARLA beyond a comment in `stack.launch.py` saying why the CARLA world server
is in the ego domain (or giving it the scenario domain, which changes nothing it does). The
Isaac case is roadmap 096's, item A.
