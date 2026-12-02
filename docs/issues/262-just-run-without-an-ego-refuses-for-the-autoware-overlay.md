# 262: just run without an ego refuses for the Autoware overlay

**Status:** fixed 2026-12-03 (241, number from 133): the guard where an Autoware starts. **Severity:** medium. `just run
ego_launch:=none`, the stack for an ego started apart (`just ego-av`, another host), refuses to
start on a host whose Autoware overlay is not built, though it starts no Autoware. **Found:**
2026-12-03, by rtss laptop, bringing up the RTSS demo's two-host split; worked around with
`autoware_overlay:=false`.

## What happens

The `run` recipe (justfile, main df58a3c9) sources the ego's environment for every stack:
Autoware, then `scensim_autoware_overlay_source "{{autoware_overlay_dir}}" "$autoware_overlay"`,
then cuda_ndt, acb and the install. Issue 235's guard in that function refuses when the overlay
is not built and `autoware_overlay` is true (the default), so that a stack never starts stock
Autoware by accident (its pose_instability_detector crashes, docs/issues/027).

With `ego_launch:=none` the stack starts no Autoware: the world server, the bridge and the relay
only, and the ego runs apart, where its own recipe applies the guard. The guard refuses anyway,
naming a fix (`just build-autoware-overlay`) that the host may not need at all; on the demo's
CARLA host the Autoware is on the other machine.

`autoware_overlay:=false` gets past it but says something false about the run: it records stock
Autoware for a stack that has none.

## Fix

The guard applies when the stack starts an Autoware: its default ego (no `ego_launch:=`) does,
and any `ego_launch:=` other than `none` may, so both keep the guard. With `ego_launch:=none` the
recipe does not source the overlay at all and says why in one line. A testbench stack is not
affected: its autoware pilots run under autoware_env.bash, which applies the guard per pilot.

1. Tests first (no ROS): `scensim_run_starts_autoware` in scripts/just_lib.bash answers per
   `ego_launch`, and the `run` recipe sources the overlay only under it.
2. The function, and the recipe's `if` around the overlay.
