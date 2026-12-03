# 266: aib finds a rig's spec only in its own checkout

**Status:** open (139, 2026-12-03): fix on the autoware_isaac_bridge branch `issue-266`, the
scensim pin at landing. **Severity:** medium. Any install that is not a symlink to a checkout
breaks Isaac rig loading: a plain `colcon build` (the user path) and the release tarball. The
lab hosts build with `--symlink-install` (`just build`), so the gate never sees it.
**Found:** 2026-12-03, by 139, setting up scensim_isaac_world's `CI` (its queue lane's colcon
build, NEWSLabNTU/scensim_isaac_world#1).

## What happened

scensim_isaac_world built with a plain `colcon build` (no `--symlink-install`) of itself and its
`deps/` Python packages (scensim_world_server, sim_vehicle_spec, sim_vehicle_ecu, aib's
library), the tests run with that install sourced: 5 of 575 fail, all `test_catalogue.EgoTest`
(`test_the_default_ego_wears_the_tesla`, `test_the_rig_is_the_catalogues_car`,
`test_the_ego_body_is_the_rigs_car_in_the_entity_frame`, `test_within_tolerance_passes`,
`test_a_different_car_is_refused_with_both_numbers`), in `aib.rig.spec_doc` loading the spec.
With `--symlink-install` all 575 pass.

## Cause

A rig names its spec as `sim_vehicle_spec/vehicles/tesla_model3.yaml`. `aib.rig.spec_path`
resolves it relative to the rig's file, else under `aib.deps.DEPS`, which is
`Path(__file__).parents[3] / "deps"`: aib's checkout's `deps/`. A symlinked install's
`aib/deps.py` resolves into the checkout, so `deps/` is found. A copied install's resolves
into `install/aib/lib/python3.10/site-packages/`, three levels up has no `deps/`, and the spec
is not found. The spec is installed (sim_vehicle_spec installs `vehicles/`, `generated/` and
`catalogs/` to its share); aib never looks there.

## Fix (planned, aib `issue-266`)

`spec_path` resolves a spec the rig names by package (`<package>/<path>`) through the installed
package first: the `<prefix>/share/<package>` of the first prefix on `AMENT_PREFIX_PATH` whose
ament index lists the package, as `ament_index_python` finds it, without importing it (Isaac's
Python may not have it). The checkout's `deps/` stays the fallback for a host with nothing
sourced (Isaac's Python on a checkout, `aib.gen`). Absolute and rig-relative paths are
unchanged.

Red first: an aib test with an installed layout (a prefix with the package's ament index
marker and its share), the rig outside the checkout and `DEPS` pointing nowhere; it fails
today. Then scensim_isaac_world's 5 EgoTests under a plain `colcon build` pass.
