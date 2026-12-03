# 266: aib finds a rig's spec only in its own checkout

**Status:** fixed on the autoware_isaac_bridge branch `issue-266` (0a2c350b; 139, 2026-12-03),
the scensim pin with it. **Severity:** medium. Any install that is not a symlink to a checkout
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

## Fix (aib `issue-266`)

- 4814eb7, red: `test_installed_spec` lays out an install as colcon does (a prefix with the
  package's ament index marker and its share), the rig outside the checkout and `DEPS` pointing
  nowhere. 3 of its tests failed; the checkout fallback and a spec beside the rig already held.
- 0a2c350b: `spec_path` resolves `<package>/<path>` under the checkout's `deps/` first, as before,
  then in the installed package's share: `<prefix>/share/<package>` of the first prefix on
  `AMENT_PREFIX_PATH` whose ament index lists the package, as `ament_index_python` finds it,
  without importing it (Isaac's Python may not have it). Absolute and rig-relative paths are
  unchanged.

The planned order was the installed package first. On newslab-server139, with another
workspace sourced on a checkout, that handed the rig the sourced workspace's older spec
(spec_hash 01b4d3f5 against the rig's 4087f140), and 24 aib tests failed on the spec_hash
check. So the checkout comes first; a test covers that order.

Results on 139: aib's tests 246 passed, with and without a workspace sourced. scensim_isaac_world
built with a plain `colcon build` and this aib: 575 tests OK (40 skipped), where 5
`test_catalogue.EgoTest` failed before.
