# 210: Isaac's Town01 has no lamp for OpenDRIVE id 362, which conformance sets

**Status:** open, unowned (filed by 139 with issue 204's Isaac landing; number from 133,
2026-11-29). **Severity:** low. Conformance on Isaac's Town01 fails one check that is not
about the change under test. A scenario that sets that signal on Isaac would be refused the
same way. **Found:** 2026-11-29, 139, running `scensim_world_check conformance` on Isaac 6.2
Town01 for issue 204.

## What happens

The check "a lamp shows the colour it was set to" picks a signal from the map it is given
(`--map`, Town01's directory) and sets it. The Isaac world server refuses it:

```
FAIL  a lamp shows the colour it was set to: OpenDRIVE id 362: refused: no lamp for OpenDRIVE id(s) 362
```

It is not issue 204's. On the base, scensim_isaac_world 72a85631 with
autoware_isaac_bridge ecdc8cb (no INITIAL_SPEED), the same run fails the same check, 32
passed and 1 failed. With issue 204's change the run is 40 passed, and this is the one
failure. The other lamp check, "a lamp the server does not have is refused", passes.

## Not known yet

- whether the Isaac world's signal table (Town01's `isaac/world.yaml` and its lamps) lacks id
  362, or the check picks a signal that Town01's lanelet map has and the world does not;
- whether CARLA's Town01 has id 362 (its conformance passes every lamp check).
