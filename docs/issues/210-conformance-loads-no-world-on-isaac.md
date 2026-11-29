# 210: conformance loads no world on Isaac, so the lamp check (OpenDRIVE id 362) is refused

**Status:** open, owned by 243 (filed by 139 with issue 204's Isaac landing; number from 133,
2026-11-29; cause found by 243 the same day). The fix plan is approved by 133, and the code
waits for 139's 204 landing and 241's 208. **Severity:** low: the check's setup is wrong, not
the Isaac world server, and no scenario run is affected.

## What fails

`scensim_world_check conformance` on Isaac with Town01's map directory:

```
FAIL  a lamp shows the colour it was set to: OpenDRIVE id 362: refused: no lamp for OpenDRIVE id(s) 362
```

It fails on the 204 tree and on base siw 72a85631 + aib ecdc8cb alike. On CARLA the same check
passes: "OpenDRIVE id 362: Red, then Green".

## The cause: the checker's LoadWorld names no world

- The checker's `LoadWorld` (`scensim_world_check`, the `load` closure in main.rs) sends the
  map directory and the map's signal table, but leaves `world` empty.
- `scensim_world.proto` defines an empty world as "the server's default for the map (a flat
  ground plane; CARLA: the town named by the map directory)". So CARLA loads Town01. The Isaac
  world server, as specified, removes the preloaded town from `/World/env` and turns its flat
  ground plane on.
- It then gets 29 signals for a world with no lamps: "traffic signals: 0 of 29 matched to the
  world's 0 lamp(s) ... no lamp for OpenDRIVE id(s) 361, 362, 363, ...". 362 is the one the
  check reads back.
- 139's logs show the flat plane: the ego's wheels stand on
  `/World/defaultGroundPlane/collisionPlane` at (3.0, 0.8), after "world (default) loaded".

**Ruled out:**
- **The asset:** 139's `/mnt/wd/aeon/carla-usd/Town01/` matches the dataset's MANIFEST
  (Town01.usd 29fa030b..., Town01_physics.usda 629efd05...).
- **siw's lamp search:** opening Town01_physics.usda with pxr finds 36 lamps carrying
  `omni:simready:signalID` 360 to 395, 362 at `/Root/Intersections/TrafficLight3`. Referenced at
  `/World/env` and read as siw's `_lamps` reads it, it also finds 36 (`lamps210b.py`). The
  physics layer sublayers `./Town01.usd`, so it has the lamps.
- **A mapping-table gap:** 362 is a real light, with a head, in CARLA's Town01.

**A consequence for issue 204:** Isaac's conformance numbers there were measured on the flat
ground plane, not on Town01.

## The fix (plan approved by 133; tests first; not coded)

1. **The checker resolves the world as the bridge does, by the same code.** The bridge's rule
   is `WorldFile::for_map(<the server's name from Hello>, <lanelet2 map path>)`: it reads
   `<map dir>/<simulator>/world.yaml`, expands `${VAR}` and the published files'
   `${SWB_CARLA_USD}` token, and resolves a relative world beside the map. That code moves from
   the bridge into `scensim_core`, which both the bridge and the checker depend on. The checker
   then sends `world`, `ground_paths` and `map_origin` from it, and the signal table at that
   origin. One rule, not a second one.
   - With no world file, the checker keeps the empty world (the server's default). It
     reads the table's lamp first, and skips the lamp check only when the server refuses
     that read. The server's own answer decides, not a simulator's name. A named world that
     refuses fails the check.
   - **A limit of that rule:** a server whose default world should have lamps, but refuses,
     is skipped too. The skip is printed, naming the OpenDRIVE id and the refusal, so it
     stays visible.
   - A test asserts the rule's result for Town01 on both simulators.
2. **The Isaac world server warns when a load has signals but its world has 0 lamps:**
   "LoadWorld: N signal(s) but the world has 0 lamps (world: <usd or "the flat ground
   plane">)". That warning would have named this directly.

The order: scensim_world_protocol first (pushed by 243). Then siw's and scensim_carla_world's
deps bumps for equal pins, then scensim's pins with the bridge on the moved code. Each is
gated and asked of 133.

## Evidence

- NAS `autoveh/logs/092-e1/139/issue204/conformance/`: both world servers' logs, the
  conformance outputs (isaac-town01-base-72a85631.txt, isaac-town01-7d6beda6.txt,
  carla-town01-7d6beda6.txt), and 139's lamps210.py run on its copy.
- NAS `home/2026-11-29 issue 210 (243)/`: lamps210.py (the lamps in a USD) and lamps210b.py
  (siw's search on a stage with the town referenced at `/World/env`).
