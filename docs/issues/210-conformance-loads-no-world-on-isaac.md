# 210: conformance loads no world on Isaac, so the lamp check (OpenDRIVE id 362) is refused

**Status:** fixed, owned by 243 (filed by 139 with issue 204's Isaac landing; number from 133,
2026-11-29; cause found and fixed by 243 the same day). scensim_world_protocol 0a2b7b06, siw
5d9ff1c6, and the bridge on the shared rule in this landing. Isaac Town01 conformance passes,
lamp 362 included. **Severity:** low: the check's setup was wrong, not the Isaac world server,
and no scenario run was affected.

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

## The result (139's run, 2026-11-29)

Isaac Town01 conformance with siw 5d9ff1c6 and the checker at scensim_world_protocol 0a2b7b06
(plus 139's issue 209, local) reads **41 passed, 0 failed**:
- "PASS a lamp shows the colour it was set to: OpenDRIVE id 362: Red, then Green";
- "PASS a lamp the server does not have is refused".

The world server logged "world /mnt/wd/aeon/carla-usd/Town01/Town01_physics.usda loaded" and
"traffic signals: 29 of 29 matched to the world's 36 lamp(s) (29 by signal id, 0 by position;
87 lens(es))". There was no 0-lamp warning, and the ego's ground was Town01's roads, not
`/World/defaultGroundPlane`.

**The checker needs the stack's host settings now.** It reads the map's world file itself,
and Town01's names `${SCENSIM_CARLA_USD}`. 139's first run lacked it in the checker's
environment and failed visibly: "FAIL read the map's world file: .../Town01/isaac/world.yaml:
world: ${SCENSIM_CARLA_USD} is not set" (39 passed, 1 failed). The lamp check then skipped by
the server's refusal. The server logged the new warning, "LoadWorld: 29 signal(s) but the world
has 0 lamps (world: the flat ground plane)", so that warning was also seen live. The how-to
(`docs/how-to/your-world-server.md`) says to run the check with those settings.

**The `usd:` key is published data.** Of the map datasets' world files on the NAS, 18 write
`usd:` and none write `world:`:

| dataset | files |
|---|---|
| CARLA towns Autoware maps | 5 |
| NTU twin map | 9 |
| Haruna and Tsukuba courses | 2 |
| SVL Shalun | 1 |
| Town01 point-cloud Isaac world | 1 |

So world_file reads `usd` as a data-format exception, as the published files' `SWB_CARLA_USD`
token is, and its comment says so.

## Follow-ups

- **For the user:** `world` is the documented key, but no published world file writes it.
  Consider making `usd` the documented key, or migrating the datasets to `world`.
- **For the user (a dataset re-export):** the published CARLA towns Autoware maps dataset
  (2026-11-14) has a signal table (`carla/traffic_lights.yaml`) for Town01 and Town02 only;
  Town03, Town05 and Town10 have none. So conformance's lamp checks run from published data on
  Town01 and Town02 alone (CARLA Town02: lamp 479, 42 passed, 2026-11-29, 139), and so would
  any scenario on the other towns that commands a lamp.

## Evidence

- NAS `autoveh/logs/092-e1/139/issue204/conformance/`: both world servers' logs, the
  conformance outputs (isaac-town01-base-72a85631.txt, isaac-town01-7d6beda6.txt,
  carla-town01-7d6beda6.txt), and 139's lamps210.py run on its copy.
- NAS `home/2026-11-29 issue 210 (243)/`: lamps210.py (the lamps in a USD) and lamps210b.py
  (siw's search on a stage with the town referenced at `/World/env`), the plan (PLAN.md).
- NAS `autoveh/logs/092-e1/139/issue210-isaac-town01/`: the passing run (conf.txt, ws.log) and
  the run without SCENSIM_CARLA_USD (conf-no-usd-env.txt).
