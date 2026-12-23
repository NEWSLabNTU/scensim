# Phase 064: SVL's Shalun Map in Autoware, CARLA and Isaac Sim

**Track**: part of [087](087-track-maps-twins.md) (consolidated 2026-11-18).

LG's SVL (LGSVL) simulator shipped a map of Taiwan CAR Lab, the automated-vehicle test field
at Shalun, Tainan: a 3D scene of about 200 x 140 m, with Lanelet2, OpenDRIVE, Apollo and
Autoware vector maps of its roads. SVL's asset store shut down in 2022. This phase brings the
map into our three stacks: its lanes to Autoware and CARLA, its 3D model to Isaac and CARLA,
all in one frame.

**Status**: in progress, 2026-10-30. Done on 241:
- the conversion;
- CARLA: imported, packaged and driven.

Not yet done:
- the Isaac world rendered: 241's GPUs are held by another user's vLLM, and the RTX
  renderer cannot allocate buffers in the 1.3 GB left;
- an Autoware run.

**Source**: user direction 2026-10-30: "the discontinued LGSVL provided online map assets.
One of them is in Taiwan. Let's see if we can get that map", then "how we can import the
Shalun map to Autoware, CARLA and Isaac Sim for both 3D model and lane map".

## Where the map comes from

SORA-SVL (github.com/YuqiHuai/SORA-SVL), a local replacement for SVL's cloud, published
SVL's whole asset library on Google Drive (folder `10KX_VKcahLyV40mGoUWhrfjtE02IqOuq`):
- `maps.zip` (8.5 GB, 94 assets);
- `hdmaps.zip` (264 MB);
- `preview.zip`;
- `vehicles.zip`;
- `plugins.zip`;
- `geojson.json`, the store's lane geometry with each map's origin.

Shalun is asset `fce86ba3-a4d3-4a56-9b18-97975168cbc8`. The only map with an origin in
Taiwan is lat 23.000, lon 120.227. The local copy is `/mnt/toshiba/aeon/svl-assets/` on 241,
with Shalun under `Shalun/`.

The asset is a zip:
- `manifest.json`: format `com.svlsimulator.5`, `mapOrigin` (215743.6, 2546179.0);
- the HD maps: `lanelet2/Shalun.osm`, `opendrive/Shalun.xodr`, `apollo50/base_map.bin` and
  `autoware/AutowareVectorMap.zip`;
- a preview image, showing the "Taiwan CAR Lab" sign;
- Unity 2020.3 asset bundles: `_environment_main_linux` (8.7 MB) and
  `_environment_textures` (31 MB).

The scene holds:
- 1262 renderers over 1110 meshes;
- 35 HDRP materials and 56 textures;
- 1018 mesh colliders;
- 98 lights.

The lanes hold:
- 263 lanelets;
- 28 traffic lights;
- 23 stop signs;
- 28 crosswalks;
- curbs.

## The frame

SVL places a map on the earth with its `MapOrigin` GameObject:
- `OriginEasting`/`OriginNorthing` = 215743.6, 2546179.0, in UTM zone 51;
- AltitudeOffset is 27.85 m.

A point's UTM position is its position in MapOrigin's local frame plus that origin: local x
is east, local z north. Shalun's MapOrigin turns -90 degrees about Unity's y.

So the map's local ENU frame is Unity (z, -x, y) after undoing that turn. That is a mirror
of Unity's left-handed frame, so every triangle's winding reverses.

Measured agreement:
- **Lanelet2:** the export's `x`/`y` tags are in this frame. They match a UTM inverse of its
  `lat`/`lon` to within 0.4 m; SVL's own conversion is that far off.
- **OpenDRIVE:** SVL wrote it turned 90 degrees: map (east, north) = (y, -x) of the file's.
  This was found by matching geometry starts to lanelet nodes: median 0.00 m under that
  transform, 1.3-2.4 m under the seven others.
- **The 3D scene:** the asphalt and the lanelets coincide in a top-down plot.

All outputs use this frame:
- **Autoware:** MGRS 51QTF, whose local frame puts the origin at (15743.6, 46179.0).
- **Isaac:** the world frame is the map's local ENU, and `world.yaml`'s `map_origin` is
  (15743.6, 46179.0, 0).
- **CARLA:** its world is the OpenDRIVE frame with y negated, as for every OpenDRIVE map.

## Tools (`scripts/svl_import/`)

- `unity_dump.py` (UnityPy 1.25) reads the bundles into plain files:
  - one npz per mesh;
  - `materials.json`;
  - PNG textures;
  - `scene.json`, which holds every renderer's world matrix, the lights, and MapOrigin's
    origin and yaw.

  Unity's built-in meshes (cube, cylinder and so on) are not in the bundle and get stand-ins.
  Shalun uses 23 cylinders.
- `svl_to_usd.py` (Isaac's Python) writes `isaac/world.usdc`:
  - every instance baked into the map frame: 125 750 triangles;
  - UsdPreviewSurface materials with the base-colour map and its tiling, plus normal maps;
  - colliders where Unity had a MeshCollider;
  - SimReady Q-codes by material: asphalt Road; paint, arrows and crosswalks RoadLine;
    sidewalks and curbs SideWalk; grass Terrain; buildings Building.

  It also writes `world.yaml`, whose 226 ground paths are the labelled ground meshes. Unity's
  lights are left out: the world server's sun and sky light the scene.
- `svl_to_autoware.py` writes the Autoware map dir:
  - `lanelet2_map.osm`: lat/lon recomputed from the x/y tags, with MGRS `local_x`/`local_y`.
    Stop signs `usR1-1` become `stop_sign`, Autoware's subtype. 235 road lanelets get
    `speed_limit` 30 km/h.
  - `map_projector_info.yaml`: MGRS 51QTF.
  - `pointcloud_map.pcd`: every mesh sampled at 0.1 m and thinned to 0.1 m voxels, 7.4 M
    points. Intensity is set by material: paint 200, asphalt 20.

  The lanelets load in Lanelet2 with 0 errors: 263 lanelets, 51 regulatory elements.
- `svl_map_fixes.py --map shalun` repairs two defects of SVL's own Lanelet2 export, which
  Autoware stops on (issue #375; section "Autoware's departure checks and map svl-2" below). It
  reads `svl_to_autoware.py`'s `lanelet2_map.osm` (map_version svl-1), checks the geometry it
  repairs, and writes map_version svl-2.
- `svl_to_carla.py` (Python 3.11 with pip `bpy` 4.2) writes a CARLA import package:
  - **The OpenDRIVE:** turned into the map frame, and its signal controllers rebuilt (below).
  - **The FBX:** built in Blender in the map frame and exported with Blender's defaults. UE
    imports it in cm with y mirrored, which is CARLA's convention. Meshes are merged and
    named as CARLA's import tags them: Road_Road, Road_Marking, Road_Sidewalk, Road_Curb,
    Road_Grass, Building_*, Prop_*.

    Traffic lights and stop signs are left out of the FBX, because CARLA spawns its own from
    the OpenDRIVE signals. SVL wrote CARLA's signal types, 1000001 and 206.
  - **The package JSON** for `make import`.

### SVL's OpenDRIVE crashes CARLA

`carla.Map(name, xodr)` segfaults on SVL's file, the original as much as the turned one.
gdb places it in `MapBuilder::SolveControllerAndJuntionReferences` (MapBuilder.cpp:941).

The cause: SVL's 16 controllers name signal ids that do not exist (`"174"`; the signals are
`signal_5` and so on), and CARLA dereferences them unchecked. Keeping one junction at a time
showed it: the 8 junctions with controllers crash, and the 9 without do not.

`fix_controllers` drops them and gives each traffic light its own controller, listed under
the junction at its road's end: 28 controllers. The world server sets light states anyway.

After the fix, CARLA 0.9.16's client parses the file:
- 373 topology edges;
- 28 traffic lights and 23 stop signs as landmarks;
- 0.5 m waypoints a median 0.10 m from the Lanelet2 centrelines.

The 95th percentile is 3.4 m: lanes in the OpenDRIVE that have no lanelet (to check).

## Outputs (on 241: `/mnt/toshiba/aeon/svl-assets/Shalun/`)

| Dir | What |
|---|---|
| `dump/` | unity_dump.py's meshes, textures, materials and scene |
| `map/` | the Autoware map dir: `lanelet2_map.osm`, `map_projector_info.yaml`, `pointcloud_map.pcd` |
| `map/isaac/` | `world.usdc`, `textures/`, `world.yaml` |
| `carla/` | `Shalun.json`, plus `Shalun/Shalun.xodr`, `Shalun.fbx` and its textures, for CARLA's `Import/` |
| `topdown.png` | the scene by class with the lanelets over it, the frame check |

## CARLA, done on 241

241's own CARLA 0.9.16 editor build (`/mnt/toshiba/aeon/carla-src`, roadmap 043) took the
package:
- **Import:** `Util/BuildTools/Import.sh --package Shalun` (the four commandlets) wrote
  `Content/Shalun/` with 0 errors. The editor could not re-save CARLA's own `BaseMap`, which
  does not touch this map.
- **Package:** `Package.sh --packages=Shalun` cooked it in 305 s, giving
  `Dist/Shalun_294096e-dirty.tar.gz` (251 MB).
- **Install:** `ImportAssets.sh` put it into the 0.9.16 binary
  (`~/Downloads/CARLA_0.9.16`).

A server with `-nullrhi` on port 2400 loaded `Shalun`:
- 79 spawn points;
- 28 traffic lights;
- 22 of the 23 stop signs (one is to find);
- a Tesla Model 3 at the first spawn point settled onto the road surface (z 0.00) and drove
  up the lane at 0.4 throttle, within 0.4-1.3 m of the lane's waypoints.

So the FBX's collision lies on the OpenDRIVE's roads. Not yet looked at: the picture, since
there is no rendering on 241's GPUs now, and whether the FBX is mirrored against the roads,
which needs a camera image or a top-down view.

## CARLA's FBX is not mirrored (ray cast)

With no rendering on 241, the check was done in physics. `world.cast_ray` from 60 m down, on
a 4 m grid over the map in a `-nullrhi` server, was compared with our meshes rasterized on
the same grid:

| | footprint IoU | |dz| median / p95 | points above 2 m that agree |
|---|---|---|---|
| as imported | 0.94 | 0.000 / 0.000 m | 65 of our 67 |
| ours mirrored in y | 0.54 | 0.000 / 5.6 m | 0 of 67 |

CARLA hits 1224 points against our 1308; the difference is surfaces without a collider.

## Autoware's planning simulator (issue 028)

Autoware 1.5.0's planning simulator on the map dir (sample vehicle, domain 42):
- **Map and routing work:**
  - localization initialises;
  - the mission planner accepts a route of 252 m through 7 junction lanelets.
- **A goal too near a lanelet's end** is refused ("Goal's footprint exceeds lane!"). Put
  goals mid-lanelet.
- **The map loader** wanted a `format_version`. `svl_to_autoware.py` now writes a `MetaInfo`
  element (1.2.0).
- **No trajectory:** behavior_path_planner publishes its path, but behavior_velocity_planner
  never does. Its container's RSS grows about 75 MB/s with one thread at 100 % CPU, until the
  OOM killer stops it (60.8 GB when I stopped it by hand). See
  [issue 028](../issues/028-shalun-velocity-planner-runaway.md). Autoware does not drive
  Shalun yet.

## Autoware's departure checks and map svl-2 (issue #375)

Measured on 2026-12-23 in Autoware 1.5.0's planning simulator (sample vehicle, CPU only), on the
route of issue #375: from lanelet 527 to a goal on lanelet 56. On map svl-1 the ego stops twice,
for good each time, and neither stop is an Autoware bug:

1. **At the junction lanelet 2326.** The lane departure checker reports `lane_departure ERROR`
   and the MRM handler makes an emergency stop. The ego's footprint crosses curbstone 2312, which
   the checker treats as uncrossable (`boundary_types_to_detect: [curbstone]`). At standstill the
   footprint still crosses it, so the stop never clears. Curbstones 2312, 2339 and 2387 are the
   right bounds of the straight junction lanelets 2313, 2340 and 2388, each drawn from one corner
   kerb across a road mouth to the next. Ten other junction lanelets cross them: 2321 and 2326
   cross 2312; 2345, 2352, 2354 and 2357 cross 2339; 2364, 2368, 2373 and 2376 cross 2387.
2. **Before the turn 681, 1198, 56.** The path optimizer stops the ego at a virtual wall
   (`enable_outside_drivable_area_stop`), with no velocity factor. Lanelet 1198 turns 100
   degrees round the nose of an island in a lane 3.4 m wide, and its right bound runs
   44, 1196, 44, a spike. The point cloud shows the island's kerb where the lanelets put it, so
   the turn is real. The sample vehicle turns at a rear-axle radius of 3.3 m or more and has to
   swing past 56's left line to make it, out of the drivable area.

Switching off one check at a time while the simulator ran confirmed each stop.

`svl_map_fixes.py` makes map svl-2:
- the three curbstones become `virtual`, as the junction's other lanelet bounds are;
- 1198's right bound becomes the kerb from node 44 to node 45, and 56's kerb starts at 45;
- 1198's left bound becomes an arc of radius 6.5 m about the turn's centre, from node 675 over
  the start of lane 71 to node 41, and 56 starts at 41 and 45;
- 56's left bound becomes a copy of way 43 without node 42, because 71 keeps 43 from node 42.
  56 and 71 no longer share a bound, so Lanelet2 no longer offers a lane change between them on
  that curve;
- the arc reaches past node 42 over lanes 71 and 1248, so 1198 now conflicts with 71, 1227 and
  1248 as well as with 1210 and 1231, as on svl-1. Autoware's intersection and blind-spot
  modules on 1198 may then attend to cars on 71 and 1248 at the turn: it is shared road there;
- the spike's way 1197 and node 1196 are removed.

Results on svl-2:
- **Loading:** the map loads with 0 errors, and its routing graph has none.
- **Live:** with both checks on and no parameter changed, the ego reaches the goal of issue
  #375 in three runs out of three.
- **Footprint audit:** the sample vehicle's footprint is swept along each lanelet's Autoware
  centreline (5 m resolution), with the rear axle on it, and tested against every curbstone.
  The lanelets whose footprint crosses one drop from 36 of 235 to 19. Nine of the ten junction
  lanelets are clear. The tenth, 2345, a tight right turn into lanelet 803, still touches 803's
  own corner kerb 802, as do the other 18 lanelets on tight curves. This audit holds the rear
  axle on the centreline, so it overstates those hits: the route of issue #375 drives three of
  the 19 lanelets (527, 1166, 913) without a stop.
- **Short emergency stops remain** on both maps: blips of 0.1 to 0.7 s on lanelets 663 and 772,
  where the predicted footprint grazes a corner kerb; the ego drives on.

The svl-2 map dir sits next to the svl-1 folder in the lab's dataset store, with a README and
SHA256SUMS; the svl-1 folder is left as it is. Like svl-1, it is not published: the licence of
SVL's asset library was never established.

Until a stack uses svl-2, a scenario on svl-1 must keep the ego off the ten junction lanelets
above and off the turn 681, 1198, 56. On svl-2, 2345 may still stop: its footprint touches
the corner kerb 802 in the audit above.

## Isaac on 241

`scripts/svl_import/isaac_probe.py` renders a world headless to PNGs.
- On GPU1 (1.3 GB free beside the vLLM), Isaac boots and loads the stage.
- The RTX renderer then fails: `[omni.rtx] Unable to allocate buffer ... Rendering failed`.
- The world server needs a GPU with several GB free: 133's, or 241's once the vLLM is gone.

## Next

1. **Isaac:** on a host with a free RTX GPU, `just isaac-world world:=<map dir>`. Check:
   - the textures, the tiling, and the normal maps' sign;
   - colliders under the wheels;
   - the RTX lidar's returns;
   - the Q-code ground paths.
2. **CARLA:** look at it once a GPU is free:
   - a camera image, to confirm the FBX is not mirrored against the roads;
   - the 23rd stop sign;
   - our bridge's `load_world` and a scenario on it.
3. **Autoware:** fix issue 028 first (one behavior_velocity module at a time, under a memory
   cap). Then `map_path:=<map dir>` and check:
   - NDT on the sampled PCD against the RTX lidar in Isaac;
   - routing across the junctions;
   - the stop-sign and traffic-light modules on the converted regulatory elements.
4. **SSv2:** an OpenSCENARIO on the Lanelet2 map.
5. **Open:** the OpenDRIVE lanes without a lanelet. Also the PCD's intensity is a stand-in;
   SimReady non-visual materials would make the RTX lidar's intensity match.
