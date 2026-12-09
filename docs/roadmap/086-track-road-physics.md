# 086: Track C: Road and Terrain Physics

One tyre-and-ground model: surfaces and soil (wet, gravel, mud, sand, snow), calibration against measurements, the scenario choosing its ground, small obstacles and roughness, and the road section itself (bank, crown, edges).

**Status:** tracked in [#59](https://github.com/NEWSLabNTU/scensim/issues/59). At the cutover (2026-12-03): consolidated 2026-11-18 from 047, 052, 053, 056, 066, 069. Owner swb 118 from
2026-11-20 (user, through 133). 2026-11-20: re-planned as one model ("The plan" below),
approved by 133 the same day with its three decisions. C1 done 2026-11-20 (scensim_isaac_world
87e0ea1, pins f00f02a2). C2 done 2026-11-20 (scensim_world_protocol 2519aca, scensim_isaac_world
51a95b4, pins 7aad5216). C3 done 2026-11-20 (scensim_isaac_world 98a5d8c, pins 4c67e51d); the
courses' dataset revision prepared, not published. C4 landed 2026-11-20 (scensim_isaac_world
6177ced, scensim 82787b91), done 2026-11-25 (056's acceptance: Town01 by 241, items 1 and 2 on Haruna). C5 started 2026-11-23 in four
steps ("C5's steps" below); C5a done (scensim_isaac_world ea35f35), C5b done
(scensim_isaac_world b5de87b, its fixture course and checks), C5c done (scensim_isaac_world
7eb96cc, the lip fixtures and the strips as zones), C5d done with one failed check
(scensim_isaac_world 33c6aae: the maps pass, the fixture's localization fails), C5d2 done
(scensim_isaac_world 41a0102: the fixture with guardrails and trees passes). C5's exit
pairing done (2026-11-23): the slope matrix and haruna_down unchanged by C5; C5 closed
2026-11-23 (133's review).
Issue 077's cause is confirmed (2026-11-20, 118): PhysX's raycast wheel query takes Town01's
sharp curb face as the ground, and Town01 has no road layer. Its fix comes first, ahead of C5:
recheck the sweep (066 R1's check, from C6). If the sweep no longer throws the car, aib switches
to it. Otherwise the curb becomes C5's lip on a Town01 road record.

**Research rule** (user, 2026-11-18): a research track does not wait for scensim releases.
Its work runs on current scensim main, and it moves to each new scensim release when that
release is published (rebuild, rerun the track's reference runs), as a deliberate step.

**Consolidated** 2026-11-18 (user: "Have A-D"): the phases below keep their own documents as
history and detail; this document is the track's plan and status from now on, and new work
is planned here.

## Parts

| phase | what | status | left |
|---|---|---|---|
| [047](047-off-road-surfaces.md) | off-road surfaces | done 2026-10-23 (every step and acceptance item) | nothing; its open ends moved to 052 and 053 |
| [052](052-isaac-physics-completeness.md) | Isaac physics, feature-complete | in progress: steps 1-5 done (physics egos) | the lead NPC's sinking seen by camera and lidar; Autoware egos with 039 |
| [053](053-terramechanics-calibration.md) | soil calibration against published measurements | in progress: sand, mud and snow fitted | dirt (no data); dropping the flags; the field (040) |
| [056](056-scenario-surface-maps.md) | the scenario chooses its ground | planned | named surface maps, label classes |
| [066](066-small-scale-road-physics.md) | small-scale road physics: rocks, roughness | in progress: R0, R2, R3, R5 done; R4 three slices | R1 checks, R4, R6 wheel hop, R7 sensors, R8 the section |
| [069](069-road-tilt-load-and-edges.md) | road tilt, tyre load and the road's edge | planned, design only | the road-section record (E0, this track's C3); E1, E2, E4: Track B, unassigned |

## Folded in

- Isaac only today; CARLA 1.0's Chaos vehicle ([083](083-carla-1-0.md) step 5) is a second target for the surface classes.

## The plan (re-planned 2026-11-20)

### What there is today

Three files describe the ground to the simulator, written by different hands and read
separately:

| file | phase | holds | written by | read by |
|---|---|---|---|---|
| `<map>/surfaces.yaml` | 047 | a class per ground label (`defaults`), zones (polygons, class, wetness, water depth, soil) | hand; the course builder (labels only) | the Isaac world server's surface layer; nothing on CARLA |
| `scensim_isaac_world/config/surface_classes.yaml` | 047, 053, 054 | per class: friction, wet factors, the tyre curve's shape, hydroplaning, soil (Bekker-Wong-Janosi), its calibration source | hand; 053's fits | the Isaac surface layer and soil |
| `<map>/road_detail.yaml` | 066 R3 | corridors: a centreline, a seed, roughness class, one constant `section` (half width, crown, shoulder), ruts, potholes, washboard, water bars, rocks | hand | the Isaac road layer (contact, render tiles, rocks) |
| `course/section.npz` | 069 E0 | per 1 m station: bank, crown, vertical curvature, per side shoulder, lip, foreslope, ditch, run-off, barrier, hazard class | nobody yet (planned) | planned: Isaac's ribbon, `road_detail`, the rails, autoware-drift's `Track` and plant |

Two of them already overlap: `road_detail.yaml`'s constant `section` and 069's per-station
section are the same thing at two resolutions, and 069's `shoulder_surface` and
`runoff_surface` are surface classes that `surfaces.yaml` would otherwise hold as zones. And
the course builder computes the ground's drop for the guardrails (`course/props.py`) and
throws it away.

### What 070 and 072 taught

- **070 (the Isaac ego did not start downhill).** PhysX's sticky-tyre hold leaves only on drive
  torque, so a brake request below the floor held the car on a 3.1 deg slope. The ground's
  grade decides whether a car moves at all at low speed, and the fault sat between the
  car's computers and PhysX, not in the ground. So: a step that touches the tyre contact
  (066 R5, R6, R8) reruns aib's slope matrix (`aib.steptest`: start and hold on a downhill,
  flat and uphill) as part of its exit check, and the car's side (aib, sim_vehicle_ecu) stays
  a consumer of the ground record, never a writer.
- **072 (Haruna's point cloud was too large for the compare-map filter).** A map's files are
  read by consumers we do not own, and their limits (an int32 voxel count) set the format. The
  error showed up 230 m down the course as an obstacle stop, far from its cause. So: every
  record is checked when it is loaded, by the code that reads it, naming the fix; a road
  change that moves the ground (bank, crown, lip) regenerates Autoware's maps (point cloud,
  lanelet heights) from the same meshes, in the layout the profile expects (divided above a
  size); and a record change in a published map is a dataset revision with a new tag (scensim
  resolves the newest tag), which the user publishes.

### Shared data and consumers

**Shared data: two records, both in the map directory, both simulator-neutral.**

1. **The surface record**: `surfaces.yaml` as it is (label defaults, zones), plus the class
   table it names. The class table moves out of the Isaac world server into
   `scensim_world_protocol` (installed share, versioned with the protocol), so that the CARLA
   world server and the road record read the same class names and values without depending on
   Isaac's package. Classes keep every field they have; a simulator uses what it can (CARLA:
   `mu`, `wet`; Isaac: all of it).
2. **The road record**: `<map>/road_detail.yaml`, a list of corridors, each with a centreline,
   a seed and its section **per station**, which takes the place of 069's planned
   `course/section.npz` (C1 kept the file's name: the `isaac-road-physics-stages` dataset and
   scensim's testbench key `ground.<map>.road_detail` already carry it, and renaming it would
   need a dataset revision for nothing):
   - per corridor in YAML: `centreline` (or `stations: <corridor>.npz`), `seed`, `roughness`,
     `ruts`, `potholes`, `washboard`, `water_bars`, `rocks` (066 R3/R4's keys, unchanged);
   - the section: either constants in YAML (today's `section:`, expanded to every station) or
     arrays in `<corridor>.npz` over the corridor's stations: 069's fields with 066 R3's
     (`half_width`, `bank`, `crown_offset`, `kappa_v`, and per side `crown`, `shoulder`,
     `foreslope`, `ditch_depth`, `ditch_bottom`, `backslope`, `lip_h`, `lip_angle`,
     `runoff_len`, `barrier_offset`, `shoulder_surface`, `runoff_surface`, `hazard`; in the
     .npz `<field>_left` and `<field>_right`);
   - surfaces in the section are class names of the surface record's table; the shoulder and
     run-off strips become zones of the surface layer, generated from the record at load, not
     written twice;
   - `schema: 1` at the top; a reader refuses a newer schema by name.

**Who writes them.** Never the simulator at run time.

| writer | writes | when |
|---|---|---|
| the course builder (`scensim_isaac_world.course`) | `road_detail.yaml` and the `.npz` for a generated course (Haruna, Tsukuba): sections from its own geometry, `kappa_v` from the smoothed profile, the hazard classes from one classifier (today's rail rule, kept) | at build; shipped in the course's dataset |
| a map author | `road_detail.yaml` with constant sections for a town corridor, `surfaces.yaml` zones | by hand, checked by `road_detail check` and `surfaces check` |
| 053's fits | the class table's soil rows and their `calibration:` | per fit |
| later, a twin fitter (087) | sections fitted to a scan with a curvature penalty (069's note on noisy sections) | per twin |

**Who reads them (the consumers).**

| consumer | reads | phase |
|---|---|---|
| Isaac surface layer | surface record; the record's shoulder and run-off strips as zones | 047 (done), extended |
| Isaac road layer: contact, render tiles, rocks | road record (per-station section, detail keys) | 066 R3-R7 |
| Isaac course geometry: ribbon, rails, Autoware maps | road record (bank, crown, lip, barrier) | 066 R8 |
| the scenario | names a surface map, sets label classes (`swb.surface_map`, `swb.default.<Label>`) over the surface record | 056 |
| CARLA world server (0.9.16 and 1.0 Chaos) | surface record: zones as friction trigger boxes, `mu` and `wet` | new, step C7 |
| autoware-drift's planner and plant (Track B, 085) | road record (`Track.from_swb_course`) | 069 E1, E2, E4 (Track B, unassigned) |
| aib, sim_vehicle_ecu | nothing directly; they feel the ground through PhysX and the contact forces | 070's slope matrix as a check |

So of 047/056/069: **047's `surfaces.yaml` and class table, and 069's section, are the shared
data**; 056, 066's layers, CARLA and the planner are consumers. 069 splits: E0's record is
this track's, E1, E2 and E4 (the planner's equations and edge pricing) are Track B's work in
autoware-drift, reading the record: Track B, unassigned (085 has no active owner).

### Steps

Each step on current scensim main; the exit check is what lets the next step start.

| step | what | effort | exit check |
|---|---|---|---|
| **C1. The road record and its reader** (done 2026-11-20) | `road_detail.yaml` schema 1; a pure reader and checker in `scensim_isaac_world` (`road_record`, every problem named, `road_detail check <map>`); constant sections and per-station `.npz` both become stations | 1 week (took 1 day) | every converted example builds the same detail tiles, byte for byte (tile hashes before and after); `test_road_detail`, `test_road_layer` pass; a malformed record lists every problem |
| **C2. The class table moves to the protocol package** (done 2026-11-20) | `surface_classes.yaml` into `scensim_world_protocol`'s share; both world servers find it there; the road record's surface names checked against it | 3 days (took half a day) | Isaac: the Town01 soil, mud and snow scenarios pass as on 053 step 5; an unknown class in a section or zone is refused at load |
| **C3. The course builder writes the record** (069 E0, swb half; done 2026-11-20) | `road_detail.yaml` + `<corridor>.npz` from the builder: bank 0, today's section, `kappa_v` from z, the hazard classifier from today's rail rule; `props.py` places rails from `barrier_offset` | 1 week | Haruna and Tsukuba rebuilt: the same rails at the same positions, the world USD unchanged except the new files, `haruna_down` still passes; the course's dataset revision prepared, published only on the user's go |
| **C4. Named surface maps** (056; landed 2026-11-20; done 2026-11-25, acceptance below) | as 056's steps 1-5 | 1-1.5 weeks | 056's acceptance: Town01's soil scenarios one after another on one world server, no file copied |
| **C5. Isaac's geometry from the record** (066 R8) | the ribbon tilted by bank and crown; `road_detail` per station; the lip; the shoulder and run-off strips as surface zones; Autoware's point cloud and lanelet heights regenerated from the same meshes, divided when large | 1.5-2 weeks | Isaac's road height and cross slope within 5 mm and 0.1 deg of the record at every station; lip re-entry fixtures (5, 10, 15 cm at 90, 45, 30 deg); aib's slope matrix unchanged; `haruna_down` passes on a course with a nonzero crown |
| **C6. The rest of 066** | R1's checks, R4 rocks finished, R6 wheel hop, R7 sensors and Autoware, all reading the road record | 5-7 weeks, in 066's order | 066's acceptance; aib's slope matrix and 055's manoeuvre suite unchanged on smooth road |
| **C7. CARLA as a second target for the surface record** | the CARLA world server reads `surfaces.yaml`'s zones as friction trigger boxes (class `mu` x `wet`) and takes `swb.zone.<id>.*`; on 0.9.16 first, then on CARLA 1.0 once 083 step 5 maps the spec to Chaos; label defaults stay asphalt (CARLA's towns have no ground labels per wheel) | 1 week (0.9.16), 3-5 days more (1.0) | a wet zone and a split-mu zone change the CARLA ego's stopping distance and yaw the same way as on Isaac, within 25 % of Isaac's for the same class, on both CARLA versions; the T3 suites unchanged without zones |
| **C8. Calibration and the open 052 item** (independent) | 053: dirt when data comes, step 4 (dropping the flags); 052: the lead NPC's sinking seen by camera and lidar | as data allows; 052's item about 1 week | 053's and 052's own acceptance |
| **C9. Every car on the sweep** (issue 077's option B; registered 2026-11-20, the user's choice; not started) | aib's default `wheel_query` becomes `sweep` (with its bump stop, landed opt-in in 077), so every Isaac car climbs a curb. The mud classes (047 S5, 053, 054; fitted under the raycast) are refitted under the sweep. The cause of the sweep's yaw-rate chatter on a straight stop on mud is found and removed | 2-3 weeks (estimate) | 055's mud pad back within the fits' tolerances; it stands today at mud_circle 21.3 m off its line against -1.1 under the raycast, mud_dlc peak sideslip 10.7 against 20.8 deg, mud_sine heading change -32 against -42 deg; no yaw rate on `mud_brake` (the sweep's chatters by about 0.5 deg/s); dry and wet within 055's tolerances; aib's slope matrix, haruna_down, isaac_soil and the road_physics example unchanged |

#### C1: the road record (done 2026-11-20)

scensim_isaac_world 87e0ea1 (`road_record`, `road_layer.parse`), pins f00f02a2;
[reference: road physics](../reference/road-physics.md), "The section along the road".

- `road_detail.yaml` takes `schema: 1` (absent: 1; a newer one is refused, naming the update)
  and, per corridor, `section:` constants or `stations: <file>.npz` beside it. Every field
  has a default, a range and a meaning (`road_detail keys`); every problem is listed with
  where it is (the corridor, the field, the station).
- Today's road layer shapes the road with one symmetric section. A record it cannot express
  yet (banked, a lip, an offset crown, a shape that changes along the road or between the
  sides) is refused when the world loads, naming what differs; `road_detail check` notes it
  instead. `kappa_v`, the surfaces, the barrier and the hazard are carried, unread by Isaac
  until C3 and C5.
- Exit check: the detail tiles (surface heights and zones, sha256 over every tile within 4 m
  of each corridor's first 40 m) are byte-identical before and after for both examples
  (`proving_ground` d4a5a16f..., `town01` 429148cc...) and the stages dataset's `road_town`
  (429148cc..., the same road as the example). A constant record written as an `.npz` makes
  the same tiles as its YAML constants (test). Tests: 13 new (`test_road_record`), the world
  server's 287 pass.

#### C2: one class table (done 2026-11-20)

scensim_world_protocol 2519aca (the land_pin cascade bumped scensim_carla_world 4d95440 and
scensim_isaac_world e746674, pins 3f0f24fa), scensim_isaac_world 51a95b4 (pins 7aad5216).

- The table is `scensim_world_server/surface_classes.yaml`: package data
  (`scensim_world_server.classes.SURFACE_CLASSES`, what the Isaac surfaces read by default)
  and `share/scensim_world_server/config/surface_classes.yaml` for a world server that is not
  Python (C7). The Isaac world server's `config/` copy is gone; a map's own `classes:` in
  `surfaces.yaml` still wins.
- A road record's `shoulder_surface` and `runoff_surface` must be classes of the map's table:
  checked when the world server registers its maps, at every `LoadWorld`, and by
  `road_detail check`, naming the classes the table has.
- Exit check, adjusted: the plan's live check was the Town01 soil, mud and snow scenarios,
  but Town01 on Isaac does not render on 118 (driver 615.71.09, issue 005; 139's host). In
  its place: the moved table loads to an object equal to the old one (12 classes; the files
  differ only in the header comment); the installed build (j021 at 7aad5216) finds it, and
  `surfaces check` and `road_detail check` pass on the installed Town01 example; a live
  `haruna_down` on Isaac, the world server loading the course's `surfaces.yaml` with the
  shared table, passed (381.4 s simulated, 0 contacts, 118). An unknown class in a zone or
  a section is refused (tests). Tests: 3 new, the world server's 290 pass, the shell's 36.

#### C3: the course builder writes the record (done 2026-11-20)

scensim_isaac_world 98a5d8c (`course/record.py`, the builder's `record` step), pins 4c67e51d.

- The step runs after `geometry`, or alone from `course/centreline.npz` and
  `course/meshes.npz` with no fetch. It writes `course/road_detail.yaml` and
  `course/section.npz`: the builder's own section (level, the lanes and the shoulder, no lip
  or ditch), `kappa_v` from the smoothed profile, the centreline in the `.npz` (a record may
  now carry `x`, `y`, `z` in place of the YAML's `centreline`), and per side what lies past
  the edge from one classifier: `barrier` where props' rail rule puts a rail (at
  `barrier_offset`), else `runoff` at 1V:4H or flatter and `ditch` steeper, down or up (a cut
  face; 069 has no class of its own for it). A closed course repeats its first station.
- It is the course's record, in `course/`: the world server reads a map's road detail from
  `<map dir>/road_detail.yaml` only, so nothing changes in Isaac. Putting a course's record
  under the road layer (its contact, the ribbon from the record) is C5's.
- `props.guardrails` places the rails from the record; `usd` reads it and names the step
  when it is missing.
- Exit check: on the published Haruna and Tsukuba data (fff4cb0b) the rails from the record
  are identical to the old rule's, every segment exactly, at segment lengths of 1 to 6 m
  (Haruna 92 segments at 4 m, Tsukuba 46), so the published worlds need no rebuild and
  `haruna_down` drives the same world (it passed twice today on it). Haruna: 3055 stations,
  1527 m; left runoff 2285, ditch 414, barrier 356; right 2555, 122, 378. Tsukuba: 4285
  stations, 2142 m, left runoff 4056, barrier 229; right 4137, 148. `road_detail check`
  passes on both. Tests: 8 new (`test_course_record`, with the old rule frozen in it), the
  world server's 298; the full `just test` from `env -i` passed (with main's one-line
  justfile fix for C2's table path applied locally until 241's lands).
- The dataset revision is prepared on NAS home, `2026-11-20 086 C3 course road records
  (118)/`: the two courses' `road_detail.yaml` and `section.npz`, README, SHA256SUMS.
  Publishing it (with a new tag) is the user's.

#### C4: the scenario chooses its ground (landed 2026-11-20)

scensim_isaac_world 6177ced (pins cebb5557), scensim 82787b91; 056's steps 1-4.

- `scensim.surface_map=<name>` in a `RoadCondition` loads the map's `surfaces/<name>.yaml`
  (the testbench state's first) instead of its own `surfaces.yaml`, only while no wheel has
  driven on soil since the load or the last map: the old map's soil ground comes off, the new
  one's is built and settled, its rut sets live in `surfaces/<name>/ruts/`, and the rest of
  the condition is checked against it. It stays until a release, a new owner (both back to the
  world's own map) or the next `LoadWorld`. `scensim.default.<Label>=<class>` sets one ground
  label's class for the scenario, friction only. Every named map is checked when the server
  registers its maps, and `surfaces check <map dir>` checks them too.
- scensim: `ground.<map>.surface_maps: {<name>: <file>}` links each into
  `<state>/<map>/surfaces/<name>.yaml` at stack start (and removes links no longer named).
- The soil scenarios of 047, 052 and 054 moved from `scenarios/surfaces/` into the testbench
  `isaac_soil` (077's inventory item 19, blocked on per-scenario ground until now): each names
  its map in its Init and takes the stack's vehicle catalog; suite `soil` runs 053 step 5's set
  (soil, mud, snow) and the zones. `town01_dry` now opts in to `mud_wet` as the other mud maps
  do (refused since 053 flagged it). `scensim project check isaac_soil`: ok; all 11 maps pass
  `surfaces check`.
- Checks: tests 7 new in the world server (305), 2 in scensim; the full `just test` from
  `env -i` passed. Live on 118 (Town01 does not render there), the whole path on Haruna: a
  local testbench's `surface_maps` linked `state/haruna/surfaces/haruna_verge.yaml`, a copy
  of `haruna_down` named it with `scensim.default.SideWalk=gravel` in its Init, the world
  server logged the named map and the condition, and the run passed (381.4 s, 0 contacts).
- Open: 056 step 5 and its acceptance, `isaac_soil`'s suite on Town01 one after another on one
  world server, on 139 (asked of 133); and 056's "one scenario setting a label class beside a
  road it leaves" has no Town01 scenario yet.

#### C4's acceptance (found late and finished 2026-11-25, 118)

*Annotated 2026-11-25 (issue 158, 133's decision): these runs had the road layer's second grade
force (about the load times the grade, forward downhill). The judged items (the named map set at Init, a refusal reaching SSv2) do not depend on the
car's speed; scenario 1's crawl on sand (issue 157) halves with the fix, to the ramp's own. Not rerun.*


- **Item 3, found late (2026-11-25).** 241 ran it on 2026-11-20, assigned by 133: `isaac_soil`'s
  suite `soil` on Isaac Town01 at scensim cc7bf09, one world server, town01_soil, town01_mud,
  town01_snow and town01_zones one after another, each naming its own map from the testbench
  state, nothing copied: all four passed (6 min 19 s, no node exits before the stop). Record:
  NAS "2026-11-20 086 C4 isaac_soil on Isaac Town01 (241)"; its lock finding is issue 076. This
  roadmap still said the runs were pending; credit to 241.
- **Items 1 and 2, live on Haruna (Town01 does not render on 118, issue 005).** A local
  testbench `isaac_c4_haruna` (`/var/tmp/aeon/tb-c4`) on C6b's smooth Haruna map (`none`), with
  two named maps in its state: `haruna_sand` (Haruna's labels and a sand zone over the start,
  `soil: closed_form`, so no ground of its own on the sloped road) and `haruna_verge` (gravel
  verges). Its suite `c4`, five scenarios one after another on one world server, each a copy of
  haruna_down with its Init's road condition:
  1. `c4_named_then_late`: names `haruna_sand`; 20 m along, inside the sand, a road condition
     names `haruna_verge`; ends at 45 m.
  2. `c4_missing_map`: names `no_such_map`.
  3. `c4_next_gets_its_own`: names `haruna_verge`, with `scensim.default.SideWalk=gravel`; the
     whole drive.
  4. `c4_unknown_label`: `scensim.default.Kerb=gravel`.
  5. `c4_unknown_class`: `scensim.default.Terrain=moon_dust`.
- **118's predictions (before the runs).**
  - One world server serves all five (one pid).
  - 1: the world server loads `haruna_sand` (its zone `start_sand`) at the Init. The late
    condition is refused, with "scensim.surface_map: haruna_verge: a wheel has driven on soil
    since map haruna_sand". The refusal fails the bridge's environment update, so the scenario
    ends in error with that reason, before 45 m. (Should it go on and pass at 45 m instead, the
    refusal is still the item; the verdict says what a refusal does to a run.)
  - 2: refused at the Init, the scenario in error, the reason naming `no_such_map` and the maps
    there.
  - 3: the world server loads `haruna_verge` (the next scenario gets its own after the two
    refusals) and applies SideWalk's gravel; the run passes, about 381 s as haruna_down.
  - 4 and 5: refused at the Init, in error, the reasons "no ground label 'Kerb'" and "unknown class
    'moon_dust'".
  - Not tested here: 056 step 5's "one scenario setting a label class beside a road it leaves".
    haruna_down never leaves the road, so a label class beside it changes nothing the drive
    meets.
- **The first runs (2026-11-25, 01:56 to 02:05; GPU0 shared with another session's encode,
  nothing timed).** One world server for all five. NAS record to follow.
  1. `c4_named_then_late`: the world server loaded `haruna_sand` (1 zone) at the Init, and all
     four wheels were on sand (zone `start_sand`, mu 0.24 to 0.26) 5.5 s in. On the downhill
     road the car then crawled at 0.05 m/s (12.5 m in 238 s), so it never reached the 20 m point
     whose condition would name the late map. SSv2 timed the run out (error). The late refusal
     was **not tested**; the scenario, not the world server, missed it. The prediction stands.
  2. `c4_missing_map`: refused at the Init: "The simulator refused the environment:
     SetRoadCondition: RoadCondition refused: scensim.surface_map: no_such_map: no
     .../state/haruna/surfaces/no_such_map.yaml or .../assets/maps/haruna/surfaces/no_such_map.yaml
     (maps: haruna_sand, haruna_verge)" (the bridge's log and the JUnit). **Held.**
  3. `c4_next_gets_its_own`: the world server loaded `haruna_verge` (0 zones) with
     `scensim.default.SideWalk=gravel`, after the two runs before it: the next scenario got its
     own. **Held** for item 1's last clause and item 2's applying. The run then ended in error
     13 s in: the pilot had restarted after the run before it ended, and stock Autoware's
     `pose_instability_detector` died with "cannot store a negative time point in rclcpp::Time"
     (issue 027). The overlay that carries 027's fix was not built on this host ("Autoware
     overlay not built; running stock Autoware"). So the run did not pass, for a reason that is
     not C4's. **Failed** as predicted (pass), cause named.
  4. `c4_unknown_label`: refused, "scensim.default.Kerb: no ground label 'Kerb' (one of Road,
     RoadLine, SideWalk, Terrain, Ground, ...)". **Held.**
  5. `c4_unknown_class`: refused, "scensim.default.Terrain: unknown class 'moon_dust' (the table
     has asphalt, concrete, dirt, grass, ...)". **Held.**
  - One world server served all five: **held**.
- **Amended after the first runs (labelled): the second runs.** Scenario 1's late condition
  fires at 30 s of simulated time, when the wheels have been on the sand for about 25 s,
  instead of at a place, and the run ends at 60 s. Its prediction is unchanged. The Autoware
  overlay is built (`scensim autoware overlay`), and scenarios 1 and 3 run again, 1 then 3, on
  one world server. Prediction for 3 unchanged: it passes.
- **The second runs (2026-11-25, 02:08 to 02:17; Autoware's overlay built, its log names no stock
  fallback; GPU0 shared, nothing timed).** One world server, 1 then 3.
  1. `c4_named_then_late`: `haruna_sand` loaded at the Init. At 30 s, the late condition was
     refused: "scensim.surface_map: haruna_verge: a wheel has driven on soil since map haruna_sand;
     a surface m[ap is named before ...]", and the run ended in error with it. **Held.** (The car
     crawled on the sand again: issue 157.)
  2. `c4_next_gets_its_own`: `haruna_verge` loaded with `scensim.default.SideWalk=gravel` after
     the refused run, and the run passed, 408.5 s (haruna_down's 381 s and the slower start).
     **Held.** `pose_instability_detector` did not die.
- **C4 is done.** 056's acceptance: item 1 held (a map named and got; a missing one and one named
  after the car drove on soil refused with the reason; the next scenario got its own), item 2
  held (a label's class applied; an unknown label and an unknown class refused), item 3 by 241's
  run on Town01. Not tested anywhere: 056 step 5's "one scenario setting a label class beside a
  road it leaves" (no scenario leaves the road). Found on the way: issue 157. Record: NAS
  "2026-11-25 086 C4 acceptance on Haruna (118)".

### C5's steps (approved by 133, 2026-11-23)

- **C5a, the road layer per station.** `road_detail.StationSection` interpolates a record's
  section along the road: the bank, the crown line's offset, each side's crown, shoulder,
  foreslope, ditch and backslope, and the lip. A constant, symmetric, level record stays
  `road_detail.Section`. The layer no longer refuses a record it could not shape, nor takes a
  record's first station's left side with a note. Done 2026-11-23 (scensim_isaac_world
  ea35f35): 8 tests, the world server's 339 pass. Haruna's and Tsukuba's published records are
  both level (C3's builder writes a level section with no lip), so they still reduce to one
  `Section` and give the same road. A per-station corridor's tile takes 0.07 s against 0.043.
- **C5b, the ribbon from the record** (done 2026-11-23, results below). The course meshes tilt
  each strip by bank and crown, so PhysX's base road carries the cross slope, and the layer
  adds only what the mesh does not. Check: Isaac's road height and cross slope against the
  record at every station (within 5 mm and 0.1 deg), and midway between stations against the
  layer's own interpolation, so the mesh and the layer agree where the record says nothing. The
  nonzero-crown exit runs on a synthetic fixture course built by the same pipeline from a
  fixture centreline: a stated crown (2 to 3 %), a bank rising from 0 to 6 % through a bend,
  and a lip segment for C5c, driven with haruna_down's controller and checks. Haruna's and
  Tsukuba's records stay level: their only elevation source, GSI's 5 m DEM, cannot resolve
  either (one or two samples across a 6.5 m carriageway, a vertical error of about 0.3 m
  against a crown's 6 cm or a hairpin's 0.4 m of superelevation). A record gains a crown or
  bank only from a source that resolves it (a lidar point cloud, a survey), named in the
  record.
- **C5c, the lip and the strips.** The lip as a step in the mesh at the carriageway's edge, and
  the shoulder and run-off as surface zones from the record (C2's class table). Check: the lip
  re-entry fixtures, 5, 10 and 15 cm at 90, 45 and 30 deg. Each case's expected outcome
  (re-enters or held) is written into the fixture file from the record's rule before any run.
- **C5d, Autoware's maps from the same meshes.** The point cloud and the lanelet heights are
  regenerated from C5b's meshes, divided when large. Check: lanelet heights against the mesh
  within 5 mm; NDT holds on haruna_down.

C5's exit is 086's row. aib's slope matrix and haruna_down run against main's baseline on the
same host and GPU, so "unchanged" is a paired comparison. Every Isaac run is on 118's GPU0;
GPU1 stays with 094's training seeds.

#### C5b's fixture course (spec written 2026-11-23, before it is built)

A course with no OSM, DEM or photo: `courses/fixture_c5.yaml` names its centreline and section
as segments, and the builder's `centreline`, `geometry`, `record`, `maps` and `scenario` steps
run on it as on Haruna. Its record is the spec below, not a measurement; the file says so.

- **Frame.** An origin at (36.0, 140.0), alt 0, so the map frame and its projector work as
  for a real course; the yaml names it a fixture's arbitrary datum, not a place. Terrain: the road's own profile under it, flat across, 0.30 m below the
  formation at the section's foot and blending as `geometry.terrain` does; the photo is a
  plain grey image.
- **Plan and profile.** An open course, 510 m, a constant grade of -3 % (downhill, as
  haruna_down is). 2 lanes of 3.25 m, a 0.75 m shoulder, as Haruna's.

  | s (m) | plan | bank | crown, left / right | crown line | lip (right) |
  |---|---|---|---|---|---|
  | 0-150 | straight | 0 | 2.5 % / 2.5 % | centre | none |
  | 150-210 | clothoid, curvature 0 to 1/60 m | 0 to 6 %, linear | 2.5 % to 0, linear | centre | none |
  | 210-300 | arc, R 60 m, left (86 deg) | 6 % (inside, left, low) | 0 / 0 | centre | none |
  | 300-360 | clothoid, 1/60 m to 0 | 6 % to 0, linear | 0 to 2 % / 0 to 3 %, linear | 0 to +0.5 m (left), linear | none |
  | 360-510 | straight | 0 | 2.0 % / 3.0 % | +0.5 m | 0.10 m at 90 deg over s 420-480, its height ramped over 2 m at each end |

  So the course holds a symmetric crown, a superelevation runoff through a bend, a full
  bank, an offset and asymmetric crown, and one lip. C5c's lip fixtures (5, 10, 15 cm at 90,
  45, 30 deg) are their own courses or lanes, not this one.
- **Stations.** The record has a station at every centreline point (0.5 m, `centreline.STEP`),
  its values linear in s between the table's rows. Midway is the point between two stations.
- **Mesh.** `geometry.ribbon` takes the record: each row of the road ribbon at offset v is
  lifted by the record's section height at (u, v), with breaklines (rows) at the crown line,
  at the carriageway's edge and, where there is a lip, at both ends of its face, besides the
  0.5 m strips. The map's `road_detail.yaml` says the mesh carries the section, so the layer
  adds only what the mesh does not (its features and zones), not the section a second time.
  Haruna and Tsukuba, level records, give the same mesh as today (a vertex check).
- **Checks, offline (no GPU).** On the mesh's triangles, across the paved width every
  0.25 m and 2 cm each side of every breakline, at every station and every midway point:
  height within 5 mm of the record's section (`StationSection.height_uv`, the layer's own
  interpolation), and the cross slope of each half carriageway within 0.1 deg. Points on a
  lip's face (within 1 cm of it in plan) are left out of the height check. The same grid
  against the road layer's tiles for the record (C5a's 2e-3 m tile check, now on a banked
  record).
- **Checks, Isaac (GPU0).** PhysX scene queries straight down on the same grid give Isaac's
  road height: within 5 mm and 0.1 deg of the record at every station, and of the layer's
  interpolation midway. Then the course driven with haruna_down's controller and checks
  (speed limit 40 km/h): it passes, which is C5's "haruna_down passes on a course with a
  nonzero crown". On the banked arc the body's measured roll and its lateral acceleration
  along the road surface are checked against the record's, v^2/R cos(theta) - g sin(theta)
  with theta the bank, so the tilt is shown to reach PhysX's contact, not only its mesh. aib's slope matrix and haruna_down on Haruna, paired against main's on GPU0.
- **Finding (2026-11-23): the terrain stood above a lip's shoulder.** Isaac's first check had
  95 rays on the shoulder below the 10 cm lip hitting the terrain, not the road: the
  terrain's 2 m triangles, cut to the road's height at their corners, spanned the step and
  stood above the dropped shoulder between them. Under the road the terrain is now cut to
  the lowest the road comes within a cell and a half (3 m), and past it to the road's edge,
  as before; the rerun had no ray off the road. A course cut to a level road had no step
  for a triangle to span.

#### C5b's results (2026-11-23, 118, GPU0)

scensim_isaac_world b5de87b: `course/fixture.py`, `geometry.ribbon` taking the record,
`course/check.py` and `course/isaac_check.py` (the geometry), `course/ego_trace.py` (a
testbench attachment writing the ego's truth), `course/arc_drive.py` (aib's car through the
bend without Autoware) and `course/arc_check.py` (a trace against the record), and
road_detail's `section_in_base`. The
fixture builds in 3 s: 510 m, a 143.2 deg turn, R 60 m. Logs: NAS "2026-11-23 086 C5b fixture
course (118)".

| check | points | at stations | midway | limit |
|---|---|---|---|---|
| the road mesh against the record (offline) | 97968 | 0.000 mm, 0.0000 deg | 0.089 mm, 0.0000 deg | 5 mm, 0.1 deg |
| the road layer's tiles against the record (offline) | 92101 | 0.54 mm | 0.54 mm | 2 mm |
| Isaac's road by PhysX's rays against the record | 97968, none off the road | 0.003 mm, 0.0001 deg | 0.089 mm, 0.0001 deg | 5 mm, 0.1 deg |

The layer's check leaves out a tile cell and a half at the paved edge, where the record's
backslope back to the ground begins (1V:2H; a 5 cm cell rounds that kink by up to 7 mm).

The drive, against outcomes written before each run (`EXPECTED.md` in the logs):

| | speed on the arc | straight roll | arc roll | arc less straight | lateral force on the arc | if level |
|---|---|---|---|---|---|---|
| expected | | -1.43 +-0.5 deg | -3.43 +-1.0 deg | -2.0 +-1.0 deg | v w cos(theta) - g sin(theta) +-0.2 m/s^2 | v w |
| Autoware's Model 3, scensim run 2026-11-23T06-02-47_fixture_c5_down_r0, passed | 4.16 m/s | -1.48 | -3.55 | -2.07 | -0.310 against -0.290 | +0.298 |
| aib's Model 3 without Autoware, `arc_drive` at 11.1 m/s (arc40b) | 11.37 m/s | -1.53 | -2.84 | -1.31 | +1.726 against +1.623 | +2.214 |

**Finding: Autoware takes the arc at 4 m/s**, far under the course's 40 km/h: its velocity
smoother holds the lateral acceleration to 1.0 m/s^2 (`lateral_acceleration_limits` in
Autoware 1.5's velocity_smoother.param.yaml), so on Autoware a curve's speed is the
smoother's, not the map's, and a check that needs a curve's v^2/R must drive without it. So the 40 km/h case drove aib's PhysX car (the ego config's rig, as aib.steptest
builds it) with a pure pursuit and a speed hold. In both, the bank's g sin(theta) (0.59 m/s^2)
reaches PhysX's contact, not only the mesh.

#### C5c's fixtures (spec written 2026-11-23, approved by 133 the same day, before they are built)

Two parts: the lip re-entry fixtures, and the record's shoulder and run-off strips as surface
zones.

- **The lip course, `fixture_c5c`.** One straight, level course (grade 0), built by C5b's
  fixture builder: 2 x 3.25 m lanes, crown 2 % each side about the centreline, left shoulder
  0.75 m, right shoulder 2.0 m (wide enough for the right wheels with the left ones on the
  pavement). Eleven 120 m segments, each with its own right lip, the lip's height ramped over
  2 m between segments:

  | segment | lip (right) | face | the record's rule says |
  |---|---|---|---|
  | 0, control | none | | re-enters |
  | 1 | 5 cm | 90 deg | boundary (not over 5 cm, but about) |
  | 2, 3 | 5 cm | 45, 30 deg | re-enters (not over 5 cm) |
  | 4 | 10 cm | 90 deg | **held** |
  | 5 | 10 cm | 45 deg | boundary (not steeper than 45 deg, but at it) |
  | 6 | 10 cm | 30 deg | re-enters (face not steeper than 45 deg) |
  | 7 | 15 cm | 90 deg | **held** |
  | 8 | 15 cm | 45 deg | boundary |
  | 9 | 15 cm | 30 deg | re-enters |
  | 10, strips | none | | the right shoulder `gravel`, a 3 m `grass` run-off past it |

  The rule is 069's `lip` class: `lip_h` over about 5 cm with a face steeper than 45 deg; a
  lip that is not one re-enters, one that is holds a tyre on a shallow re-entry (scrubs).
  The fixture file holds each segment's expected outcome as a column, written before any
  run. So the fixture's table gains `lip_angle_right` and `shoulder_right` columns, and
  `shoulder_surface_right`, `runoff_len_right` and `runoff_surface_right` per segment.
- **The re-entry drive.** aib's Model 3 without Autoware, as C5b's `arc_drive` (the ego
  config's rig, a pure pursuit, a speed hold), at 15.6 m/s (35 mph, the speed at which Zimmer
  and Ivey found a vertical 11 cm edge unsafe). Each case starts 10 m into its segment with
  the right wheels' centres 0.5 m past the carriageway's edge and the left ones on the
  pavement, runs 40 m parallel to the edge, then follows a line at 4 deg back toward the road
  to the right lane's middle. One Isaac process drives all eleven segments (teleporting
  between them), once with aib's default `wheel_query: raycast` and once with `sweep` (C9's),
  on 118's GPU0. The teleport sets the car's velocity as well as its pose (issue 110), and each
  case logs its actual start speed and lateral offset: a case more than 0.1 m/s or 5 cm off is
  refused, not classified. Before the parallel leg each case also records whether its right
  wheels are on the shoulder (in contact with it, not hanging), one check line per case.
  At 15.6 m/s and 4 deg the lateral speed is about 1.09 m/s, so the control's right front
  wheel crosses the edge about 0.46 s after the turn-in.
- **Outcome.** The time the right front wheel's centre crosses the carriageway's edge, less
  the control's (the same drive with no lip): **re-enters** when it is 0.3 s or less,
  **held** when more, or when it never crosses within 4 s. Reported beside it, not judged:
  the peak yaw rate and lateral acceleration in the 1 s after the crossing, against the
  control's (the yaw spike), and the body's roll as the wheel climbs.
- **What the plant is expected to do.** The survey's inference (not measured): PhysX's wheel
  finds the ground with a ray or a sweep and has no sidewall, so it may climb every lip,
  re-entering where the rule says held. If Isaac re-enters at 10 or 15 cm at 90 deg, that is
  the finding 066 R8 named: a lateral edge force in R5's corner-force layer is then the fix,
  planned as its own step, not part of C5c. A rule-to-plant mismatch is a result, not a
  failed check. The three boundary cases are reported but counted neither as agreements nor
  as mismatches. C5c's check is that every case ran and is classified, and that the control
  crosses where its path says (within 0.3 s).
- **The strips as zones.** At load the surface layer turns the record's `shoulder_surface`
  and `runoff_surface` into zones: for each side, each run of stations with the same
  non-empty class becomes one polygon, from the carriageway's edge to the shoulder's end
  (shoulder), and from there `runoff_len` on (run-off); ids `record_<side>_shoulder_<n>` and
  `record_<side>_runoff_<n>`, so a scenario can name them as any zone. They lie under the
  map's own zones: a map's zone wins where they overlap. Checks: offline, a point on each
  strip reads its class and a point on the carriageway the map's; in Isaac, on segment 10
  the right wheels read `gravel` (wheels.py's `class` and `zone`) while they are on the
  shoulder, and the left ones the reference class.

**As built, where it differs from the spec above** (told to 133 with the results):

- aib's teleport puts the car at rest (`Vehicle.teleport` zeroes the body's velocity and the
  wheels' state), so a case does not start at speed. It starts at rest 5 m into its segment
  on the shoulder line, drives up to 15.6 m/s over 60 m along it, and the start check
  (speed within 0.1 m/s, lateral offset within 5 cm, the right wheels on the shoulder) is
  made where the 40 m parallel leg begins. The segments are 200 m, not 120 m, to hold that.
  The speed hold has an integral term, taken only within 1 m/s of the target: without one
  the cars started 0.09 m/s slow, and with one wound up from rest, 1.27 m/s fast (both seen in
  smoke runs, both refused or near it).
- The leg after the turn-in is 80 m (5.1 s at 15.6 m/s), over the 4 s held window.
- Both shoulders are 2.0 m: the course builder's mesh takes one shoulder width.
- The course's record is in `course/` (C3), not at `<map dir>/road_detail.yaml`, so the world
  server loads no road layer for a course and its strips reach a scenario only on a map with
  a road detail. `lip_drive` builds the surface layer as the server does
  (`SurfaceLayer.add_record_zones` over `road_layer.strip_zones`) on the map's own surface
  map.

#### C5c's results (2026-11-23, 118, GPU0)

scensim_isaac_world 086-c5c (`courses/fixture_c5c.yaml`, `course.lip_drive`,
`course.lip_check`, `road_layer.strip_zones`, `SurfaceLayer.add_record_zones`). Logs and
data: NAS "2026-11-23 086 C5c lip fixtures (118)".

- **The road.** The lip course's mesh against its record offline, and Isaac's road by
  510458 PhysX rays (32049 on a lip's face left out), 0 missing: both pass C5b's limits.
- **The starts.** All 22 cases started right: speed 15.638 to 15.641 m/s, lateral offset
  -0.010 to -0.015 m, both right wheels on the shoulder at its height.
- **The control** crossed 0.368 s (raycast) and 0.349 s (sweep) after the turn-in, against
  its line's 0.264 s (the front axle leads the base): within 0.3 s.
- **The strips.** On segment 10 the right wheels read `gravel` in `record_right_shoulder_1`
  through the parallel leg, the left wheels `asphalt` and no zone (both queries).

The lips, the right front wheel's crossing after the control's (s; held: none within 4 s),
then the peak lateral acceleration in the 1 s after it less the control's (m/s^2):

| segment | lip | face | rule | raycast | | sweep | |
|---|---|---|---|---|---|---|---|
| 1 | 5 cm | 90 | boundary | re-enters -0.025 | +1.48 | re-enters +0.023 | +0.02 |
| 2 | 5 cm | 45 | re-enters | re-enters -0.006 | +0.09 | re-enters +0.037 | +0.40 |
| 3 | 5 cm | 30 | re-enters | re-enters 0.000 | +0.78 | re-enters +0.025 | +0.59 |
| 4 | 10 cm | 90 | **held** | **re-enters** +0.017 | +1.39 | **re-enters** +0.032 | +1.95 |
| 5 | 10 cm | 45 | boundary | re-enters +0.045 | +1.41 | re-enters +0.077 | +1.36 |
| 6 | 10 cm | 30 | re-enters | re-enters +0.067 | +1.15 | re-enters +0.060 | +1.28 |
| 7 | 15 cm | 90 | **held** | held, by artefact (below) | | **re-enters** +0.057 | +4.68 |
| 8 | 15 cm | 45 | boundary | re-enters +0.077 | +2.19 | re-enters +0.103 | +3.46 |
| 9 | 15 cm | 30 | re-enters | re-enters +0.086 | +2.16 | re-enters +0.157 | +2.25 |

Raycast: 6 agree, 1 mismatch, 1 held by artefact (15 cm, 90 deg: issue 077's, below; not
counted as an agreement), 3 boundary. Sweep: 6 agree, 2 mismatches, 3 boundary. No case
showed the yaw spike: the peak yaw rate after the crossing was within 0.06 rad/s of the
control's in every case. The body's roll about the crossing grew with the lip, 1.5 deg on
the control to 5 deg at 10 cm and 7 deg at 15 cm.

- **Finding: Isaac's car climbs a vertical 10 cm lip it should be held by**, with both wheel
  queries, at 4 deg and 15.6 m/s, 0.02-0.03 s later than with no lip, and no yaw spike. The
  survey's inference holds for the sweep at 15 cm too. The lateral edge force 066 R8 named
  is its fix, as its own step, not C5c's.
- **Finding: the raycast's hold at 15 cm is not a tyre's.** Its right front wheel ran 4 cm
  outside the edge for the whole window with its ray's hit at the face's foot (v -3.2509, the
  1 mm-wide face at -3.250 to -3.251), on the shoulder: issue 077's mechanism, the ray taking
  a sharp face as the ground. So it is counted as held by artefact, not as the rule's held,
  and the sweep's re-entries are the plant's real answer: it has no sidewall to scrub with.
- **Finding: the outcome depends on the speed, and each case was classified at one.** In the
  two smoke runs raycast held at 10 cm, 90 deg with start speeds of 15.51 m/s (the case ended
  2.4 s after the turn-in, the wheel still outside) and 16.87 m/s (held for 4.5 s, the whole
  window); in the full run, at 15.64 m/s, it climbed. So no case's class above is robust: each
  is one drive at one speed.
- **Next, beside 066 R8's edge force: a speed sweep** around 15.6 m/s for the lips at 90 deg
  (both wheel queries), to find where the outcome changes. Not run in C5c.

#### C5d's maps (spec written 2026-11-23, approved by 133 the same day, before they are built)

What there is: the course builder's `maps` step (`course/maps.py`, 058 C7) samples the point
cloud from `meshes.npz`, which since C5b carries the record's section, so the cloud already
sees the crown, the bank and the lip. The lanelets do not: every bound node's `ele` is the
centreline's height, at the carriageway's edges too. On fixture_c5's 6 % bank that puts an
edge bound 0.20 m off the road, and a 2.5 % crown 0.08 m. Haruna's and Tsukuba's records are
level, so their lanelets are right today. The cloud is one PCD; Haruna's divided map (issue
072: 100 m tiles and `pointcloud_map_metadata.yaml`, which the profile loads dynamically) was
divided by hand for the dataset, not by the builder.

- **Lanelet heights from the record.** Each bound node's `ele` is the record's height at its
  (u, v): the centreline's z plus `StationSection.height_uv(u, v)`, v the bound's offset
  (the lane edges at +-half_width, the centre line at 0). A level record gives the heights of
  today exactly (a test). The builder's `record` step runs before `maps`, so the record is
  there; a course without one is refused by name, as `record.load` does.
- **The cloud divided when large.** Over `DIVIDE_POINTS` (1,000,000) points the builder writes
  `pointcloud_map.pcd/` as 100 m tiles named `<course>_<i>_<j>.pcd` with
  `pointcloud_map_metadata.yaml`, issue 072's layout, every point kept; at or under it, one
  PCD as today. fixture_c5 (1.32 M points) and Haruna (about 15 M) are divided, so both runs
  below load dynamically, the path 072 proved on Haruna.
- **Checks, offline.** Every lanelet bound node's `ele`, and the point midway between each
  two consecutive nodes of a bound (linear, as Lanelet2 reads it), within 5 mm of the road
  mesh's height there (`check.mesh_height`, the triangles' barycentric height), on fixture_c5
  (banked, crowned, offset crown) and fixture_c5c (the lips: the right bound runs along the
  lip's top). The divided cloud holds the same points as the undivided one (count and each
  point once), each tile's points inside its 100 m cell, and the metadata names every tile.
- **Checks, Autoware on Isaac** (GPU0, `--capture standard`, each map rebuilt by the branch's
  builder):
  - `fixture_c5_down` (the nonzero crown course): the scenario passes, and the nvtl judge's
    rule (058 C9): NDT's nearest voxel transformation likelihood, its 5th percentile after
    the first 10 s, at least 2.5, over at least 50 m. And the localization's horizontal
    error against the truth (`/localization/kinematic_state` against the ego_trace
    attachment's pose, matched by simulation time): its 95th percentile at most 0.2 m,
    judged; its maximum reported beside it, not judged.
  - `haruna_down` on Haruna rebuilt by the builder (lanelets unchanged, the record level;
    the cloud divided by the builder in place of by hand): the scenario passes, NVTL and the
    pose error as above. Its lap time and contacts are reported beside issue 072's run on
    the dataset's map (382.4 s, 0 contacts), not judged: they depend on Autoware's planning,
    not only on the map. The rebuilt maps go to a new directory,
    `/mnt/renegade/aeon/isaac-ex/c5d/haruna` on 118; 072's hand-divided map
    (`/mnt/renegade/aeon/isaac-ex/haruna-072/dataset/haruna`, and the NAS copy) is left as
    it is, so 072's run stays reproducible.
- **Not in C5d.** Publishing a dataset revision with the rebuilt maps (the user's call);
  driving Tsukuba (its record is level, so its lanelets do not change; a rebuild divides its
  cloud by the same rule, untested by a run here); C5's exit pairing (aib's
  slope matrix and haruna_down against main's baseline, on the same host and GPU0), which
  follows C5d.

As built: the builder's `maps` step also runs alone on a published course (`<course.yaml>
<map dir> maps`, or `record maps`), from its saved centreline, meshes and record, with no
fetch; before it, a step list without `centreline` still fetched the DEM and photo tiles
(seen once on a copy of Haruna: public GSI tiles into its `raw/`, nothing rebuilt). The pose
judge is `scenarios/projects/courses/judges/pose_error.py`, beside `nvtl.py`.

#### C5d's results (2026-11-23, 118, GPU0)

scensim_isaac_world 33c6aae (`course/maps.py`, `course/check.py`'s lanelet and cloud
checks, the maps-only step). Logs and data: NAS "2026-11-23 086 C5d maps (118)". Runs on 118
in `/mnt/renegade/aeon/isaac-ex/c5d`, a local testbench workspace there.

- **Lanelets against the mesh** (`course.check`): fixture_c5's bound nodes within 0.42 mm,
  midway 0.88 mm (C5b's maps, the centreline's height across: 195 mm on the bank);
  fixture_c5c's within 0.20 mm (the right bound along the lips' top).
- **The divided clouds**: fixture_c5 16 tiles, 1,320,500 points; fixture_c5c 48 tiles,
  2,665,716; each tile in its cell, the metadata naming every tile, the count the build's.
- **Haruna rebuilt** (`record maps` on a copy of 072's map): the lanelets identical to 072's
  but for the generator's name (`swb_isaac_world` then); the cloud 15,788,823 points in the
  same 140 tiles with the same metadata, 123 tiles point for point and 17 road tiles differing
  by under 0.1 % of their points (the road surface sampled anew; terrain and props identical).
- **Autoware on Isaac** (Model 3, the scensim profile, `--stop-stack`; the stack w10c's build,
  scensim 61ad6d58 with scensim_isaac_world b5de87b and aib 23ef5fb, as each run's `result.json`
  records; the maps are the branch builder's, made offline):

  | run | maps | scenario | NVTL p05 (>= 2.5) | pose error p95 (<= 0.2 m) | max (reported) |
  |---|---|---|---|---|---|
  | haruna_down, 2026-11-23T10-29-29 | rebuilt | passed, 384.5 s, 0 contacts | 3.12 over 1470 m | **0.183, passes** | 0.202 |
  | fixture_c5_down, 2026-11-23T10-26-37 | rebuilt | passed | 3.31 over 451 m | **1.33, fails** | 1.38 |
  | fixture_c5_down (A/B), 2026-11-23T10-37-23 | C5b's | passed | 3.31 over 451 m | **1.29, fails** | 1.31 |

  haruna_down beside 072's run on the dataset's map (382.4 s, 0 contacts), reported, not
  judged. Its pose error passes with little margin: the p95 is 0.183 m against 0.2, and the
  maximum 0.202 m.
- **Finding: on fixture_c5 NDT does not hold the car's lateral position, and the check set in
  advance fails.** Autoware held its pose at the lane's middle (1.6-1.8 m left of the
  centreline) the whole run while the car, by the truth, ran from 0.3 to 2.9 m left (0.35 m
  from the left edge on the banked arc); along the road NDT trailed the truth by up to 0.6 m
  from the bend on. The same drive on C5b's maps fails the same way, so the cause is not the
  new maps but the course: a fixture has nothing beside the road for NDT to fix a lateral
  position by (flat ground 0.3 m below, no rails, trees or buildings), and a cloud without
  lateral features matches almost anywhere across the road, so NVTL stays high (3.31) while
  the pose is wrong. NVTL alone does not show a lateral error.

**Amendment, made after the results** (133, 2026-11-23, as with issue 106): the result above
stands as a failure of the rule written before the runs; the rule is not changed. C5d's map
checks pass and land. The fixture's localization becomes its own step, C5d2.

#### C5d2: the fixture with lateral features (spec written 2026-11-23, after C5d's results, before any run)

- **The course.** fixture_c5 with guardrails and trees, through the course builder's props
  step as a real course gets them (`course/props.py`, the USD step's guardrails and trees,
  their points in `props_points.npy` and so in the cloud). The guardrails stand at the
  record's `barrier_offset`, which fixture_c5's record has none of today: the fixture's table
  gains `barrier_offset_left` and `barrier_offset_right` columns, a rail each side 0.5 m past
  the shoulder over the whole course, so NDT has a lateral feature on both sides. The trees
  are the props step's, at its spacing and band beside the road. The plan,
  section, lanes and lip are C5b's; the course is built anew into its own map directory.
- **The check, the same rule as C5d's, written before any run:** fixture_c5_down under
  Autoware on Isaac (GPU0, the maps rebuilt by the builder, `--stop-stack`): the scenario
  passes, NVTL p05 after the first 10 s at least 2.5 over at least 50 m, and the
  localization's horizontal error against the truth at most 0.2 m at its 95th percentile (the
  maximum reported, not judged).
- **And kept from C5b**, since the props change the course: the road mesh against the record
  (`course.check`) and Isaac's road (`isaac_check`) within C5b's limits, and the lanelets
  within 5 mm.
- Not started until C5d lands.

#### C5d2's results (2026-11-23, 118, GPU0)

*Note 2026-11-25 (issue 158, 133's question): C5d and C5d2 are plain-map fixtures, by design.
Their checks are Autoware's maps from the course meshes (the lanelet heights within 5 mm, the
divided cloud) and NDT's localization on a road whose crown and bank are the mesh's, PhysX's base;
none of them is about R5's contact. The course builder writes the record's road detail to
`course/road_detail.yaml`, not to the map directory the world server reads (`course/record.py`
says so), so these runs drove the mesh alone, with PhysX's wheel and aib's roll bars, and never
loaded the road layer. C5's exit claims nothing about R5's contact on them: its items are the
mesh against the record (C5b, geometric), the lip re-entries (C5c, `lip_drive` building the layer
itself on a level course), the slope matrix, and haruna_down on a crowned course, which C5d2
stands in for as a localization check. Copying a course's `course/road_detail.yaml` into its map
directory would turn the layer on, and with no `features:` the layer's default roughness (ISO
class D) with it.*

scensim_isaac_world 086-c5d2 (41a0102: the fixture's `barrier_offset_*` columns, `photo:
forest`, `courses/fixture_c5d2.yaml`). Logs and data: NAS "2026-11-23 086 C5d2 fixture with
lateral features (118)". Run on 118 in `/mnt/renegade/aeon/isaac-ex/c5d2`.

- **The course**: C5b's road with 340 guardrail segments (1020 m, both sides at 4.5 m) and
  1398 trees; the cloud 6,011,964 points in 16 tiles (C5d's 1,320,500 without them).
- **Kept from C5b**: the mesh against the record 0.000 mm at the stations; Isaac's road by
  97968 rays, 0 missing, passes; the lanelets within 0.42 mm (nodes) and 0.88 mm (midway).
- **Autoware on Isaac** (the stack w10c's build, scensim 61ad6d58, as for C5d; Model 3, the
  scensim profile, C5d's fixture scenario with the map's
  name changed: the builder's own names the drift Mustang; run 2026-11-23T12-03-03):

  | | scenario | NVTL p05 (>= 2.5) | pose error p95 (<= 0.2 m) | median | max (reported) |
  |---|---|---|---|---|---|
  | fixture_c5d2_down | passed, 127.4 s, 0 contacts | 3.08 over 451 m | **0.103, passes** | 0.054 | 0.127 |
  | C5d's fixture_c5_down, no rails or trees | passed | 3.31 over 451 m | 1.33, fails | 0.75 | 1.38 |

- **Finding: with lateral features NDT holds the pose on the crowned, banked course**, within
  the rule set before the runs and with more margin than Haruna (0.103 against 0.183 m). So
  C5d's failure was the fixture's, as its A/B said.

**Amendment, made after the results** (133, 2026-11-23): this run counts for C5's exit item
"`haruna_down` passes on a course with a nonzero crown". The item named haruna_down, but
Haruna's published record is level (GSI's 5 m DEM cannot resolve a crown or a bank, C5's
steps above), so the crowned, banked fixture with lateral features stands in for it. The
course is synthetic, not a measured road, and its guardrails stand at the centreline's height
(below). NVTL was lower with the features (3.08 against 3.31) while the pose was right: a high
  NVTL on a featureless map is no sign of a held pose.
- As built: the guardrails stand at the centreline's height (`props.guardrails`, as on every
  course), so on the 6 % bank a rail is up to about 0.27 m off the ground at 4.5 m; NDT needed
  them only beside the road. The commit's message lost "`photo: forest`" to the shell (it was
  already pushed to the branch; no force-push).

#### C5's exit pairing (2026-11-23, 118, GPU0)

A = scensim main 8965a06a, the last main before C5a's pin; B = main f98f1cd1, after C5d. Both
full builds on 118 (A on the root disk, `/var/tmp/aeon/pair-a`: `/mnt/renegade` was 99 % full),
run one after the other on GPU0. Below C5, A and B also differ in aib (401bd27 to 3cd2b7d),
sim_vehicle_ecu (ef6bfd8 to 99505b0) and sim_vehicle_spec (21bf3dc to 9ceb8cb).

- **aib's slope matrix** (`aib.steptest`, every test): it builds the car on a flat ground plane
  with gravity tilted and never loads the world server, so it cannot see C5's changes; the
  pairing's real C5 check is haruna_down. All 17 tests both have are identical, A against B
  (B adds `regen_30`).
- **haruna_down** on the published Haruna (dataset tag b12857ee, issue 072's 140 tiles), with
  Autoware's Model 3: none of C5's code acts on this map (no `road_detail.yaml` in its map
  directory, its maps the dataset's), so a difference here would come from below C5.

  **The first haruna pairing is void.** Its four runs went through one testbench workspace
  built with B's install sourced, so that workspace's `setup.bash` chained
  `/mnt/renegade/aeon/gate-c5c/install` (B) and put it over whatever the run script had sourced
  first (CLAUDE.md's overlay-order trap). Every run's `result.json` records scensim f98f1cd1,
  the two "A" runs included: they were a mix of A's and B's paths, not A. Their numbers, kept
  for the record only:

  | run, as labelled | scensim recorded | scenario | NVTL p05 | pose error p95 | max |
  |---|---|---|---|---|---|
  | B, 2026-11-23T12-23-52 | f98f1cd1 | passed, 383.5 s, 0 contacts | 3.12 | 0.178 m | 0.2025 m |
  | "A", 2026-11-23T12-31-00 | f98f1cd1 (mixed) | passed, 385.5 s, 0 contacts | 3.12 | 0.115 m | 0.155 m |
  | B2, 2026-11-23T12-39-00 | f98f1cd1 | passed, 406.6 s, 0 contacts | 3.12 | 0.183 m | 0.2024 m |
  | "A2", 2026-11-23T12-46-32 | f98f1cd1 (mixed) | passed, 383.5 s, 0 contacts | 3.12 | 0.114 m | 0.151 m |

  The "real shift" first read from them, and issue 116 opened on it (its bisection, run through
  the same workspace, was on B's code throughout and was stopped), rest on a mixed overlay.
  Issue 116 waits on the clean pairing.

  **The clean pairing (written before its runs, 133):** one testbench workspace per side,
  built against that side's install only; `haruna.sh` refuses a run unless the live world
  server's and bridge's paths (`/proc/<pid>/exe` and command line) are under that side's
  install and the run's `result.json` names that side's scensim commit. Three runs per side,
  alternating. A real shift: the mean of B's three p95s at least 0.05 m above A's, and every B
  run above every A run; otherwise run-to-run spread. If no shift, issue 116 closes as "not
  reproduced; the premise came from a mixed overlay".
- **The clean pairing's result: run-to-run spread, no shift.** Every run passed `haruna.sh`'s
  check (the live bridge and world server under its own side's install, `result.json` naming
  its commit) and every scenario passed (0 contacts, NVTL p05 3.12):

  | run | scensim | pose error p95 | max | simulated |
  |---|---|---|---|---|
  | cB1, 2026-11-23T13-27-25 | f98f1cd1 | 0.181 m | 0.203 m | 388.5 s |
  | cA1, 2026-11-23T13-34-42 | 8965a06a | 0.182 m | 0.202 m | 386.5 s |
  | cB2, 2026-11-23T13-41-58 | f98f1cd1 | 0.126 m | 0.155 m | 387.5 s |
  | cA2, 2026-11-23T13-49-14 | 8965a06a | 0.184 m | 0.203 m | 394.5 s |
  | cB3, 2026-11-23T13-56-37 | f98f1cd1 | 0.180 m | 0.201 m | 385.5 s |
  | cA3, 2026-11-23T14-03-53 | 8965a06a | 0.185 m | 0.201 m | 391.5 s |

  B's mean p95 0.162 m against A's 0.184 m: B is not above A, so by the rule above there is
  no shift. The runs fall in two groups, about 0.18 m and about 0.12 m, on either side; the
  void pairing's mixed "A" runs were two of the lower. Issue 116 is closed: not reproduced, its
  premise came from a mixed overlay.
- **C5's exit, by the pairing:** aib's slope matrix unchanged (17 tests identical), and
  haruna_down unchanged by C5 (it passes on both sides alike). Haruna's pose error has little
  margin to the 0.2 m rule on both: four of the six clean runs had a maximum over 0.2 m (not
  judged), and most p95s are about 0.18 m. **Open observation, not an issue yet:** Haruna's
  pose error p95 is bimodal, about 0.12 m or about 0.18 m from run to run on either main, and 4
  of the 6 clean runs' maxima were over 0.2 m; its margin to the 0.2 m rule is thin.

### C6's steps (spec written 2026-11-23, before any run; for 133's approval)

C6 is the rest of 066 (R1's checks, R4 finished, R6, R7), now on the road record: a course the
builder makes, its section and hazards in `course/section.npz`, its road layer reading it, its
Autoware maps from C5d's builder. Every Isaac run on 118's GPU0 (GPU1 is 094's); every
A/B comparison in one testbench workspace per side, each run refused unless its live processes
and `result.json` name that side (C5's lesson). Four steps, each with its own spec, written
into its section before its runs, and its rule set before them:

- **C6a. The fixtures on a record course, and R1's checks.** Failed 2026-11-23 (below);
  C6a2 tests the causes. R0's nine lanes (5, 10, 15 cm
  cleats, the 8 cm pothole, 30 m of washboard, the kicker, the 20 cm boulder, the loose 10 kg
  rock) as a fixture course the builder makes (C5b's `fixture:` path), the lanes the road
  layer's features on its record, driven by `road_fixtures` through the world server's road
  layer (R5's contact). Check, 066's first acceptance item less wheel hop: the cleat force
  rising ahead of the hub, the pothole's unload then far-edge peak within 0.5 s, the landing
  spread over 10-30 ms, each fixture's peak load and body rise within 30 % of R0's 4 kHz
  reference. R1's cost line: PhysX's query and our contact with 1, 2 and 4 vehicles, frame
  p50 and p95.
- **C6b. Rocks on the record's road (R4 finished).** Rocks placed from the record (R4's
  size distribution along the edges, in the record's `runoff` and `ditch` strips, none on the
  carriageway unless the course asks) on Haruna rebuilt and on a fixture. Check: a 15 cm rock
  at 40 km/h lifts the wheel and pitches the body with no rigid-limit impulse; a boulder over
  the clearance strikes the skid plate; rocks under wheels move by the reaction force; R4's
  budget on an idle GPU0 (one ego frame p50 at most 5 ms over the same course without rocks,
  p95 under 45 ms; two egos keep real time at p50).
- **C6c. Wheel hop (R6).** A virtual unsprung mass per corner on a tire spring at the vehicle
  substep rate, between R5's effective road and the body. Check: a 10-15 Hz peak in the chassis
  and wheel-load spectra on C6a's washboard; grip loss on washboard rising with speed; 055's
  manoeuvre suite and aib's slope matrix unchanged on smooth road (paired, A/B as above).
  *Amended 2026-11-25, before any C6c run*: the unsprung mass is in since R5, and C6a's gaps
  are R2's damper and R5's cams against R0's simpler car (C6c's spec, below); C6c becomes
  the check of the hop, and grip loss a model choice.
- **C6d. Sensors and Autoware on the rough record road (R7).** Autoware on C6b's Haruna with
  rocks, its lanelets and cloud from C5d's builder (the lanelet map R4 lacked): motion BVH on,
  the lidar following the chassis, `scan_ground_filter` over the washboard and ruts. Check,
  paired (133, 2026-11-23: Haruna's pose error p95 already scatters between about 0.12 and
  0.18 m with maxima over 0.2 m on smooth road, so an absolute 0.2 m could fail for reasons
  that are not the rocks): three runs with rocks against three without, the same build, a
  testbench workspace per side. The rocks fail if their mean pose error p95 rises by 0.05 m or
  more, or if any run fails its scenario or NVTL p05 2.5. The absolute values are reported
  beside it, with false stops per km and the rock and pothole detection range.
  **Result (2026-11-24): the rocks pass** (+0.0003 m), on a test with little leverage: the
  rough road without rocks equals the smooth one, so the roughness never reached localization
  (C6d's result, below; issue 152 beside it).
- **C6e. R7's remainder** (planned 2026-11-25, for 133's review): R3's 5 mm lidar check,
  motion BVH's cost (issue 138), the ground filter and detection on the fixtures, and a
  proposal for NDT at speed (C6e's spec, below).

C6's exit is 066's acceptance as these four steps hold it, plus aib's slope matrix and
haruna_down unchanged on smooth road, paired as C5's were. C6a's own spec (the fixture course's
table, the reference's numbers per lane, the runs) is written next, before its first run.

#### C6a's fixtures (spec written 2026-11-23, before any run; for 133's approval)

- **The course, `fixture_c6a`.** One straight, level fixture course (C5b's builder): 2 x
  3.25 m lanes, 0.75 m shoulders, a 2 % crown, the record's section in the base road as in
  C5b, and R0's fixtures as the road layer's features on the record's corridor, written into
  the course's `road_detail.yaml`:

  | s (m) | fixture | R0's lane | under |
  |---|---|---|---|
  | 100 | cleat 5 cm high, 0.2 m long, vertical edges | `cleat_05` | both tracks |
  | 200 | cleat 10 cm | `cleat_10` | both tracks |
  | 300 | cleat 15 cm | `cleat_15` | both tracks |
  | 400 | pothole 8 cm deep, 0.5 m long, 0.8 m wide, vertical edges | `pothole` | the left track |
  | 500-530 | washboard 2 cm peak to peak, 0.7 m pitch, no skew | `washboard` | both tracks |

  The road layer has no box-edged cleat (its water bars are cos^2 ridges) and places
  potholes at random: C6a adds `cleats` (u, height, length) and fixed potholes (u, depth,
  length, width, lateral centre) as road-detail features. R0's kicker (base geometry over
  5 m, which a one-grade fixture cannot hold), boulder and loose rock (rocks: C6b) are not in
  C6a.
- **The drive, `course.fixture_drive`.** aib's Model 3 with no Autoware, as `lip_drive` drives
  (the rig, a straight-line pursuit, a speed hold), the road layer built as the world server
  builds it (`road_layer.load` on the course's `road_detail.yaml`, `RoadLayer.before_substep`:
  R5's contact), on GPU0. Per PhysX step: each wheel's load from our contact, the body's
  height, pitch and vertical acceleration. Cases: cleat_05, cleat_10, cleat_15, pothole and
  washboard at 10 m/s; cleat_10 and washboard at 20 m/s; cleat_10 at 20 m/s from five start
  offsets 0.07 m apart (R0's question 1). A case starts at rest 60 m before its fixture and is
  checked at speed 10 m before it (C5c's start check: within 0.1 m/s and 5 cm).
- **The reference**, R0's quarter car at 4 kHz (`fixture_course.reference`, the rig's sprung
  413.6 kg, 41.8 kN/m, 3.74 kN s/m, travel 0.20 m, sag 0.097 m, a 0.37 m tire), computed before
  the runs; the front-left wheel:

  | case | peak load | body rise | first rise from the face | airborne | load min-max |
  |---|---|---|---|---|---|
  | cleat_05, 10 m/s | 13.3 kN | 2.6 cm | -0.18 m | 0.04 s | |
  | cleat_10, 10 m/s | 20.2 kN | 7.8 cm | -0.24 m | 0.12 s | |
  | cleat_10, 20 m/s | 24.0 kN | 5.1 cm | -0.24 m | 0.09 s | |
  | cleat_15, 10 m/s | 26.6 kN | 20.2 cm | -0.28 m | 0.30 s | |
  | pothole, 10 m/s | 10.1 kN | 0.2 cm | +0.38 m | 0.02 s | |
  | washboard, 10 m/s | | | | | 1.16-7.36 kN |
  | washboard, 20 m/s | | | | | 1.43-8.24 kN |

- **The check** (066's first acceptance item, less wheel hop, which is C6c's):
  - each cleat's peak load and body rise within 30 % of the reference's, and its load rising
    ahead of the hub (the first rise at a negative distance from the cleat's face);
  - the pothole: the left front wheel unloads (under 30 % of static) over the hole, then its
    far-edge peak within 0.5 s, the peak within 30 % of the reference's;
  - each landing after a wheel leaves the ground (load 0) spread over 10-30 ms (from the first
    load back to the landing's peak);
  - washboard: the load's minimum and maximum each within 30 % of the reference's;
  - cleat_10 at 20 m/s: no start offset misses the cleat (a peak at least twice static) or
    throws the car (body rise over three times the reference's, or pitch over 20 deg).
  - Reported, not judged (judged in C6b's budget): R1's cost line, frame p50 and p95 with 1, 2
    and 4 vehicles driving the course, PhysX's query and our contact.
- Not in C6a: the corner's wheel hop (C6c), and any A/B: C6a measures one build against the
  reference.
- **133's additions (approved with the spec, before any run):**
  - *Both wheel queries*, every case run with `wheel_query: raycast` and with `sweep`, as in
    C5c, a prediction beside each written now. 133's reading: a raycast wheel has no
    footprint, so it cannot feel a cleat ahead of the hub, and "load rising ahead of the hub"
    should fail under raycast. 118's prediction differs: on a course with a road layer,
    PhysX's query sees only the smooth base road (`road_layer`: the base under a tire's patch is
    a plane), and the cleat's load is our contact's (R5's tandem cam, a footprint over the
    effective road) whichever query PhysX runs, so both queries should pass alike and differ
    by little. Whichever holds is the result; a mismatch with a prediction is not a failed run.
  - *The rate*: PhysX steps at 60 Hz, three a 50 ms frame (`physics_dt` 1/60 s), the vehicle
    integrating 8 substeps a step (480 Hz, aib's `physx_substeps`); our contact runs once a
    PhysX step and its force holds for the step. The tyre load is logged at that rate, every
    PhysX step, the finest our contact has; PhysX's internal substeps are not reachable from
    Python. At 20 m/s a 0.2 m cleat lasts 10 ms, under one 16.7 ms step: each peak is reported
    with its sample count (the steps whose load is over twice static), and if a peak misses,
    the 60 Hz rate is named as a likely cause (R5's cam spreads the load over the footprint,
    which is what should carry it).
  - *The plant*: each run names the aib it used (its commit, from the workspace's
    `src/autoware_isaac_bridge`), since issue 108's grip fix lands meanwhile; loads hardly
    depend on friction.

#### C6a's result: failed (2026-11-23, 118)

Run as specified (siw `086-c6a`: 72082f5, 6596f9a, 02ced99; aib 23ef5fb, before issue 108's
grip fix; GPU0 shared with another job; logs on the NAS, "2026-11-23 086 C6a fixtures on a
record course (118)"). Two departures from the spec: the 20 m/s cases start 95 m before
their fixture, since 60 m cannot reach 20 m/s at the speed hold's 3 m/s^2 before the start
check; and the first raycast run refused two cases at that check (10.10 m/s, the hold
overshooting), so the hold was fixed (a ramped target) and both queries run again, every
start then within it. The check itself is as specified. Front-left wheel, reference, then
raycast / sweep:

| case | peak load (kN) | body rise (cm) | first rise (m) | samples over 2x static |
|---|---|---|---|---|
| cleat_05, 10 m/s | 13.3: 11.2 / 10.3 | 2.6: **1.2 / 1.2** | -0.18: -0.30 / -0.26 | 1 / 1 |
| cleat_10, 10 m/s | 20.2: 16.2 / 16.9 | 7.8: **5.3 / 4.9** | -0.24: -0.34 / -0.39 | 2 / 1 |
| cleat_10, 20 m/s | 24.0: 26.3 / 27.2 | 5.1: 5.6 / 6.0 | -0.24: -0.35 / -0.55 | 1 / 1 |
| cleat_15, 10 m/s | 26.6: 32.1 / 32.0 | 20.2: 21.6 / 20.3 | -0.28: -0.45 / -0.43 | 3 / 3 |

- The pothole: the wheel unloads to 0, the far-edge peak 10.3 / 10.3 kN (10.1) 33 ms later.
- Washboard at 10 m/s: 1.18-7.90 / 1.14-7.83 kN (1.16-7.36). At 20 m/s: **2.64** / **2.72**
  to 6.23 / 6.21 kN (1.43-8.24): the minimum fails.
- cleat_10 at 20 m/s from five offsets: peaks 23.6-28.0 / 17.2-28.1 kN, each in one or two
  samples; no miss, no throw.
- Landings: 36 / 33, spreads 15-38 / 15-42 ms, **six outside 10-30 ms** under each query,
  nearly all at 31-35 ms.
- The cost line (reported): frame p50/p95 7.3/10.3, 13.6/153.9 (a stall), 22.3/29.2 ms with
  1, 2, 4 cars under raycast; 7.4/9.6, 12.8/17.2, 21.9/27.3 ms under sweep; our contact
  1.4-2.4, 2.8-4.8 (raycast's two: 3.2/38.5), 5.4-8.0 ms.

**C6a failed**, judged without the rig's skid plate (C6b found the drives had none; its
first run repeats the cleats with it): body rise on the 5 and 10 cm cleats at 10 m/s, washboard's minimum at
20 m/s, and the landing spread. The rule is not amended after the result. Both queries put
the load ahead of the hub on every cleat and differ little: 118's prediction held, and 133's
(a raycast wheel cannot feel a cleat ahead of its hub) did not, since the cleat's load is our
contact's footprint whichever query PhysX runs. The causes are hypotheses, which C6a2 tests:
the 60 Hz rate (a load logged as each step's mean averages out washboard's 28.6 Hz troughs at
20 m/s, a 10 ms cleat falls into one or two steps, and a landing's spread is read to a step,
16.7 ms), and PhysX's corner lacking the reference's 42 kg unsprung mass (the body rise).

#### C6a2: testing C6a's causes (spec written 2026-11-23, before any run; for 133's approval)

- **The plant and the code**: aib after issue 108 (ff5e72b, the corrected grip), siw `086-c6a`
  rebased onto cb4d749 as `086-c6a2`; each run names both.
- **The rate**: C6a's 12 cases under both wheel queries at a physics rate of 60, 120 and
  240 Hz (`physics_dt` 1/60, 1/120, 1/240 s; 3, 6, 12 steps a 50 ms frame). aib's
  `physx_substeps` goes 8, 4, 2 so the vehicle's own integration stays at 480 Hz: only our
  contact's rate (once a PhysX step, its force held for the step) and the logging change.
  The tyre load is logged at every PhysX step, the finest our contact has.
- **The hypotheses, each judged on its own** (C6a's 30 % rule unchanged, its checks
  reported at each rate, C6a's verdict unchanged):
  - *H1, washboard's minimum is the rate*: washboard at 20 m/s's minimum falls with rate and
    is within 30 % of the reference's (at most 1.86 kN) at 240 Hz.
  - *H2, the offsets' spread is the rate*: cleat_10 at 20 m/s's five peaks, their range over
    their mean, at 240 Hz under half of 60 Hz's.
  - *H3, the landings are read to a step*: the landings at 31-35 ms, as a share of all, at
    240 Hz under half of 60 Hz's.
  - *H4, the body rise is the missing unsprung mass*: cleat_05's and cleat_10's at 10 m/s stay
    more than 30 % under the reference's at every rate, moving by less than 20 % of their
    60 Hz value between 60 and 240 Hz. If it holds, the shortfall goes to C6c; if the body
    rise reaches the band with rate, the cause was the rate.
  - 118's prediction: H1, H2, H3 and H4 hold.
- **The cost line again**: `fixture_cost` with 1, 2 and 4 cars under both queries at 60 Hz,
  on GPU0 with nothing else on it if the other session's job allows (`nvidia-smi` before each
  run, in the log), else as it is and said so; and 1 car at 120 and 240 Hz. Reported, not
  judged.
- **Approved by 133** (2026-11-23, as written): holding the vehicle's own integration at
  480 Hz while only our contact's and the logging's rate moves isolates the hypothesis. H1 to
  H4 are each judged alone; C6a's verdict stays failed.

#### C6a2's result (2026-11-23, 118)

siw `086-c6a2` (38ada7b), aib ff5e72b; GPU0 with nothing else on it in any run; every start
within the check; logs on the NAS, "2026-11-23 086 C6a2 rate test (118)". Raycast / sweep:

| | 60 Hz | 120 Hz | 240 Hz |
|---|---|---|---|
| washboard 20 m/s, min (kN; ref 1.43) | 2.62 / 2.66 | 1.97 / 1.95 | 1.77 / 1.76 |
| cleat_10 20 m/s, offsets' range / mean | 0.28 / 0.41 | 0.30 / 0.10 | 0.18 / 0.18 |
| landings at 31-35 ms, share | 0.18 / 0.13 | 0.05 / 0.08 | 0.03 / 0.00 |
| landings outside 10-30 ms | 7 / 6 | 2 / 3 | 1 / 1 |
| cleat_05 10 m/s, body rise (cm; ref 2.6) | 1.13 / 1.13 | 1.21 / 1.22 | 1.25 / 1.25 |
| cleat_10 10 m/s, body rise (cm; ref 7.8) | 5.28 / 5.37 | 5.48 / 5.43 | 5.73 / 5.68 |
| cleat_10 20 m/s, peak (kN; ref 24.0) | 17.1 / 27.7 | 28.9 / 39.5 | 48.9 / 43.6 |
| cleat_15 10 m/s, peak (kN; ref 26.6) | 28.5 / 30.7 | 31.3 / 40.6 | 52.7 / 49.7 |
| washboard 10 m/s, min (kN; ref 1.16) | 1.12 / 1.14 | 0.82 / 0.76 | 0.72 / 0.69 |

- **H1 holds** under both queries: washboard's minimum at 20 m/s falls with rate and is in
  the band at 240 Hz.
- **H2 holds under sweep and fails under raycast**: sweep's spread at 240 Hz is 0.45 of its
  60 Hz value, raycast's 0.62.
- **H3 holds** under both: the 31-35 ms cluster goes, and one landing a query stays outside
  10-30 ms at 240 Hz.
- **H4 fails** under both, by its own rule: cleat_10's body rise moves 6-9 % and reaches the
  band's edge (5.46 cm) at 120 Hz under raycast and at 240 Hz under both. cleat_05's stays half the
  reference at every rate, moving 11 %. The rate does not explain the shortfall, which
  stays near 30 % on cleat_10 and 50 % on cleat_05; the wheel mass is still the likely cause
  and C6c's to test, but H4 as written did not hold.
- **New, not predicted:** as the rate rises the peaks grow past the reference: cleat_10 at
  20 m/s and cleat_15 reach about twice it at 240 Hz, and washboard's minimum at 10 m/s falls
  under its band. At 60 Hz a step's mean hid this, so C6a's peak passes owed something to the
  averaging. Two readings, neither tested: our contact is harsher than the 4 kHz quarter car
  on a sharp edge, or its force held for a shorter step couples more stiffly with PhysX's
  corner. C6c (a wheel mass between them) is where it is tested.
- The cost line (reported; frame p50/p95 ms, our contact p50/p95 ms): at 60 Hz, raycast 1, 2,
  4 cars 9.1/14.6 (1.9/3.1), 19.6/28.8 (4.7/7.1), 34.1/45.6 (8.7/12.9); sweep 7.8/13.6
  (1.5/3.0), 13.1/17.8 (2.8/5.3), 22.3/27.7 (5.5/7.2). C6a's 2-car raycast stall did not
  recur, but raycast ran slower than sweep and than C6a's raycast with the same code, right
  after the docs gate's build ended, so its raycast-sweep gap is not a result. One car at 120
  and 240 Hz: 13.8/16.5 and 26.6/32.1 (raycast), 13.4/16.4 and 27.5/33.0 (sweep); our contact
  2.8/3.5 and 5.5/6.6: the frame's cost about doubles with each doubling of the rate.

#### C6a3: the peaks' growth with rate (spec written 2026-11-23, before any run; for 133's approval)

C6a2 found the sharp-edge peaks growing past the reference with rate. C6b's rock checks rest on
the same contact, so this comes before C6b (133); C6c keeps the unsprung mass.

- **The cases**: cleat_10 at 20 m/s, cleat_15 at 10 m/s and washboard at 10 m/s, under both
  wheel queries, at 480 Hz (24 PhysX steps a frame, aib's substeps 1: the vehicle's own
  integration still 480 Hz), beside C6a2's 60, 120 and 240 Hz runs of the same code and
  plant (siw `086-c6a2`, aib ff5e72b), which are not run again.
- **The measure, an impulse, not a peak.** For a cleat, the excess impulse J = the integral
  over time of max(load - static, 0), with the front-left hub from 1 m before the face to 1 m
  past the cleat's end (the landing excluded); static as `fixture_check` takes it. Our
  contact's logged load is its mean over the step, so J is its force's integral at any
  rate. For washboard, D = the mean of |load - static| with the hub on the washboard. The
  reference's, from R0's quarter car at 4 kHz (sampled at 500 Hz) with C6a's constants:
  J 376.8 N s (cleat_10, 20 m/s) and 733.0 N s (cleat_15, 10 m/s); D 1858 N (washboard,
  10 m/s). Its peaks reproduce C6a's table (24.0, 26.6 kN; washboard's minimum 1.16 kN).
- **The verdict**, per case and query, from the 240 and 480 Hz runs:
  - *a sampling artefact*: J (or D) at 480 Hz within 30 % of the reference's, and within
    10 % of its 240 Hz value, while the peak (or, for washboard, the minimum's distance from
    static) has grown by at least 30 % from 60 Hz;
  - *too stiff*: J (or D) at 480 Hz more than 30 % over the reference's, or still rising by
    more than 10 % from 240 to 480 Hz;
  - otherwise *unsettled*, reported as it is.
  C6a's rule and its verdict are unchanged.
- **118's prediction**: a sampling artefact in all six (three cases, two queries). The per-step
  mean already integrates our contact's force over the step, and R5's cam spreads it over
  the footprint, so a finer step should resolve the same impulse into a narrower, higher
  peak.
- If the verdict is a sampling artefact, which physics rate scensim defaults to is a
  separate decision (the frame's cost doubles with each doubling), not part of C6a3.
- **Approved by 133** (2026-11-23, as written).

#### C6a3's result (2026-11-23, 118)

siw 38ada7b, aib ff5e72b; GPU0 with nothing else on it; every start within the check; 60-240 Hz
from C6a2's runs; logs on the NAS, "2026-11-23 086 C6a3 impulse (118)". J in N s, D in N,
peak (washboard: the minimum's distance from static) in kN; raycast, then sweep:

| | ref | 60 Hz | 120 Hz | 240 Hz | 480 Hz | verdict |
|---|---|---|---|---|---|---|
| cleat_10 20 m/s, J | 376.8 | 391 / 404 | 395 / 399 | 403 / 404 | 402 / 404 | artefact / artefact |
| peak | 24.0 | 17.1 / 27.7 | 28.9 / 39.5 | 48.9 / 43.6 | 53.6 / 55.0 | |
| cleat_15 10 m/s, J | 733.0 | 796 / 815 | 805 / 815 | 839 / 853 | 882 / 887 | artefact / artefact |
| peak | 26.6 | 28.5 / 30.7 | 31.3 / 40.6 | 52.7 / 49.7 | 58.2 / 58.0 | |
| washboard 10 m/s, D | 1858 | 1976 / 1974 | 2152 / 2157 | 2206 / 2208 | 2223 / 2225 | unsettled / unsettled |
| swing | 3.31 | 3.38 / 3.35 | 3.68 / 3.74 | 3.78 / 3.81 | 3.87 / 3.86 | |

- **The cleats: a sampling artefact**, as predicted. The impulse stays put while the peak
  triples (cleat_10 at 20 m/s: J within 4 % from 60 to 480 Hz, 7 % over the reference; the
  peak 17 to 55 kN). cleat_15's J creeps up 5 % from 240 to 480 Hz, inside the rule's 10 %, and
  ends 20 % over the reference. So C6a's peak rule, judged on a step's mean at any one rate,
  measures the rate as much as the contact; the impulse is the rate-free measure. The 480 Hz
  peak, still growing, says the contact's force is narrower than the reference's. cleat_15 is
  an artefact at the rule's edge, not a clean one: its J ends 20 % over the reference and
  still rose 5 % from 240 to 480 Hz (133).
- **Washboard: unsettled** by the rule, not as predicted. D converges (0.8 % from 240 to
  480 Hz) and ends 20 % over the reference, but the swing grew 14 % from 60 Hz, under the
  rule's 30 %: there was little peak growth for an artefact to explain. Read plainly, the
  contact swings about 20 % harder than the quarter car on washboard at every rate, within
  C6a's band. 118's prediction (an artefact) missed here. That steady excess is a contact
  finding and goes to C6c beside the wheel mass (133).
- Neither is *too stiff* by the rule (no impulse more than 30 % over the reference, none
  still rising 10 %). C6b's rock checks may rest on this contact, judged by impulse or at a
  rate stated with the check; which rate scensim defaults to is a separate decision.

#### C6b's rocks (spec written 2026-11-23, before any run; for 133's approval)

R4's rocks on a record course: placed from the record's strips, R4's four fixtures driven as
C6a drives, and the budget on Haruna. Checks by impulse against a reference wherever one
exists (C6a3); a check on a peak names its physics rate; budget lines at 60 Hz, today's
default, which is what users run (133).

- **The code** (siw, a branch off main 38ada7b, with its unit tests):
  - *Placement from the record.* R4's zones are the parametric section's (carriageway,
    shoulder, ditch). On a corridor with stations a rock's zone is the record's strip at its
    station: carriageway, shoulder, runoff (`runoff_len`), ditch (foreslope, bottom and
    backslope to the section's extent); `rocks.Zones` gains a `runoff` cover. The
    carriageway's cover is 0 unless the course gives one.
  - *Fixed rocks* for a fixture: `rocks: {at: [[u, v, height, embed, loose], ...]}` (height
    above the surface m, the share of the rock below it, loose or static), each a seeded R4
    hull of Zingg's axes, the hull's long axis along the road.
  - *`fixture_drive`* drives C6a's way with the rig's skid plate (`ground_clearance`, 0.138 m,
    as the world server's ego has it) and logs per PhysX step, beside C6a's columns,
    PhysX's jounce per wheel and each fixed rock's pose.
- **C6a's drives had no skid plate** (found writing this spec): `fixture_drive` made the
  vehicle without the rig's `ground_clearance`, and the world server's ego has one at
  0.138 m. cleat_15 stands 15 cm across the whole carriageway, over that clearance, and a
  compressed suspension lowers the plate further, so in the world server the plate may strike
  cleats C6a judged without it. C6b's first run repeats C6a's cleat_10 and cleat_15 cases at
  60 Hz with the plate and reports whether it strikes and how J and the body rise change;
  C6a's verdicts stand as measured.
- **The fixture course, `fixture_c6b`**: C6a's straight road, level, with a record section
  whose shoulder, runoff (1 m) and ditch are real strips, and R4's fixtures (`spikes/
  rock_fixtures.py`) on the left lane:

  | s (m) | fixture | rock | speed |
  |---|---|---|---|
  | 100 | embedded_15 | static, 15 cm proud, 30 cm long, under the left wheels | 40 km/h |
  | 200 | loose_15 | loose, the same size (about 11 kg) | 40 km/h |
  | 300 | loose_8 | loose, 8 cm, under the left tyres' outer edge | 40 km/h |
  | 400 | boulder_35 | static, 35 cm, between the wheel tracks | 10 km/h |

  Elsewhere, rocks placed from the record at R4's assumed cover (shoulder 1 %, runoff 1 %,
  ditch 3 %, carriageway 0). Both wheel queries, as in C6a.
- **The checks on the fixture:**
  - *embedded_15*: the front-left wheel's excess impulse J (C6a3's measure, the hub from 1 m
    before the rock to 1 m past it) within 30 % of R0's quarter car at 4 kHz over the rock's
    top along the left track (the hull's own profile, the tyre's envelope); the wheel rises
    at least 5 cm and the body pitches at least 0.3 deg (each against its 10 m before); no
    step at PhysX's rigid limit (any wheel's jounce within 1 mm of its travel), any wheel.
    The 60 Hz peak is reported beside R4's 57.5 kN, not judged.
  - *loose_15, loose_8*: the rock moves (at least 5 cm) and is not lost (its centre stays
    within 20 m and above the ground less 0.1 m); its largest speed at most the car's (R4's
    bound: no faster than the surface pushing it); no step at the rigid limit.
  - *boulder_35*: the skid plate strikes and the car high-centres: its speed under 0.5 m/s
    within 3 s of the front axle reaching the boulder, the front axle past the boulder's
    leading edge; no step at the rigid limit. The 60 Hz deceleration peak is reported.
  - *placement*: no placed rock on the carriageway; each strip's placed cover (rocks' plan
    area over the strip's area, over the course) within a factor of 2 of its k.
- **The budget on Haruna** (C5's course rebuilt with rocks from its record at the same cover,
  GPU0 with nothing else on it; `nvidia-smi` before each run in the log; 60 Hz):
  - one ego, haruna_down under Autoware as C5 ran it, three runs with rocks and three
    without, interleaved, judged on the medians (Haruna's pose error is bimodal, C5): the
    world server's median frame p50 with rocks at most 5 ms over without, and the median p95
    under 45 ms;
  - two cars without Autoware or sensors (`fixture_cost`'s drive), a simplification accepted
    by 133, on the rebuilt course: frame p50 at most 50 ms (real time). Reported beside it: the
    same with one car, and our contact. The budget with two Autoware egos is open (below).
- **118's predictions:** every fixture check holds under both queries (R4's slice saw the
  same behaviours on a flat base); the placement check holds; the one-ego budget holds (the
  rocks are off the carriageway and few wake), the p95 bound on an idle GPU too; two cars keep
  real time.
- **Approved by 133** (2026-11-23, with the plate's repeat first, 3 + 3 Haruna runs judged on
  medians, and the two cars named as a simplification).

#### C6b's run (a): the cleats with the plate, no rocks (2026-11-23, 118)

Writing the plate in, two faults turned up (issues 119 and 120, 133's numbers): the detail
collides with the chassis and the plate only when the corridor has rocks, and on a
`section_in_base` corridor its tiles, render mesh and rock rests leave out the section, 2-7 cm
above the true road. So the plate's repeat became two runs (133): (a) fixture_c6a as built, no
rocks, no tiles; (b) with the record's rock cover, after both fixes.

Run (a) (siw 3ac4e4c, aib ff5e72b, 60 Hz, GPU0 with nothing else on it; NAS "2026-11-23 086
C6b run a skid plate (118)"), raycast / sweep, against C6a2's 60 Hz runs without a plate:

| case | plate's lowest clearance (mm; 137 before) | largest deceleration (m/s^2) | J change | body rise change (cm) |
|---|---|---|---|---|
| cleat_10, 10 m/s | 38 / 39 | 8.1 / 8.3 | -3.9 % / 0.0 % | -0.34 / -0.01 |
| cleat_10, 20 m/s | 54 / 44 | 10.8 / 10.4 | 0.0 % / -1.9 % | 0.00 / -0.36 |
| cleat_15, 10 m/s | **-5 / +0.5** | 19.7 / 23.9 | 0.0 % / +8.2 % | -0.03 / +1.64 |

- The plate meets nothing but the base road here, as issue 119 says: over cleat_15 its bottom
  goes 5 mm into the cleat (raycast) and 0.5 mm over it (sweep), and passes. With a collider it
  would strike. cleat_10 leaves it 38-54 mm.
- J and body rise are as without the plate (C6a2's run of the same code but the plate), but
  sweep's cleat_15 (+8 %, +1.6 cm), within the spread its runs show (C6a's sweep: 20.3 cm).
- The deceleration is the wheels' impact, with no plate contact in this run; it is the
  baseline (b) is set against. No step at PhysX's rigid limit.

#### C6b: issues 119 and 120 fixed, the replay, the cost and run (b) (2026-11-23, 118)

siw `086-c6b` 3381a36 (5940bc2 the fixes), aib ff5e72b, fixture_c6a, 60 Hz, GPU0; NAS
"2026-11-23 086 C6b issues 119 120 fix runs (118)".

- **The replay** of run (a) with the detail's colliders built, no rocks, raycast / sweep
  against run (a): cleat_10 at 10 m/s J -0.0 % / -5.0 %, at 20 m/s -2.8 % / -0.1 %; body rise
  within 0.3 cm. Two runs of the same code differ by up to 8 % (C6a2 against run (a)), and the
  runs are not bit-identical between processes (loads part in the run-up, before any
  fixture), so the spread is known from two or three runs a case. PhysX's jounce over the
  cleats matches run (a) under both queries: no sign of the wheels' query meeting the tiles
  (the road counted twice would compress it at the cleat). cleat_15: the plate now stops at
  +1.3 mm (raycast; -5 mm before, through the cleat) and +1.9 mm (sweep), J -11.0 % / -1.1 %,
  body rise -2.5 / -0.2 cm, the deceleration peak 16.3 / 21.5 m/s^2 (19.7 / 23.9 before): the
  plate strikes and takes load off the wheel.
- **Issue 119's cost** (medians of three a side, interleaved; frame ms):

  | query, cars | p50 with / without the colliders | p95 with / without |
  |---|---|---|
  | raycast, 1 | 6.41 / 6.64 | 21.0 / 8.6 |
  | raycast, 2 | 11.27 / 12.05 | 27.3 / 15.0 |
  | raycast, 4 | 20.57 / 20.35 | 35.3 / 24.0 |
  | sweep, 1 | 6.72 / 6.48 | 21.3 / 8.3 |
  | sweep, 2 | 12.35 / 12.34 | 28.1 / 16.3 |
  | sweep, 4 | 20.69 / 20.76 | 34.4 / 126.1 |

  The p50 does not move (-0.8 to +0.25 ms, inside the runs' spread). The p95 rises by about
  12 ms: the frames in which a tile collider is made, PhysX taking in a new mesh (the tile's
  own frame-end work is 0.06-0.09 ms p50, its p95 14 ms with two cars or more; 10-14 tiles
  held). Not explained: sweep with four cars and no colliders had a p95 of 122-142 ms in all
  three runs, against 34 with them. Rep 1's runs from 17:08 to 17:27 shared GPU0 with another
  session's job, and every run to 17:40 shared the host with row (a)'s training on GPU1; the
  medians and reps 2 and 3 alone agree. C6b's budget judges this, on Haruna.
- **Run (b)**, the record's rock cover on fixture_c6a (shoulder 1 %, run-off 1 %, ditch 3 %,
  carriageway 0): the same as the replay to the bit, both queries. The rocks lie on the
  shoulders and in the ditches (offline, 76 placed between s 180 and 320, 37 on the shoulders,
  39 in the ditches), off the car's path, and the tiles they rest on were already there: what
  (b) was to show (the plate against a cleat that collides) the replay shows.
- 133's notes: the p95 cost is the fix's known cost, judged by C6b's Haruna budget (pre-cooked
  or asynchronously built tiles a possible later step); sweep with four cars and no colliders
  at 122-142 ms p95 is an open observation; and C6b's `fixture_drive` logs the rocks in the
  stage and the rocks awake, so that rocks present is measured, not inferred from the
  placement.

#### C6b's runs: the reference and what is logged (2026-11-23, before the runs)

- **fixture_c6b** (`courses/fixture_c6b.yaml`, built by siw 67af532): 520 m, the four fixtures
  as fixed rocks (siw 67af532's `rocks: {at: ...}`), each a seeded hull scaled to stand proud
  as asked: embedded_15 18.1 kg (16.7 cm tall, 10 % sunk), loose_15 13.2 kg, loose_8 2.0 kg,
  boulder_35 327 kg (43.7 cm tall, 20 % sunk; R4's was 154 kg); the record's strips with a 1 m
  run-off each side.
- **The reference** for embedded_15, computed before the runs: R0's quarter car at 4 kHz (C6a's
  constants) at 11.11 m/s over that rock's top along the track over its centre (14.7 cm
  proud, 34.4 cm long there), the tyre's envelope: **J 653.9 N s**, peak 25.5 kN, the wheel
  rising 16.4 cm, airborne 0.25 s. `course.rock_check` judges J against it; R4's live peak
  (57.5 kN, its rock 16 cm and differently shaped) is reported beside ours.
- **Logged** per PhysX step beside C6a's columns: PhysX's jounce per wheel, the plate's
  clearance, the longitudinal acceleration, the front-left wheel centre's height, and the
  rocks in the data, in the stage and awake, and the case's own rock's pose and speed (133's
  note: the rocks there measured, not inferred).

#### C6b's fixture results (2026-11-23, 118)

siw `086-c6b` 975871e (8ff67e1 for rock_check's output), aib ff5e72b, fixture_c6b, 60 Hz, the
plate and the detail's colliders on, GPU0 with nothing else on it, every start within the
check; NAS "2026-11-23 086 C6b rock fixtures (118)". Raycast / sweep:

| fixture | measured | check |
|---|---|---|
| embedded_15, 40 km/h | J 303 / 305 N s (reference 653.9), peak 15.1 / 13.9 kN (R4 57.5), wheel rise 9.5 / 9.7 cm, pitch 0.41 / 0.42 deg, no rigid-limit step | **J fails** (-54 %); the rest pass |
| loose_15, 40 km/h | moved 1.5 / 1.5 cm, its largest speed 0.01 / 0.007 m/s, woken | **moves fails**; not lost, no faster than the car, no rigid-limit step pass |
| loose_8, 40 km/h | moved 0.9 / 1.4 cm (2.1 at most), largest speed 0.02 / 1.9 m/s, woken | **moves fails**; the rest pass |
| boulder_35, 10 km/h | stopped 0.35 s after the plate's front reached it, the front axle past its face (399.94 / 399.97 m, face 399.55), deceleration peak 169 m/s^2 at 60 Hz (R4 22), no rigid-limit step | passes |

The rocks were there, measured (133): 66 to 253 in the data, 35 to 49 in the stage, the case's
loose rock awake when the wheel reached it.

- **embedded_15 fails the J check as written** (133): it rides up as R4's did (9.5 cm against
  its 11.1), but carries half the reference's impulse. A likely cause, not tested: the reference is a 1-D profile, the rock as
  wide as the tyre's whole contact, while this rock (about 23 cm across, the tyre 23.5) meets
  only part of R5's cams across the width. Untested; to be tested later with a reference that
  covers the rock's width share of the tyre, its prediction first (133). The check is not
  changed.
  - **Tested 2026-12-10 (#141, 118): the width share is not the cause, or not alone.** The
    prediction was fixed first (NAS `testing-framework/118/141-embedded-share/PREDICTIONS_v1.md`,
    sha256 ba3c284d), and only the existing records were read (#36's ten-run records,
    `092-replay-survey/243/issue36/attempt2`). The quarter car is REF_J's, with only the road
    under it changed: the control reproduces REF_J (654.0 N s). With R5's cams (5 along, 6
    across) over the 3-D rock and the track over its centre, J is **535.1 N s**. The
    measured 302 is 44 % under that, still outside the check's 30 %. So the share accounts
    for 119 of the 352 N s gap. The cams' effective top is 13.1 cm against the profile's
    14.7, because this hull is nearly as high at its sides as at its centre.
  - Ruled out on the way: the 60 Hz sampling. J from the run's 480 Hz inner loads is 308.0
    N s, against 302.1 at 60 Hz.
  - Not predicted, so no verdict: the wheel's lateral offset from the rock moves J a lot.
    With the track 5 cm off the centre, J is 437 N s on REF_J's quarter car, and 313 / 308
    with the rim strike and R2's damper (`road_contact.Corner`'s defaults), near the
    measurement. At the centre the same corner gives 524.6. The run does not log the wheel's
    lateral position, so this is a candidate for a v2, its prediction first.
  - The score and the script are in `results_v1/` beside the predictions. The check
    (REF_J, TOL) is unchanged.
  - **v2, 2026-12-10 (#141, 118): the offset with aib's corner explains it.** The prediction
    was fixed first (`PREDICTIONS_v2.md`, sha256 d96a0a9e). The work was CPU only, from the
    same records: the rear axle's logged `v` and the rig's geometry give the front-left
    wheel's lateral position.
    - **The offset.** The wheel passes the rock **4.5 cm outboard** of its centre (+0.0451 /
      +0.0453 m, raycast / sweep). 3.35 cm of that is the course's own: fixture_c6b.yaml puts
      the rock 0.80 m from the lane's middle, but the rig's half tread is 0.8335 m.
    - **J at that offset.** On R5's cams with aib's corner (rim strike and R2 damper), J is
      **323 N s**. The measured 302 is 6.6 % under it, inside the check's 30 %. REF_J's plain
      quarter car at the same offset gives 447, still outside, so both the offset and the
      corner are needed. P0 to P3 all held.
    - **A logging lag.** fl_s lags the car's s by one PhysX step: 0.185 m at 11.11 m/s.
    - **Options, none taken.** REF_J's change needs 133's OK and then the user's: (a)
      recompute REF_J at the offset on aib's corner; (b) move the rock to the real track
      (1.625 + 0.8335) and re-run C6b on the GPU; (c) keep the check, failing, with this
      explanation. The score and scripts are in `results_v2/`.
- **The loose rocks did not move** (issue 122; the Haruna budget waits for it): the wheel climbed loose_15 (its load 12.7 kN) and left it
  where it lay, 1.5 cm on; R4's slice shoved the same rock 0.2-0.5 m on and 0.9-1.0 m aside, on
  a flat base without collision tiles. Not explained: the rock wakes, rests 7 mm lower on the
  tiles, and takes the push (`RockStream.push`) only as a rigid body; why its speed stays near
  zero is open.
- **boulder_35** high-centres the car. Its 169 m/s^2 is one 60 Hz sample of a stop against a
  327 kg static hull (R4's boulder was 154 kg); the car did not stand still 3 s at once after
  it (`stuck_at_s` none), so the case ran its 60 s.
- **Placement fails as written:** none on the carriageway, but the placed cover is 0.227 % on
  the shoulders (138 rocks) and 0.205 % on the run-off (168), against k = 1 %, outside a factor
  of 2. The written expectation was wrong: k is Golombek and Rapp's cover by rocks of every
  size, and placement starts at 9 cm (smaller is gravel, a surface class), so the placed share
  is the truncation factor exp(-q 0.09), about 0.22, of k (q = 1.79 + 0.152 / k = 17.0). **The
  check amended after the results** (133): placed cover within a factor of 2 of 0.22 k. It
  passes (0.227 % and 0.205 % against 0.217 %). **The ditch is untested**: fixture_c6b has
  none, so its 3 % cover placed nothing.

#### C6b's fixtures rerun after issue 123 (2026-11-23, predictions before the run)

Issue 123 found that every C6b fixture run above was made in `fixture_drive`'s faulty order. The
world's USD was added before play and `roadBase`'s members were set after it, so the loose rocks
also touched the base road. The world server never had that contact. siw 2ef3001 sets the members
before play in `fixture_drive` (133's ruling) and adds the load-time self-check (an error when a
rock touches `roadBase` within its first second awake, listed in `cases.json`). The rerun uses
the same fixture set, both queries and `rock_check` with the placement, and is reported against
the table above.

- **118's predictions:**
  - The self-check finds no base contact in either query.
  - loose_15 moves about 6.5 cm in raycast and 1.6 cm in sweep, as in issue 123's runs in the
    server's order (within 1 cm). Its largest speed is about 1.4 m/s. The check's moves item
    passes in raycast and fails in sweep.
  - loose_8 moves more than before (0.9 / 1.4 cm) in both queries. Its moves item passes in
    raycast and fails in sweep, as loose_15's.
  - embedded_15 and boulder_35 are unchanged within 5 % in every measure, verdicts as before
    (J fails, the boulder passes). Both are fixed rocks, static in `rockTiles`, and the wheel's
    load is our contact's, so the base filter does not reach them.
  - Placement is unchanged: it is offline and does not depend on the order.


#### C6b's fixtures rerun after issue 123: results (2026-11-23, 118)

siw 2ef3001, aib ff5e72b, fixture_c6b (unchanged), 60 Hz, the plate and the detail's colliders
on, GPU0 with nothing else on it, every start within the check; NAS "2026-11-23 086 C6b rock
fixtures after issue 123 (118)". Raycast / sweep, with the earlier faulty-order run in brackets:

| fixture | measured | check |
|---|---|---|
| embedded_15, 40 km/h | J 303.1 / 305.0 N s (303 / 305), peak 15.1 / 13.9 kN (15.1 / 13.9), wheel rise 9.5 / 9.7 cm, pitch 0.41 / 0.42 deg, no rigid-limit step | **J fails** as before; the rest pass |
| loose_15, 40 km/h | moved **1.67 m** / 2.5 cm (1.5 / 1.5 cm), largest speed 5.5 / 1.3 m/s (0.01 / 0.007) | raycast **passes**; sweep: **moves fails**, the rest pass |
| loose_8, 40 km/h | moved 1.1 / 5.0 cm (0.9 / 1.4 cm), largest speed 0.44 / 1.1 m/s (0.02 / 1.9) | **moves fails** in both (sweep just under 5 cm); the rest pass |
| boulder_35, 10 km/h | stopped 0.35 s after the plate's front reached it, the front axle at 399.94 / 399.96 m (face 399.55), deceleration peak 169 m/s^2 | passes, as before |
| placement | unchanged (0.227 % shoulder, 0.205 % run-off) | fails as written, passes as amended, as before |

The self-check found no rock on the base road in either query (`base_contacts` empty, no error
logged). Each load logged 1 "only in one collision group" warning.

Against the predictions:

- No base contact: holds.
- loose_15 in raycast: **fails.** It moved 1.67 m at up to 5.5 m/s, not about 6.5 cm. The front
  wheel climbed it at s = 200 m and moved it 9 cm aside. The rear wheel met it 2.9 m later and
  threw it, 0.73 m on and 1.5 m aside by the end of the case. That is the order of R4's slice
  (0.2 to 0.5 m on, 0.9 to 1.0 m aside).
- loose_15 in sweep: holds (2.5 cm against 1.6, within 1 cm; speed 1.3 m/s).
- loose_15's moves item, passing in raycast and failing in sweep: holds.
- loose_8 moving more than before in both queries: holds. Its moves item passing in raycast:
  **fails** (1.1 cm).
- embedded_15, boulder_35 and placement unchanged: holds.

Open, not tested: issue 123's single-case runs moved loose_15 6.5 cm in raycast, against 1.67 m
here. Those runs ran with `--trace-push`, which applies PhysX's contact report to the rock's prim
while it is being simulated and wraps `rocks.limit`. In this run every rock has the report from
its creation, and nothing is wrapped. Whether the trace changed the rock's motion is not tested.

**Afterwards (2026-11-23, issue 123's trace hypothesis):** the trace changed nothing. loose_15
alone moved 6.6 cm with `--trace-push` and without it. The 6.6 cm against 1.67 m difference is
the case run alone against the whole set, which is unexplained and open. A single raycast run
does not fix this fixture's outcome. Sweep's small travel is issue 125, because a study config
(`isaac_verge`) uses sweep. Issue 122 is closed (133).


#### C6b's budget on Haruna: the runs as built (2026-11-23, before any run)

The budget's lines are as approved (the C6b spec above). How they are run:

- **Maps.** Two copies of C5d's rebuilt Haruna (`isaac-ex/c5d/haruna`, the course builder's
  ribbon from the record), each with a map-dir `road_detail.yaml`: one corridor on the record
  (`stations: course/section.npz`, `section_in_base: true`, `roughness: {gd0: 1.0e-12}`, as
  the fixture courses), the ground from `isaac/world.yaml`. *rocks* adds C6b's cover
  (carriageway 0, shoulder 1 %, runoff 1 %, ditch 3 %); *none* is the same file without rocks.
  Both run the road layer, so the pair isolates the rocks' cost. The world server reads
  `<map dir>/road_detail.yaml`.
- **One ego.** `haruna_down` under Autoware as C5d ran it, one local testbench per map, on a
  fresh workspace built from main 7cc930a0 in a clean environment. Each run is checked by
  `/proc` (the bridge's and the world server's executables under that workspace) and by
  `result.json`'s provenance, as C5's clean pairing was. Six runs, interleaved rocks, none,
  rocks, none, rocks, none, GPU0 only and quiet (`nvidia-smi` logged before each run; none
  starts while another user's process holds GPU0). The frame is `result.json`'s `tick_p50_ms`
  and `tick_p95_ms`: the world server's step per SSv2 frame, as the bridge measures it. Each
  side's median over its three runs is judged. The rocks the world loads, holds as prims and
  wakes are read from the world server's log.
- **Two cars.** `fixture_cost` today drives a straight line from the course's first point to
  its last, so it gains a mode that follows the centreline: s to (x, y) along `centreline.npz`,
  and the pursuit's target found the same way. Two cars, 20 m apart in the two lanes, 10 m/s,
  raycast, 60 Hz. Three runs per map, interleaved, medians. Frame p50 at most 50 ms on *rocks*.
  Reported beside it: one car, and our contact's share.

Context, measured before (C5's clean pairing, haruna_down without any road layer, the same
host and GPU): `tick_p50_ms` 45.1 to 45.3, `tick_p95_ms` 51.4 to 88.9 over six runs.

- **118's predictions:**
  - One ego, p50: rocks at most 5 ms over none (passes). I expect 0 to 3 ms. haruna_down
    stays on the carriageway, where the cover is 0, and only a shoulder rock within reach of a
    wheel wakes.
  - One ego, p95 under 45 ms: **fails on both maps.** C5's runs without a road layer already
    had p95 51 to 89 ms, so the rocks are not what decides it. The bound came from 066's
    world-server frame without Autoware's sensors; the bridge's tick includes them. This is
    written before the runs, and the bound is not changed (133 to rule).
  - Pose error and NVTL pass on both maps, as in C5d (the road layer does not reach
    localization).
  - Two cars, frame p50 at most 50 ms on rocks: passes. I expect 12 to 25 ms. The 119/120 cost runs
    measured 11.3 ms with two cars on a fixture course (raycast, colliders on); Haruna's world
    is larger and has rocks.

**The p95 criterion, amended before the runs** (133, 2026-11-23, after the predictions above):

- The absolute 45 ms is not applied to the Autoware ego. It came from 066's world-server frame
  without Autoware's sensors, and C5 measured `tick_p95_ms` 51 to 89 ms on Haruna with no road
  layer at all. A bound known to fail measures nothing about the rocks. Both maps' p95 are still
  reported against 45 ms for the record.
- **The new criterion**: the median p95 on *rocks* is no higher than the highest p95 on *none*
  over its three runs.
- What it cannot see: C5's p95 spread was about 40 ms over six runs, so three runs against
  three cannot resolve an effect smaller than about 10 ms. A pass means no effect above the
  noise, not no effect.
- p50 (at most 5 ms over *none*), the pose error, NVTL and the two cars' p50 (at most 50 ms)
  stay as written.
- 118's prediction under the new criterion: it passes.

**Issue 128, before the runs (2026-11-24).** The first run (rocks, r1, on main 7cc930a0)
ended in error: the world server's second step took 28.7 s, because the road layer's tiles
took 7 s each on Haruna's 3055-station record (issue 128, rocks or not). The runs wait for its
fix to land. Both maps' numbers then come without that cost, so the *none* baseline is
post-128 and is not C5's (C5 ran no road layer). The criteria and predictions above are
unchanged. The runner now accepts a provenance whose commit has the landed main's tree, with
"+dirty" only for submodule Cargo.lock files (133).

**r1 on main d653aabd: void, and amendments made before any further run** (133, 2026-11-24).

- *r1, void.* It ran 01:32 to 01:46 with its checks passing (the processes under the
  workspace, provenance b047f971+dirty with Cargo.lock files alone). It ended in error: SSv2
  timed out, and the world server's step was 2.3 s at p50 (3.1 s p95, growing from 0.7 s at
  the start to 3.1 s by 14.8 s of sim time), all "physics and render". GPU0 was quiet when it
  started, but another project's encodes (about 8 GB each, 94 % utilisation) ran on GPU0 on
  and off through that hour, and the runner looked only at each start. The run is void, its
  cause not separated from the contention. (An earlier start was refused before running: the
  testbench workspace had been built over the previous install.)
- *Quiet GPU0.* A run starts only after GPU0 has held no compute process for 10 minutes. A
  log of GPU0's processes and utilisation every 15 s covers every run, and any run during
  which it shows another process on GPU0 is void. Each run's record says so.
- *A diagnostic first.* One run on *none*, judged by nothing, with the world server's step
  split (each physics substep, the render substep, the road layer's work, the contacts) and
  the render products' count logged.
  - If *none* is fast (tick p50 near C5's 45 ms), the slowness is the rocks', and one *rocks*
    run under the same logging follows.
  - If *none* is also seconds a step on a quiet GPU0, it is the road layer's under the
    sensors' render. That would be a new issue before the budget, not a budget result.
  - If both are fast on a quiet GPU0, r1's slowness was the contention, and the budget's six
    runs follow as specified.

**The diagnostic's outcome, and the quiet rule amended before r1** (133, 2026-11-24).

- The diagnostic on *none*, GPU0 holding only its own processes, was 1.86 s a step, all of it in
  the frame-end flush: the road's render mesh remade every frame the tiles in reach that hold
  none of the road (issue 134). With 134's fix the same run passed at tick p50 49.7 ms and p95
  80.8 ms. 128, 132 and 134 landed in scensim main ddf1c32e, which the budget runs on. r1's
  slowness was 134's, not the rocks' and not mainly the contention, but r1 stays void.
- *The quiet rule, as amended.* At every start GPU0 holds no process of ours (the previous run
  fully gone), and no foreign process has been on GPU0 for the 10 minutes before it. Any run
  whose 15 s log shows a foreign process on GPU0 during it is void, as before. Ours are the
  processes the runners start, marked in their environment. The reason: the 10 minutes exist
  to catch another user's job. Counted against our own last run as first written, they put 10
  minutes between every pair of runs, about 4 hours for the budget instead of about 1.5.

#### C6b's budget on Haruna: results (2026-11-24, 118)

*Annotated 2026-11-25 (issue 158, 133's decision): these runs had the road layer's second grade
force (about the load times the grade, forward downhill). The judged quantity, frame time with rocks against none, does not take the force except
through the trajectory, and both sides had it; the driving under it was never judged. Not rerun.*


scensim main ddf1c32e (siw 31593ab: issues 128, 132 and 134 in), workspace `gate-c5c` as gated
(ee643c0b, the same tree; provenance accepted by the rule), testbenches rebuilt over it, GPU0
under the amended quiet rule. The 15 s log shows no foreign process on GPU0 during any run, so
none is void. NAS "2026-11-24 086 C6b Haruna budget (118)".

**One ego, haruna_down under Autoware**, interleaved (world server's tick, ms):

| run | map | tick p50 | tick p95 | tick max | pose error p95 | NVTL p05 |
|---|---|---|---|---|---|---|
| r1 | rocks | 49.51 | 73.14 | 167.8 | 0.123 m | 3.12 |
| n1 | none | 48.42 | 72.52 | 142.3 | 0.124 m | 3.12 |
| r2 | rocks | 49.56 | 75.46 | 151.6 | 0.123 m | 3.12 |
| n2 | none | 48.28 | 71.02 | 146.6 | 0.126 m | 3.12 |
| r3 | rocks | 49.77 | 77.45 | 151.9 | 0.123 m | 3.12 |
| n3 | none | 48.46 | 71.91 | 163.0 | 0.124 m | 3.12 |

- **p50: passes.** The median on *rocks* is 49.56 ms against 48.42 on *none*, 1.14 ms over
  (at most 5). The prediction (0 to 3 ms) holds.
- **p95, the amended criterion: fails.** The median on *rocks* is 75.46 ms, above the highest on
  *none*, 72.52. The prediction (passes) **failed**. Every *rocks* run's p95 is above every
  *none* run's: 73.1 to 77.5 against 71.0 to 72.5, about 3.5 ms more at the median. *none*'s
  spread over these three runs was 1.5 ms, not C5's 40, so the pair resolves the effect the
  amendment said it might not.
- For the record against the absolute 45 ms (not applied): both maps' p95 are over it.
- **Pose error and NVTL: pass** on all six runs (p95 0.123 to 0.126 m against 0.2; NVTL p05
  3.12 against 2.5). The prediction holds.

**Two cars, `fixture_cost --follow` on Haruna's record**, raycast, 60 Hz, 10 m/s, three runs a
map, interleaved (frame ms, medians):

| cars | map | frame p50 | frame p95 | our contact p50 | first frames' largest | base contacts |
|---|---|---|---|---|---|---|
| 2 | rocks | 17.25 | 28.1 | 3.10 | 1.9 s | 0 |
| 2 | none | 16.90 | 25.9 | 2.87 | 1.2 s | 0 |
| 1 | rocks | 9.73 | 26.9 | 1.58 | 2.6 s | 0 |
| 1 | none | 9.39 | 19.4 | 1.48 | 1.6 s | 0 |

- **Two cars' p50 at most 50 ms: passes** (17.25 ms). The prediction (12 to 25 ms) holds.
- The cars drive the first 280 to 293 m of the record. The first frames' largest (1.2 to 2.6 s)
  are the first tiles at the start, under the guard's 10 s; the self-check found no rock on
  the base road.

**C6b's budget fails on one line, and that verdict stands** (133): the p95 line fails as
written, and no criterion is set after the fact. Its size: +3.5 ms at the median, every *rocks*
run above every *none* run. The pair resolved it because *none*'s spread was 1.5 ms over its
three runs. The p50, the localization and the two cars stay within their lines. Whether +3.5 ms
on p95 matters to a study is a separate question for the plan's owner, not a reason to judge
again.

#### C6b's p95 diagnostic (approved by 133; what each outcome points to, before the run)

One run on *rocks*, haruna_down, the step split logged every step (`SCENSIM_STEP_SPLIT_EVERY=1`),
**not judged**, under the same quiet rule. Its *none* counterpart is the issue 134 live check
(the same code, siw 31593ab, the split every step). The split's parts against *none*'s, in the
steps that make the tail (over each run's own p95), point to:

- *flush* (the frame end: `RockStream.update` streams the rocks' prims, wakes and sleeps them,
  edits their groups, after the colliders): the rock stream's frame-end work, `rock_layer`.
- *contacts* (`_collect_contacts`, with issue 123's self-check): the rocks' contact reports,
  which every loose rock's prim carries since 123 (`PhysxContactReportAPI`). A cheap fix would
  report only during each rock's checked first second.
- *render* (the render substep's `world.step` less a physics substep's): drawing the rock prims
  (the parked pool and the streamed tiles' static rocks).
- *physics* (the physics substeps): PhysX with the rock prims in the scene, collision pairs and
  awake rocks.
- *road* (place, begin_step, update): the tyre contact on the rocks and their push.
- none of these, the tail spread across parts or outside the split (commands, publishing): no
  single cause, recorded as such.

A cause with a cheap fix becomes an issue. The budget is not rerun unless 133 says so.

**The diagnostic's result (2026-11-24, not judged).** *rocks*, siw 31593ab, 05:55 to 06:02, no
foreign process on GPU0; the run passed (tick p50 51.2 ms, p95 79.5 ms). The world server's own
step, over the steps after the first second (*none* 7032, *rocks* 6981), ms:

| part | *none* p50 | *none* p95 | *rocks* p50 | *rocks* p95 | p95 change |
|---|---|---|---|---|---|
| the step | 48.6 | 61.0 | 49.7 | 64.8 | +3.8 |
| flush (the frame end) | 0.1 | 0.2 | 0.3 | 1.7 | +1.5 |
| render | 10.3 | 12.8 | 10.9 | 14.0 | +1.2 |
| road (tyre contact, push) | 4.4 | 5.3 | 4.7 | 6.0 | +0.7 |
| physics | 3.9 | 4.9 | 4.0 | 5.2 | +0.3 |
| contacts | 0.3 | 0.4 | 0.4 | 0.4 | 0 |
| ego, commands, publishing | | | | | 0 or less |

The step's p95 rises 3.8 ms, matching the budget's +3.5 ms. **The outcome is the last one
written: no single cause.** The rise is spread over the rock stream's frame end (+1.5 ms at p95),
the render (+1.2 ms; the parked pool is already invisible, so it is the streamed rocks that are
drawn), the tyre contact on the rocks (+0.7 ms) and PhysX (+0.3 ms). The contacts, with issue
123's reports on every loose rock, do not change, so that fix would buy nothing. The steps over
each run's own p95 (349 a run) are where *none* has its rare large PhysX steps (their mean 29 ms)
and *rocks* does not. No cause with a cheap fix was found, so no issue is opened, and the budget
is not rerun. NAS "2026-11-24 086 C6b Haruna budget (118)", `diagnostic/`.

#### C6c's spec: wheel hop (written 2026-11-25, before any Isaac run; for 133's review)

**What already exists (found writing this spec).** R5's corner (`road_contact.Corner`,
`TireContact`, in since 2026-10-31) carries the unsprung mass C6c was to add: 42 kg per corner
on a 230 kN/m tire spring (150 N s/m) that lifts off, under R2's spring, digressive damper
(rebound 3 : 1 over bump), bump and rebound stops and anti-roll bars, integrated 8 times a
PhysX step (480 Hz). The front corner's hop is at sqrt((230 + 41.8) kN/m / 42 kg) / 2 pi =
12.8 Hz. The body gets it as the step's mean force (`dfz`). So C6a's cause "PhysX's corner
lacking the reference's 42 kg unsprung mass" was wrong as written: PhysX's corner lacks it,
ours has it, and ours drives the body.

**C6a's gaps, taken apart offline** (2026-11-25, no Isaac; siw 7813843's
`spikes/fixture_course.reference`, R0's quarter car at 4 kHz, with each of R5's two
departures from R0 switched on alone: the tandem cams' effective road, and R2's damper in
place of the linear 3.74 kN s/m one). The wheel mass is 42 kg in every column. Peak load (kN)
/ body rise (cm); washboard: the load's minimum (kN):

| case | R0 (disc, linear damper): C6a's reference | disc, R2's damper | cams, linear damper | cams, R2's damper | ours offline | C6a, Isaac 60 Hz, raycast; sweep |
|---|---|---|---|---|---|---|
| cleat_05, 10 m/s | 13.3 / 2.6 | 12.9 / 1.3 | 12.7 / 2.5 | 12.2 / 1.2 | 12.2 / 1.1 | 11.2 / 1.2; 10.3 / 1.2 |
| cleat_10, 10 m/s | 20.2 / 7.8 | 19.3 / 6.2 | 30.9 / 7.9 | 21.8 / 6.0 | 18.0 / 5.7 | 16.2 / 5.3; 16.9 / 4.9 |
| cleat_10, 20 m/s | 24.0 / 5.1 | 23.5 / 4.7 | 63.3 / 8.0 | 60.5 / 7.5 | 59.2 / 6.8 | 26.3 / 5.6; 27.2 / 6.0 (480 Hz peaks 53.6; 55.0) |
| cleat_15, 10 m/s | 26.6 / 20.2 | 25.1 / 21.0 | 67.5 / 26.2 | 61.1 / 28.6 | 59.4 / 27.6 | 32.1 / 21.6; 32.0 / 20.3 (480 Hz peaks 58.2; 58.0) |
| washboard, 10 m/s, min | 1.16 | 0.10 | 1.36 | 0.38 | 0.50 | 1.18; 1.14 (240 Hz: 0.72; 0.69) |
| washboard, 20 m/s, min | 1.43 | 0.47 | 1.63 | 0.70 | 0.57 | 2.64; 2.72 (240 Hz: 1.77; 1.76) |

"Ours offline" is `spikes/contact_offline.py`: road_contact's corner under a stand-in for
PhysX's body at 60 Hz, its peak the largest inner-step load (480 Hz).

- **The body rise is R2's damper, not the wheel mass.** Its bump side, half the rig's c at low
  shaft speed, halves the rise on the 5 cm cleat and takes 20 % off the 10 cm one; the cams
  change it little. C6a2's H4 ("the body rise is the missing unsprung mass") is withdrawn.
- **The peaks growing past the reference with rate (C6a2) are the cams.** On a box-edged cleat
  at 20 m/s, and on the 15 cm one, the cams' quarter car peaks at 60-61 kN against the disc's
  23.5-26.6; C6a3's 480 Hz peaks (53.6-58.2 kN) were converging to it.
- **Washboard's harder swing (C6a3) is R2's damper again**: it takes the minimum from 1.16 to
  0.10-0.38 kN at 10 m/s.
- Against the quarter car with both of R5's choices (cams, R2's damper), ours offline is within
  10 % on peak and rise, except cleat_10 at 10 m/s's peak (18.0 against 21.8 kN). Washboard's
  minimum differs more (0.50 against 0.38 kN, 0.57 against 0.70), small loads near lift-off.

So C6a measured R2's and R5's modelling choices against R0's simpler car, not PhysX's
coupling. C6a's verdict stands as measured (its rule is not amended); this is a reading beside
it. Two modelling questions remain, neither of them wheel hop, registered in Open:

1. **R2's damper** (assumed: Tesla publishes no curves). Its bump side is what halves the
   small cleats' body rise. Settling it needs a measured damper curve for the car or its class,
   or a ride measurement over a cleat.
2. **The cams on a box-edged cleat at speed**: 60 kN on a 10 cm cleat at 20 m/s, 2.5 times the
   rigid disc's. Settling it needs cleat test data at speed (the tandem cam's published
   validations are small cleats at low speed). C6b's rock checks are judged by impulse, which
   agrees with R0's within 7-20 % (C6a3), so they are not held up by it.

**C6c1. Hop in the wheel load (a measurement; no model change).** Offline first, for the
predictions (same tools; `offline/` in the record):

- On C6a's 2 cm washboard (one line at v / 0.7 m), the reference's (cams, R2's damper) load
  amplitude rises from 1.6 kN at 7.1 Hz (5 m/s) to 4.0 kN at 14.3 Hz (10 m/s) and then holds at
  3.7-3.8 kN to 28.6 Hz (20 m/s), with no peak over the plateau: the rig's damper damps the hop
  heavily (about 0.55 of critical at the linear rate), and near 14 Hz the load clips at 0. On a
  1 cm washboard the shape is the same (0.99 to 1.81 kN, flat from 14 Hz).
- On an ISO 8608 class C random profile, the reference's load spectrum peaks at 9.8 Hz at
  10 m/s and 10.7 Hz at 20 m/s, 1.7 and 2.2 times its level at 4-6 Hz. With a linear damper
  there is no peak in 4-40 Hz. The body's acceleration shows no hop peak with either damper:
  a conclusion that holds for R2's assumed damper only (Open).
- **The profile** (`offline/iso.py`, the one the Isaac section is built from): numpy
  `default_rng(1)`, 400 m sampled every 0.01 m, ISO 8608's class C displacement PSD
  (Gd(n0) = 256e-6 m^3 at n0 = 0.1 cycle/m, waviness 2) with uniform random phases, band-limited
  to 0.011-2.83 cycle/m and scaled to that band's rms (14.3 mm); the same profile under both
  tracks (no roll, as C6a's cleats).
- **The spectrum** (both sides alike): Welch's method on the front-left wheel's load less its
  mean, Hann windows of 2.048 s (1024 samples at the reference's 500 Hz; 983 at Isaac's 480 Hz
  inner steps), 50 % overlap, averaged periodograms (0.49 Hz resolution); the peak is the
  largest bin in 4-40 Hz, its height taken over the mean of the 4-6 Hz bins. Only the section's
  constant-speed part counts (from 10 m into it to 10 m before its end).

*Amended 2026-11-25, before any C6c run: the reference as `c6c_check` reads it* (siw
`spikes/c6c_reference.py`, its numbers `c6c_check`'s REF_WB and REF_CC). Taken in the check's
window (the washboard less its two-wave ramps; the profile less its first and last 10 m) and
through the cams on the profile, the reference differs from the two bullets above, which took
the whole run and the bare profile:

- washboard amplitude, kN, at 5, 7, 8, 9, 10, 12, 14 and 20 m/s: 1.50, 2.52, 3.31, 3.88, 3.92,
  3.38, 3.05, 2.57. So the load does peak, at 9-10 m/s (12.9-14.3 Hz), and falls a third by
  28.6 Hz; the plateau above came from the ramps' transients;
- class C, peak and its height over 4-6 Hz: 9.77 Hz and 1.66 at 10 m/s, 12.7 Hz and 2.24 at
  20 m/s (the bare profile's 10.7 Hz at 20 m/s: the cams filter the short waves).

The bars and 118's predictions below are unchanged.

So 066's check, "a 10-15 Hz peak in the chassis and wheel-load spectra on washboard", cannot
hold even for the reference: washboard gives one line a speed, and the chassis shows no hop
under the rig's damping. C6c1's check, proposed in its place:

- **Washboard sweep**: the front-left wheel's load amplitude ((max - min) / 2, from the 480 Hz
  inner-step loads) on the 2 cm washboard at 5, 7, 8, 9, 10, 12, 14 and 20 m/s (7.1 to
  28.6 Hz), each within 30 % of the reference's at that speed, and rising to its plateau at
  13-15 Hz as the reference's does.
- **Random road**: the wheel load's spectrum on a class C section at 10 and 20 m/s, its peak
  in 4-40 Hz within 2 Hz of the reference's on the same profile (offline 9.8 and 10.7 Hz) and
  its height over its 4-6 Hz level within 30 % of the reference's.
- Reported, not judged: the body's vertical acceleration spectrum (60 Hz steps: up to 30 Hz).
- **Needs**: `fixture_drive` logging the inner-step loads (`load_inner`), the speeds above as
  cases, and a fixture course `fixture_c6c` with C6a's washboard and a class C section. Whether
  road_detail's roughness (R3) writes a class C section on a fixture course is checked writing
  the code; if not, the profile goes in as a feature, as C6a's cleats did.
- **Runs**: `fixture_drive` on GPU0 under both wheel queries as in C6a, one build, non-timing
  (shared GPU0 allowed; codec told the start and end). Each run names siw and aib.
- **118's predictions**: every washboard amplitude within 10 % of the reference's (offline,
  ours is within 8 %; the worst, 2.39 against 2.59 kN at 7 m/s); the class C peak within 1 Hz
  of the reference's. The body's 60 Hz force hold does not show in the wheel's load, which is
  integrated at 480 Hz. Both queries alike (the load is our contact's whichever query runs).

**C6c2. Grip loss on washboard: decided (b), 133, 2026-11-25.** Friction stays linear, and
grip loss leaves R6's check. (a) would move earlier bars on every world, so it needs a sourced
coefficient (Pacejka's load-sensitivity terms, say) and becomes its own item, which 133 puts to
the user; registered in Open as a candidate. The proposal as sent: Friction follows
the load linearly today (`friction_scale`), so a swinging load grips on average as the flat
road does, and on 2 cm washboard the load stays above 0 (offline minimum 0.08-0.57 kN at
10-20 m/s). Grip
loss can come only from time in the air or from friction falling with load, as a real tire's
does. A load-sensitive friction also acts on smooth road wherever load transfers, so "055's
suite unchanged on smooth road" cannot hold with it, as it could not with R2's bars
(2026-11-07). Options:

- (a) load sensitivity on every world as the new baseline, 055's suite and aib's slope matrix
  rerun and the changes reported, as the bars were;
- (b) friction stays linear, and grip loss leaves R6's check, recorded as not modelled.

118 recommends (a) only with a sourced coefficient for the car's tire class (an assumed value
once moved the dry sine with dwell across its spin threshold); without one, (b). For scale
(an estimate, not a prediction): with friction falling by a fraction a per unit of load over
static, the mean grip falls by a times the variance of load over static; on the 2 cm washboard
at 10-20 m/s (amplitude about 0.85 of static) that is about 3.6 % for a = 0.1.

**Not proposed: nulling PhysX's spring** (066 R6's text). R5's difference force puts the body
within 1.3 mm of PhysX alone on flat road and its predicted PhysX load within 0.3 % of
PhysX's, and with the references matched nothing above points at the coupling. If C6c1's
amplitudes miss while ours offline holds, the coupling is the suspect, and nulling comes back
as its own spec.

**Smooth-road A/B**: C6c1 changes no physics (a log column, a course, cases), so 055's suite
and aib's slope matrix are not rerun for it; C6c2 (a) reruns both, paired as in C5.

#### C6c1's result: passed (2026-11-25, 118)

siw `086-c6c` (8429497) in gate-c5c's workspace (built and tested by the full gate, rc 0), aib
4e8d684 (its pin); GPU0 with nothing else on it at the start (non-timing; codec told), 04:11 to
04:13; every start within the check; logs on the NAS, "2026-11-25 086 C6c1 wheel hop (118)".
The front-left wheel's load at our contact's 480 Hz inner steps, raycast / sweep, against the
reference (cams, R2's damper):

| case | Hz | reference | raycast | sweep |
|---|---|---|---|---|
| washboard, 5 m/s, amplitude (kN) | 7.1 | 1.50 | 1.41 (-6 %) | 1.45 (-3 %) |
| washboard, 7 m/s | 10.0 | 2.52 | 2.26 (-10.4 %) | 2.27 (-9.9 %) |
| washboard, 8 m/s | 11.4 | 3.31 | 2.98 (-10.1 %) | 2.99 (-9.8 %) |
| washboard, 9 m/s | 12.9 | 3.88 | 3.53 (-9.0 %) | 3.54 (-8.8 %) |
| washboard, 10 m/s | 14.3 | 3.92 | 3.72 (-5 %) | 3.75 (-4 %) |
| washboard, 12 m/s | 17.1 | 3.38 | 3.44 (+2 %) | 3.44 (+2 %) |
| washboard, 14 m/s | 20.0 | 3.05 | 3.09 (+2 %) | 3.09 (+1 %) |
| washboard, 20 m/s | 28.6 | 2.57 | 2.67 (+4 %) | 2.69 (+4 %) |
| class C, 10 m/s: peak Hz / height over 4-6 Hz | | 9.77 / 1.66 | 9.77 / 1.42 | 9.77 / 1.41 |
| class C, 20 m/s | | 12.7 / 2.24 | 13.67 / 1.93 | 13.67 / 1.93 |

- **The check passes** under both queries: every amplitude within 30 % of the reference's,
  the largest at 14.3 Hz as the reference's, then falling (to 0.72 of it at 28.6 Hz); class C's
  peaks within 2 Hz and their heights within 30 %. A pass is not a match: class C's peak height
  is about 14 % under the reference's at both speeds (1.42 against 1.66, 1.93 against 2.24),
  beside frequencies that agree (0 and 0.97 Hz).
- **118's predictions**: the amplitudes within 10 % **failed under raycast** at two speeds
  (7 and 8 m/s, -10.4 and -10.1 %) and held under sweep (worst -9.9 %); the class C peak within
  1 Hz held (0 and 0.97 Hz); both queries alike held (within 3 % of each other everywhere).
- Read plainly: below the hop our wheel's load swings about 10 % less than the reference's,
  above it a few percent more. The 60 Hz body (its force held over each step) is the one
  difference from the reference; that it causes this is untested. The hop is there, at the reference's frequency, in the wheel's load.
- Reported, not judged: the body's vertical acceleration (60 Hz steps) on class C peaks at the
  body's 1.46 Hz under both queries and speeds; in 4-30 Hz its largest bin is the band's edge
  (4.39 Hz, 1.1-1.2 times its 4-6 Hz level): no hop peak in the chassis, as the reference showed
  under R2's damper (Open: the damper).
- The runs took 75 s each (11 886 PhysX steps a query).
- **Corridors without a profile are unchanged** (133): `test_course_c6c.Unchanged` hashes the
  heights of a corridor with every other feature and equals siw 7813843's hash. It is pinned to
  numpy 1.21 (the gate host's) and skips elsewhere, so the guarantee holds on the gate host
  only; a version-independent form (the profile path not entered without `profiles`) is a
  follow-up. The pin is 30eb19a, 8429497 plus that test's docstring saying so (no code change
  from the run's).

#### C6d's spec: sensors and Autoware on the rough record road (written 2026-11-24, before any run; approved to write by 133)

C6d is 066 R7 on the record road: Autoware's Model 3 on C5d's rebuilt Haruna made rough, with
rocks against without. C6b's budget runs were the smooth-road version of this pairing: pose
error p95 0.1229 to 0.1231 m with rocks against 0.1237 to 0.1263 without, NVTL p05 3.12
everywhere.

- **The maps.** Two more copies of C5d's Haruna, each with a map-dir `road_detail.yaml` on the
  record (`stations: course/section.npz`, `section_in_base: true`). *rough_rocks* and
  *rough_none* differ only by `rocks`. The road's detail, each figure's source:

  | feature | value | source |
  |---|---|---|
  | roughness | ISO 8608 class C (Gd(n0) 256e-6 m^3 at n0 0.1 cycles/m), waviness 2 below 2 cycles/m and 1.5 above | ISO 8608's class C; 066 R3's test corridor's class; the break and its waviness are R3's (Zuraulis et al. for the break, 1.5 above it assumed by R3) |
  | ruts | 3 cm deep, 0.30 m wide, at +-0.80 m, a 2 cm centre windrow | R3's defaults, as on its test corridor (no external source in R3) |
  | potholes | 2 per 100 m, 3 times as many in a sag, 1.5 to 8 cm deep, 0.3 to 1 m across | R3's defaults; the sizes are USACE TM 5-626's (R3) |
  | washboard | one 100 m zone, 20 mm peak to peak, 0.7 m pitch, skew 0.3 | R3's test corridor (a 100 m zone, 620-720 m of 2 km) and R0's fixture (20 mm, 0.7 m); TRH 20's rule (the pitch in cm near the modal speed in km/h) would give about 0.45 m at haruna_down's 45-50 km/h, and R3's figure is kept for comparability |
  | the washboard's place | u 700 to 800 m | **my choice**: mid-course, where haruna_down drives at its cruising speed, away from the start and the end |
  | water bars | none | **my choice**: R7 names washboard, ruts and rocks; a water bar across the carriageway is an obstacle class of its own, left out to keep the pair about the rough surface |
  | rocks (*rough_rocks* only) | carriageway 0, shoulder 1 %, runoff 1 %, ditch 3 % | C6b's cover (R4's assumed cover) |

  Each map is checked offline (`road_detail check`; the record's tiles made, issue 128's
  guard) and live with `fixture_cost --follow --guard-ms 10000` (one car, the first frames
  under 10 s, no rock on the base) before any Autoware run.
- **The sensors, checked before the runs (133: if either is off, report and wait).** Motion BVH
  on in the world server's render settings for these runs, and the lidar's mount following the
  chassis (its pose from the body each frame, so the body's pitch and roll on washboard reach
  the scan). If either is off or missing, the runs wait for 133. `scan_ground_filter` is
  confirmed in the profile's perception pipeline.
- **The runs.** haruna_down, three a side, interleaved *rough_rocks*, *rough_none*, one
  testbench workspace per side (C6d's rule, against the overlay trap), both over the same
  build of scensim main, under the quiet rule as amended (ours gone, no foreign process on GPU0
  for 10 min before, any foreign process during a run voids it), the 15 s GPU log, the runner's
  process and provenance checks.
- **Judged (the approved rule):** the rocks fail if their mean pose error p95 rises by 0.05 m
  or more over *rough_none*'s, or if any run fails its scenario or NVTL p05 2.5.
- **Reported beside it, not judged:**
  - the absolute pose error and NVTL per run;
  - false stops per km: an episode of the ego's speed under 1 m/s for over 2 s between its
    start and its arrival, from `/vehicle/status/velocity_status` (haruna_down has no planned
    stop), over the distance driven;
  - rock and pothole detection range: for each rock or pothole the ego passes within 2 m of,
    the largest distance at which a perception object (`/perception/object_recognition/objects`)
    lies within 1 m of it. If the profile publishes no object there, it is reported as not
    measurable, not as 0;
  - NDT's iterations (`/localization/pose_estimator/iteration_num`), p50 and p95;
  - the world server's tick p50 and p95 (the budget's rule is not applied).
- **Observation, not judged (133):** *rough_none* against the C6b budget's smooth *none* (pose
  error p95, NVTL p05, NDT iterations, tick): the roughness's effect on localization. They are
  different sessions, so this is not a pair.
- **The sensor check's result (2026-11-24, read-only).** Motion BVH is **off**: Kit enables it
  only through `SimulationApp`'s `enable_motion_bvh`, which the world server does not set (nor
  aib, nor the host's `ISAAC_KIT_ARGS`); the deprecated `isaacsim.sensors.rtx` extension the
  world server loads lists it only in its tests' arguments. The lidar follows the chassis:
  `aib.isaac.sensors.Lidar.before_substep` puts it each substep at the body's full pose (pitch and
  roll included) with the mount, and de-skews each point along that track. `scan_ground_filter`
  is on (`ScanGroundFilterComponent` in the pointcloud container).
- **Limitation, stated before the predictions (133).** C6d runs without motion BVH. The lidar's
  following of the body, with its de-skew, covers the ego's own pitch and roll on the rough
  road, which is what C6d measures; motion BVH matters for other objects moving within a scan.
  Enabling it is issue 138 (a record: a world-server option or `ISAAC_KIT_ARGS`, its render cost
  measured first).
- **The maps' guard checks (2026-11-24).** Both pass `road_detail check`. The live guard: *rough_none*
  passes (first frames' largest 5.0 s, no rock on the base); *rough_rocks* failed, 12 rocks on
  the base road (issue 136) and a first frame of 10.4 s with a docs gate loading the CPU (to be
  measured again on a quiet host before it is called a failure). On both maps the fixture car
  stopped near s 265 m and rolled back (issue 137). C6d's runs wait until 136 and 137 are
  understood.
- **Predictions** are written here before the runs.
- **Unblocked (2026-11-24).** Issue 137 (the fixture car rolling back near s 265 m) is fixed (siw
  4df3198), and issues 145 and 136 (the rocks on the base) are fixed (siw 1535c3b). On the fix,
  *rough_rocks*' guard run passes: 0 rocks on the base, first frames' largest 182 ms, the car past
  s 280 m (issue 145's record). Issue 144 (the tiles' frame-end wait, siw ac008bd) is on main too.
  The runs use scensim main 35127469.
- **The runs as built (before any run).** Two testbench packages, `isaac_c6d_haruna_rough_rocks`
  and `isaac_c6d_haruna_rough_none`, each in its own testbench workspace
  (`/var/tmp/aeon/tb-c6d-rocks`, `tb-c6d-none`, built over `gate-c5c`'s install at 35127469).
  They are C6b's packages with the rough maps and two more recorded topics,
  `/localization/pose_estimator/iteration_num` and `/perception/object_recognition/objects`. The
  pose_error judge's bound is raised to 1.0 m, report only: C6d judges the rocks against
  *rough_none*, not an absolute bound. The NVTL judge keeps its p05 2.5, the rule's. Runner: C6b's
  `run_one.sh` with the per-side workspace, its provenance and process checks, and the quiet rule.
  Interleaved rough_rocks, rough_none, three each.
- **118's predictions (before any run).**
  - Every run passes haruna_down, NVTL p05 at least 2.5 (about 3.0, a little under smooth's 3.12).
  - *rough_none*'s mean pose error p95 is 0.13 to 0.20 m, at or above C6b's smooth *none*
    (0.124 to 0.126): the body's pitch and roll on washboard and potholes reach the scan
    (the lidar follows the body and de-skews).
  - **The judged rule: the rocks pass.** *rough_rocks*' mean p95 within 0.03 m of
    *rough_none*'s, not 0.05 or more above it. The cover is off the carriageway, and rock prims
    exist only within 32 m of the car (issue 143).
  - False stops: 0 a km on both (haruna_down has no planned stop; no rock is on the carriageway).
  - Detection range: mostly not measurable. The shoulder's rocks are mostly under 15 cm, and a
    pothole is below the road, so the profile's clustering is expected to publish no object for
    most. Where it publishes one, the range is under 32 m (issue 143's reach).
  - NDT iterations: p50 the same on both maps within 1 iteration, p95 within 2.
  - World server tick: p50 about 50 to 55 ms on both; p95 up to about 4 ms higher on
    *rough_rocks* (C6b's rocks +3.5 ms on smooth), not judged.
- **The judged rule against noise (133; set before the runs, no C6d result exists).** The bar is
  the approved one: the rocks fail when their mean pose error p95 is 0.05 m or more above
  *rough_none*'s. (118's 0.03 above is a prediction, not the bar.) Haruna's run-to-run spread,
  from the 12 smooth-road haruna_down runs on record (C5's clean pairing: 0.181, 0.182, 0.126,
  0.184, 0.180, 0.185; C6b's budget: 0.1231, 0.1229, 0.1231, 0.1237, 0.1263, 0.1238), is
  bimodal, about 0.12 m or about 0.18 m a run:
  - The 12 runs' sd is 0.030 m. A mean of 3 against a mean of 3 then has a difference sd of
    0.030 x sqrt(2/3) = 0.0245 m, and 2 sd is 0.049 m. The bar, 0.05 m, is at least 2 sd. (C5's
    six alone: sd 0.023, 2 sd of the difference 0.038. C6b's six alone, all in the low mode: sd
    0.0013.)
  - Taken as modes: a run is high with p = 5/12 = 0.42, and the modes are 0.058 m apart. With no
    rock effect, the rule fails only when the rocks have 3 more high runs than *rough_none*, so
    the chance of a false fail at 3 runs a side is 0.42^3 x 0.58^3 = 1.4 % (0.08 % at 5 a side).
  - So three runs a side stay. The rough road's own spread is not known before the runs. If
    *rough_none*'s three p95s have an sd over 0.030 m, the widest seen on the smooth road, the
    pairing is reported as inconclusive rather than judged, and two more runs a side follow
    (5 against 5).
- **Issue 144 in these runs (133; before the runs).** A run counts only with `wait_missed` 0: any
  tile still not ready after a frame's 2 s wait leaves that frame pace-dependent. The landed code
  logs each such tile as a WARN ("issue 144: ... not ready"), so each run's count is read from the
  world server's log. The frame waits over 50 ms are not logged by the landed code (it keeps
  `wait_ms` in memory only), so they are not recorded in these runs (133: they belong to issue 147's
  own measure, and its branch carries the WARN that logs them). The tick p95 stays reported, not judged. Issue 147 (the look-ahead's prefetch) is not
  in these runs, so their ticks include its waits.

#### C6d's result (2026-11-24, 118, GPU0)

*Annotated 2026-11-25 (issue 158): these runs had the road layer's second grade force. One rerun
a side on the fix (a41f92c7) moved none of the absolutes below measurably (pose error p95 within
0.0005 m, NVTL p05 within 0.001, no false stops, NDT 3 / 4); they stand. Issue 158's doc has the
runs.*

Six runs, interleaved r1, n1, r2, n2, r3, n3 from 19:52 to 20:38, after GPU0 had been held by
another user's jobs from 17:21 to about 19:42 (the quiet rule waited; nothing foreign was on
GPU0 during the six, by the GPU log every 15 s). Every run exited 0 and passed the runner's
provenance and process checks: the bridge from `gate-c5c`'s install, provenance
`41da7f84...+dirty`. 41da7f84's tree is main 35127469's (no diff), and the "dirty" is
two `Cargo.lock` files the colcon build extends with `[[patch.unused]]` entries
(`scensim_carla_world`, `scensim_world_protocol`), no code; C6b's runs carry the same.
Each run drove 1.47 km of haruna_down.

| run | map | verdict | pose error p95, m | NVTL p05 | wait_missed | false stops a km | NDT iterations p50 / p95 | tick p50 / p95, ms |
|---|---|---|---|---|---|---|---|---|
| r1 | rough_rocks | passed | 0.1245 | 3.119 | 0 | 0 | 3 / 4 | 50.56 / 243.43 |
| n1 | rough_none | passed | 0.1240 | 3.118 | 0 | 0 | 3 / 4 | 49.27 / 112.53 |
| r2 | rough_rocks | passed | 0.1229 | 3.119 | 0 | 0 | 3 / 4 | 50.06 / 91.44 |
| n2 | rough_none | passed | 0.1241 | 3.119 | 0 | 0 | 3 / 4 | 49.04 / 80.96 |
| r3 | rough_rocks | passed | 0.1240 | 3.117 | 0 | 0 | 3 / 4 | 50.26 / 90.77 |
| n3 | rough_none | passed | 0.1224 | 3.119 | 0 | 0 | 2 / 4 | 49.78 / 131.69 |

All six count: `wait_missed` (issue 144's "not ready" WARN lines in the world server's log,
`logs/simulator/console.log`) is 0 in each.

**The judged rule: the rocks pass.** *rough_rocks*' mean pose error p95 is 0.1238 m against
*rough_none*'s 0.1235 m, a rise of 0.0003 m against the bar of 0.05 m. No run failed its scenario
or NVTL p05 2.5. *rough_none*'s three p95s have an sd of 0.0009 m, far under 0.030 m, so the
pairing is judged, not inconclusive.

**What the pass is worth (133).** *rough_none* equals the smooth road: its pose error p95
(0.1235 m mean) is C6b's smooth low mode (0.1229 to 0.1263 m), and its NVTL p05 (3.12) is
smooth's. The roughness as built does not reach localization at all, so C6d shows that the rocks
do no harm on a road whose roughness does nothing either. The rule passed on a test with little
leverage. A rougher map, or one with rocks in the car's path, is what would test it; that is a
proposal for later, not a run now.

**118's predictions against the result:**

- Every run passes haruna_down, NVTL p05 at least 2.5: **held**. "About 3.0, a little under
  smooth's 3.12": **failed**; it is 3.117 to 3.119, smooth's.
- *rough_none*'s mean pose error p95 0.13 to 0.20 m: **failed**; 0.1235 m, smooth's low mode.
  The body's pitch and roll on the washboard and potholes did not reach the scan's pose.
- The rocks within 0.03 m of *rough_none*: **held** (+0.0003 m).
- False stops 0 a km on both: **held** (0 in all six).
- Detection range mostly not measurable: **held**, and not measurable in all six. The runs
  passed within 2 m of 118 or 119 rocks (*rough_rocks*) and 17 potholes (both); about 19,000
  objects were published a run, none within 1 m of any of them.
- NDT iterations, p50 the same within 1, p95 within 2: **held** (p50 3, 3, 3 against 3, 3, 2;
  p95 4 in all).
- World server tick p50 about 50 to 55 ms on both: **held** for *rough_rocks* (50.1 to 50.6),
  just under on *rough_none* (49.0 to 49.8).
- Tick p95 up to about 4 ms higher on *rough_rocks*: **failed**, or not readable. *rough_rocks*
  243.4, 91.4, 90.8 (r1, the series' first run, carries the 243); *rough_none* 112.5, 81.0,
  131.7. The tick is reported, not judged. n3 (20:31 to 20:38) overlapped another session's
  training job on GPU1 that began at 20:31 with CPU data loaders (about 35 GiB of RAM and several
  cores). The quiet rule covers GPU0, so n3 counts, but its tick ran beside that load.

**A finding beside the verdict: issue 152.** In each *rough_rocks* run the world server logged
10 or 11 of issue 123's self-check errors, a rock touching the base road within its first second
awake, and 0 of issue 145's intake WARNs. They are the same pool rocks at the same places in
each run (s about 409, 621 to 625, 1179 to 1227 and 1333 to 1336 m along the drive), meeting
`/World/env/Road`, `/World/env/Terrain` or a detail collision tile under `/World/RoadCollision`.
*rough_none* has none. The world server also logged omni.physx's "Collisions are supported
currently only in one collision group" 770 times in each *rough_rocks* run, at the step after the
768-prim rock pool is made, against 2 in every *rough_none* run and in each of C6b's eleven live Haruna runs. The rocks
are off the carriageway and the pose error is unchanged, so the contacts cannot have moved the
judged numbers; the cause is issue 152's.

Record: NAS "2026-11-24 086 C6d Haruna rough (118)": the six run directories, the runner
(`run_one.sh`, `run_all.sh`, `times.txt`), the GPU log over the runs, `c6d_extras.py` and its
output (`extras.jsonl`), and issue 152's `where.py`.

#### C6e's spec: R7's remainder (written 2026-11-25, before any run; C6e1 to C6e3 approved by 133 the same day, C6e4 a proposal)

066 R7 asks for four things. The first is motion BVH on for rough-road runs, with its render
cost measured. The second is the lidar mount following the chassis. The third is
`scan_ground_filter` on the fixtures: no false obstacles over washboard and ruts, and rocks
passed as ground. The fourth is NDT on rough tiles. It measures the false-stop rate, the rock
and pothole detection range, and NDT's iterations. R3 left R7 one check more: whether Isaac's
RTX lidar reads the detail's render mesh within 5 mm.

C6d covered three of these on Haruna: the lidar following the body, the ground filter being in
the pipeline, and NDT and the false stops on rough tiles. Its pass had little leverage. These
are not covered yet:

- motion BVH (issue 138);
- the ground filter on the fixtures;
- a detection range: none was measurable in C6d, because no rock or pothole was in the path;
- R3's 5 mm check.

**Two findings from C6d's records, made offline while writing this.** They are amendments to
C6d's result, made after it (`/mnt/renegade/aeon/isaac-ex/c6e/attitude.py`, on the runs' truth
traces, `ego.csv` at 20 Hz, above 2 m/s).

- **haruna_down drives at 16 km/h, not 45-50.** n1's truth trace has a speed p50 of 4.46 m/s
  and a maximum of 4.88. The spec's figure of 45-50 km/h for the washboard's place was wrong.
  At 4.5 m/s the washboard's 0.7 m pitch is met at 6.4 Hz, under the corner's 10-15 Hz hop
  (C6c1), and the class C roughness's wavelengths of 0.35 to 90 m are met at 0.05 to 13 Hz.
- **The body's motion did reach the lidar's pose.** Here is *rough_none* (n1, n2) against C6b's
  smooth *none* (its last two runs):

  | | roll's deviation from its 1 s mean, rms | pitch's, rms | roll rate rms / p99 | pitch rate rms / p99 |
  |---|---|---|---|---|
  | rough_none | 0.203 deg | 0.131 deg | 1.35 / 3.70 deg/s | 1.77 / 5.19 to 5.33 deg/s |
  | smooth none | 0.011 to 0.012 deg | 0.049 deg | 0.17 / 0.51 deg/s | 0.15 / 0.52 to 0.55 deg/s |

  C6d's line "the body's pitch and roll on the washboard and potholes did not reach the scan's
  pose" is wrong as written. The rough road moved the body 10 to 18 times as much, the lidar
  follows the body (C6d's sensor check), and NDT's pose error stayed the same. *Hypothesis:*
  NDT tracks a 0.2 deg roll at 16 km/h scan by scan, so roughness at this speed costs
  localization nothing. The trace is at 20 Hz, so it shows nothing above 10 Hz.

Four steps follow, C6e1 to C6e3 for R7 and C6e4 as a proposal. Every run is on 118's GPU0. The
runs are not timing runs, so they may share GPU0 under codec 118's standing OK, except C6e2,
which is a timing run under the full quiet rule. Each step's predictions are below, before its
runs. A step's own details (scripts, packages) are added to its section before it runs.

- **C6e1. The lidar reads the road (R3's check; no Autoware).**
  - **Setup.** fixture_c6a (R0's cleats of 5, 10 and 15 cm, the 8 cm pothole, 30 m of
    washboard, on a 640 m straight with no roughness), with its `road_detail.yaml` in the map
    directory so the world server builds the layer (C5d2's lesson). aib's car stands still, 10 m
    before each fixture and once on flat road. One second of the lidar's cloud is taken at each
    stop.
  - **Measure.** Each return on the road surface is put into the map frame by the truth pose
    and the mount, and compared with the road layer's height function at its (x, y): the
    function the render mesh is built from. The output is the height error's median and p95 in
    the range bands 5-10, 10-20, 20-40 and 40-80 m, and the cleats' faces and the pothole's far
    edge as they appear in the cloud.
  - **Predictions (before any run):**
    - The median |dz| is 5 mm or less at 5-20 m, and the p95 is 10 mm or less. *Hypothesis:* the
      RTX lidar has no range noise of its own; if aib's lidar profile adds noise, its sd is
      reported and the bound applies to the median only.
    - At 40-80 m the returns are the world's own ground, not the detail: the render mesh exists
      only within `MeshStream`'s 40 m reach. On washboard beyond 40 m, |dz| is then about the
      washboard's own amplitude (up to 20 mm), not under 5 mm.
    - Each cleat shows as a step at its station within 0.1 m, with returns on its near face. The
      pothole's floor is seen only within about 10 m. *Hypothesis, from the geometry:* the lidar
      at about 1.9 m looks into a 0.5 m long hole at a grazing angle.
    - *Amended before any run (118, 2026-11-25, from reading the code while writing C6e1's
      script):* the pothole's floor is not seen at all. `MeshStream` draws the detail as its own
      mesh, base plus detail (`Detail.surface_tile`), and the world's own road mesh under it stays
      visible. Only the collision copy of the detail is hidden (`rock_layer`). So wherever the
      detail is below the base road, the lidar meets the base road first: the pothole, the ruts
      and the lower half of the zero-mean roughness. It sees max(base, base + detail). The
      washboard (0 to +20 mm) and the cleats are above the base and are seen. Predicted: over the
      pothole, returns at the base road's height (|dz to base| at most 5 mm, dz to the detail
      about +80 mm). If this holds, it is a finding for 133: on C6d's Haruna the lidar saw no
      rut, no pothole and half the roughness. C6e3's pothole would then test nothing about the
      ground filter.
- **C6e1's result (2026-11-25, 118, GPU0, 08:14 to 08:17; non-timing).** One run, exit 0, siw
  7af1b0c and aib 4e8d684 (scensim main c8ca43e0's pins), `c6e1_lidar.py` in
  `/mnt/renegade/aeon/isaac-ex/c6e`. aib's Model 3 lidar (OS1, `OS1_REV7_128ch20hz1024res`) stood
  at six stops on fixture_c6a, 20 revolutions each, with 70,000 to 310,000 returns a band on the
  road.
  - **Deviation from the spec, stated with the result:** the script set `MeshStream`'s reach to
    100 m, not the world server's 40 m. So the 40-80 m band shows the detail too, and the
    prediction about it was not tested.
  - **The returns are 36.2 mm below the road everywhere.** The median dz is -36.22 mm on every
    stop and in every band, with no spread. This is a constant offset, not noise. 94 % of the
    returns are at -36.22 mm and 6 % at -30.2 mm (on the carriageway, at any range; not
    explained).
    - The render mesh's own heights equal the truth (0.000 mm over three tiles,
      `meshcheck.py`, offline), so the offset is in the lidar's points, not in the road.
    - *Hypothesis:* Isaac's OS1 profile reports points from its emitter, 36.18 mm above the
      prim's origin (Ouster's own lidar-to-sensor offset), while aib's mount puts the prim
      origin where the rig's `top` frame is. If so, the clouds aib publishes are 36 mm low in
      their own frame, a constant that NDT and the ground filter absorb. That is a candidate
      issue for aib, not for the road layer.
  - **With the offset taken out, the lidar reads the detail exactly.** Over the 5, 10 and 15 cm
    cleats (9.1 to 10.8 m away) every return is at the cleat's top: dz to the detail is -36.22
    mm, the offset alone. Over the washboard (9 to 38 m) the median dz to the detail is -36.21 mm
    and the p95 is 36.26 mm, so the waves are read within 0.05 mm of the offset.
  - **The pothole is not seen** (540 returns at 9.1 to 9.4 m): every return over it is at the
    base road, dz to the base -36.22 mm and to the detail +43.78 mm (80 mm less the offset).
  - **118's predictions against it:**
    - Median |dz| at most 5 mm at 5-20 m and p95 at most 10 mm: **failed** as written, 36.2 mm
      in both. Without the constant offset the rest is under 0.1 mm, so the RTX lidar has no
      range noise here (the hypothesis held).
    - 40-80 m shows the world's ground, not the detail: **not tested** (the deviation above).
    - The cleats as steps with returns on their tops: **held**. The returns at their near faces
      were not separated out.
    - The pothole's floor seen within about 10 m: **failed**. Its amendment, made before the run
      (the floor not seen at all, returns at the base road): **held**.
  - **What follows.** On every road-layer world, the lidar sees max(base, base + detail): the
    potholes, the ruts and the lower half of the roughness are invisible to it, as they were in
    C6d's Haruna. C6e3's pothole therefore tests nothing about the ground filter, and its run
    states that. Whether the render mesh should hide the base road under it (or cut the holes
    into it) is a question for 133, as a candidate issue beside the 36 mm offset.
- **C6e2. Motion BVH's cost (issue 138; a timing run).**
  - **Setup.** smooth Haruna, haruna_down with Autoware: the C6b budget's package, because the
    RTX lidar's render is what the setting changes. Motion BVH off against on, by issue 138's
    no-code route: `ISAAC_KIT_ARGS` with `--/renderer/raytracingMotion/enabled=true` and the
    masking settings, read back from Kit's log in each "on" run. Three runs a side, interleaved,
    under the full quiet rule.
  - **Measure.** The world server's tick p50 and p95, and the pose error p95 and NVTL p05 as
    reported values.
  - **Predictions (before any run):**
    - Tick p50 is 0.5 to 3 ms higher with it on. *Hypothesis:* one BVH refit a frame for the
      moving prims; the scene has few, the ego and the rocks.
    - The pose error and NVTL are unchanged within C6b's run-to-run spread (C6d's sd of the
      difference, 0.0245 m, for p95). The ego's own motion is already de-skewed, and nothing
      else moves.
  - **As built (before any run).** C6b's budget package `isaac_c6b_haruna_none` in its testbench
    workspace (`/var/tmp/aeon/tb-c6b`), over `gate-c5c`'s install at scensim main c8ca43e0.
    The runner is C6d's `run_one.sh` with its quiet rule, provenance and process checks
    (`/mnt/renegade/aeon/isaac-ex/c6e/c6e2/`), interleaved off, on, three of each, with its own
    15 s GPU log. "On" sets `ISAAC_KIT_ARGS` to SimulationApp's `enable_motion_bvh` settings in
    Isaac 6.2 (`--/renderer/raytracingMotion/enabled=true`, `enableHydraEngineMasking=true`,
    `enabledForHydraEngines='0'`). Each run is refused unless the live world server's
    environment carries them ("on") or lacks them ("off"). The world server appends
    `ISAAC_KIT_ARGS` to its Kit arguments (`world_server.py`).
  - **Decision (133, 2026-11-25, before any run).** Motion BVH is on for C6e3 if the tick p50
    rises by 5 ms or less (R4's budget per feature), measured under the full quiet rule;
    otherwise it stays off, and the C6e3 runs state it.
- **C6e2's result (2026-11-25, 118, GPU0, 08:31 to 09:20; a timing run under the full quiet
  rule).** Six runs, interleaved f1, o1, f2, o2, f3, o3. Every run passed haruna_down, exit 0,
  and passed the runner's checks: the bridge from `gate-c5c`'s install, provenance
  `c8ca43e0...+dirty` (Cargo.lock only), and the world server's `ISAAC_KIT_ARGS` with or
  without the motion settings as its side required. Kit's own log of o1 shows them on its
  command line. The 15 s GPU log shows no foreign process on GPU0 during the series.
  - **A false start, recorded:** the first f1 and o1 (08:31:08 and 08:31:19) were refused by
    `scensim run`, because the testbench had been built over an older scensim install
    (ee643c0b). It was rebuilt over c8ca43e0 and the series restarted at 08:31:40.

  | run | motion BVH | tick p50 / p95 / max, ms | pose error p95, m | NVTL p05 | along / across, m |
  |---|---|---|---|---|---|
  | f1 | off | 47.95 / 65.52 / 179.9 | 0.1189 | 3.119 | +0.007 / -0.066 |
  | o1 | on | 49.02 / 135.83 / 270.6 | 0.1877 | 3.119 | +0.109 / -0.071 |
  | f2 | off | 48.82 / 66.42 / 156.1 | 0.1177 | 3.119 | +0.007 / -0.065 |
  | o2 | on | 48.57 / 64.93 / 162.3 | 0.1888 | 3.120 | +0.108 / -0.071 |
  | f3 | off | 48.51 / 66.75 / 145.6 | 0.1196 | 3.120 | +0.007 / -0.067 |
  | o3 | on | 48.70 / 66.19 / 159.0 | 0.1907 | 3.119 | +0.107 / -0.070 |

  "Along / across": the median of localization's position less the truth's, along and across
  the truth's heading, above 1 m/s (`c6e2/along.py`, offline; positive along means
  localization ahead of the car).
  - **The cost.** The tick p50 is 0.33 ms higher with motion BVH on (48.76 against 48.43 mean).
    The p95 is the same but for o1's 135.8 ms, the series' first "on" run.
  - **Localization is not unchanged.** Every "on" run puts localization 0.107 to 0.109 m
    ahead of the car, against 0.007 m with it off, and the pose error p95 rises from 0.118-0.120
    to 0.188-0.191 m (+0.070 m mean, beyond C6d's 0.049 m bar). Across the track it is the same
    on both sides (-0.066 to -0.071 m). NVTL p05 is unchanged.
    - *Hypothesis:* 0.108 m at 4.5 m/s is 24 ms, about half of a 50 ms revolution. aib de-skews
      each point along the sensor's own track on the assumption that the render saw the whole
      revolution from one pose (`Lidar._msg`, `motion_distort`). With motion BVH on, the RTX
      lidar may already render each point from the moving sensor, so the de-skew moves the
      points a second time, by the motion since the revolution's reference. NDT then puts the
      car ahead by about half a revolution's travel.
  - **118's predictions against it:**
    - Tick p50 0.5 to 3 ms higher: **failed**, 0.33 ms (lower than predicted).
    - The pose error and NVTL unchanged within C6b's spread: **failed** for the pose error
      (+0.070 m, every "on" run in the high group and every "off" run in the low group). It
      **held** for NVTL.
  - **The decision's rule** (motion BVH on for C6e3 if the tick p50 rises by 5 ms or less) is
    met on cost, but the rule did not foresee a change in localization. Motion BVH stays
    **off** for C6e3 until 133 decides, since aib's de-skew and motion BVH together move
    localization by 0.1 m.
  - **Beside it, not new:** a -0.066 m across-track bias in every run, both sides. It is about
    half of the off side's pose error p95. Its cause is not known (the lidar's lateral mount,
    the map, or the truth trace's origin).
  - **Note on the earlier modes:** Haruna's pose error p95 has been bimodal, about 0.12 or about
    0.18 m (C6d's rule). Here the split follows motion BVH exactly. Earlier runs were all
    without it (issue 138), so their high mode had another cause; this series does not explain
    it. (133: motion BVH explains this split; the earlier one's cause is still open.)
  - **Issue 169** (133): the de-skew on top of motion BVH. Motion BVH stays off for C6e3.
- **C6e3. The ground filter and detection on the fixtures (R7's fixtures).**
  - **Setup.** Autoware on two fixture courses, built with their Autoware maps as C5d's fixture
    was. fixture_c6a has the cleats, the pothole and the washboard. fixture_c6b has rocks on the
    carriageway: 15 cm static at s 100 m, 15 cm loose at 200, 8 cm loose at 300 (the 8 and 15 cm
    in the left wheel track), and a 35 cm boulder in the lane's middle at 400. Each is driven
    down the course by one scenario, twice. The speed driven is read from the truth trace.
  - **Measure, per fixture:**
    - the perception objects (`/perception/object_recognition/objects`) within 1 m of it: the
      frames and the range at which one is first seen;
    - the non-ground points (`/perception/obstacle_segmentation/pointcloud`) within 1 m of it,
      the largest count a frame;
    - the ego's stops within 30 m before it (under 1 m/s for over 2 s), which counts a stop
      Autoware makes on points without any object;
    - whether the ego drove over the fixture or around it.
  - **The ground filter's thresholds**, from Autoware 1.5.0's `ground_segmentation.param.yaml`:
    `non_ground_height_threshold` 0.20 m, `split_height_distance` 0.20 m, a global slope of 10
    deg, a local slope of 13 deg, a 0.1 m grid, and elevation grid mode. The profile's
    perception launch passes `autoware_launch`'s
    `config/perception/obstacle_segmentation/ground_segmentation/ground_segmentation.param.yaml`
    (`obstacle_segmentation_ground_segmentation_param_path`), which has the same values,
    checked while writing this.
  - **Predictions (before any run):**
    - Washboard, pothole and the 5 cm cleat give no non-ground points, no object and no stop.
    - The 10 and 15 cm cleats are ground: no object and no stop. This is my least sure
      prediction. *Hypothesis:* both are under the 0.20 m thresholds, but a vertical face fails
      the 13 deg local slope, and the filter may still mark the face's points non-ground.
    - The 8 and 15 cm rocks are passed as ground (under 0.20 m): no object, and the ego drives
      over them. This is 066 R7's "rocks passed as ground".
    - *Amended before any run (133, 2026-11-25):* passing a rock as ground is not benign. The
      threshold of 0.20 m is Autoware's choice, and by design it lets objects up to 20 cm
      through. A Model 3's ground clearance is about 14 cm, so a 15 cm rock between the
      wheels may strike the underbody. For each rock the run records where it passed (between
      the wheels or under one, from the truth trace and the rock's place) and any contact with
      the chassis (the skid plate's and the body's contacts in the world server's log). A rock
      driven over is judged as a finding, not as a pass.
    - The 35 cm boulder is non-ground and an object, and the ego stops before it. It is first
      seen at 32 m at most, issue 143's rock reach, not the lidar's own range. If its first
      range equals the reach, the reach is the limit; rocks the sensors see beyond it are 066
      R4's leftover for R7 and a code item for 133's decision.
    - False stops: 0 over the cleats, the pothole and the washboard.
  - **Judged (proposed):** R7's "false obstacles over washboard and ruts" as no stop and no
    object over the washboard and the pothole in both runs. Everything else is reported.
  - **Amended before any run (118, 2026-11-25, after issue 168 landed at main 0291abb3; no C6e3
    result exists; 133 approved it the same day).** One prediction changes (the pothole), and the
    step's details are added.
    - *The pothole is now seen.* Since 168 the world's road render sits under the detail
      (fixture_c6a's `base_drop` 0.080 m, drawn 0.090 m), so the lidar meets the pothole's floor.
      The line above ("C6e3's pothole tests nothing", from C6e1) no longer holds, and C6e3's
      pothole is a real test. Predicted: the 8 cm pothole is ground, with no non-ground points, no
      object and no stop. *Hypothesis:* its far rim is a wall about 8 cm high, facing the lidar,
      and like the cleats' faces it may fail the 13 deg local slope. So this is my second least
      sure prediction, after the 10 and 15 cm cleats.
    - *The ruts.* Neither fixture has ruts. R7's "false obstacles over washboard and ruts" is
      judged on the washboard and the pothole only, as the proposed rule above says. The ruts are
      left for a later step on a course that has them.
    - *The car.* The fixtures' scenarios (`fixture_c6a_down.xosc`, `fixture_c6b_down.xosc`) name
      `drift_mustang`. C6e3 runs copies naming `tesla_model3`, Autoware's car (as C5d's
      `isaac_c5d_fixture` did). The route is unchanged: from x 20 m to x 610 m (c6a) and to
      x 490 m (c6b), at y 1.62 m.
    - *The road detail's place.* Both fixtures keep `road_detail.yaml` in `course/`, which the
      world server does not read (it reads `<map dir>/road_detail.yaml`). C6a to C6e1 ran
      through `fixture_drive` or their own scripts, which read it there. C6e3 runs on
      hard-linked copies of the two maps, under `isaac-ex/c6e/maps/`, each with its own
      `road_detail.yaml` and `section.npz` at the top. fixture_c6b gets its `base_drop` from the
      CLI (`python -m scensim_isaac_world.base_drop <map> --write`) before the runs. Each run
      must log the world server's road line (the corridor's features, and the 168 line naming
      `/World/env/Road` and the drop), and the runner refuses a run without it. The file's place
      is issue 177 (the fix planned later).
    - *The chassis contacts (133's decision, 2026-11-25, before any run).* 133's amendment asks
      for the skid plate's and the body's contacts from the world server's log. The world server
      logs none (issue 176). C6b's plate strikes came from `fixture_drive`'s own contact report,
      which a scenario run does not use. No code comes before C6e3. A rock's contact is inferred
      from the truth trace: where the rock passed (between the wheels or under one, from the
      trace and the rock's place) and the body's height and pitch at the rock against the 10 m
      before it. Every such row and the verdict say "inferred, not measured", and no judged check
      rests on one; they are context only. A rock between the wheels taller than the clearance is
      recorded as "a strike likely, not measured". The world server's contact report is issue 176,
      planned after C6e3.
    - *Recording.* Each run records, beside C6d's topics,
      `/perception/obstacle_segmentation/pointcloud` (the non-ground points; about 1 to 2 GB a
      run expected, on the NVMe log root, 224 GB free when written). The size of each run's
      record is written into its result.
    - *Workspace.* scensim main 0291abb3 built in its own worktree (`/mnt/renegade/aeon/ws-c6e3`,
      `env -i just build`), the testbench `/var/tmp/aeon/tb-c6e3` built over its install with
      `--symlink-install`, two packages (`isaac_c6e3_c6a`, `isaac_c6e3_c6b`). Each run is
      checked as 168's were: the live bridge's executable and the world server's command line
      under the worktree's install, and result.json's provenance at 0291abb3's tree.
    - *Order.* c6a, c6b, c6a, c6b, on GPU0, non-timing (shared GPU0 allowed; codec 118 told of
      the start and end). Motion BVH is off (issue 169).
    - *Measure.* `isaac-ex/c6e/c6e3/measure.py`, C6d's `c6d_extras.py` extended to the measures
      above, per fixture and run.
- **C6e3's result (2026-11-25, 118, GPU0, 16:19:24 to 16:47:48; non-timing, codec 118 told).**
  Four runs: a1, b1, a2, b2 (a: fixture_c6a, b: fixture_c6b). Each was built at scensim main
  0291abb3 (siw 4706ff9) in `ws-c6e3`. Each passed the runner's checks: the live bridge and
  world server under its install; result.json's provenance 0291abb3+dirty, with Cargo.lock
  files only; the console's road-layer line for the copy's `road_detail.yaml`; and 168's line
  (`/World/env/Road` drawn 0.090 m on c6a, 0.010 m on c6b). Motion BVH was off. Measured by
  `isaac-ex/c6e/c6e3/measure.py` (`a1.json` to `b2.json`). Every contact below is inferred,
  not measured (issue 176).
  - *Amendments to the measure, made after a result (labelled).* After a1, before judging its
    counts: bare-road control bands, the cleat's band's size, at x 150, 250, 350 and 450 m.
    After b1: a rock's height is taken above the road under it, not above the base (the crown
    falls 0.0485 m at v 2.425). The car's place at a fixture is taken when its mid-wheelbase
    reaches it, or at its stop if it stops first.
  - *The runs.*

    | run | verdict | pose error p95 | NVTL p05 | speed p50 | reached x | record |
    |---|---|---|---|---|---|---|
    | a1 | passed | 0.22 m | 3.28 | 4.18 m/s | 605 m (the goal) | 5.2 MB |
    | a2 | passed | 0.46 m | 3.28 | 4.18 m/s | 605 m (the goal) | 5.3 MB |
    | b1 | FAILED (timeout, 600 s) | 1.70 m | 3.14 | 4.17 m/s | 99.7 m | 21.2 MB |
    | b2 | FAILED (timeout, 600 s) | 0.91 m | 3.28 | 4.18 m/s | 397.0 m | 22.0 MB |

    The record sizes are far under the 1 to 2 GB expected: the non-ground cloud is small on
    these roads. The run directories are 12 MB (c6a) and 51 to 53 MB (c6b).
  - *fixture_c6a (a1 / a2).* No object and no stop at any fixture in either run. The most
    non-ground points in one frame: the 5 cm cleat 3 / 4, the 10 cm cleat 6 / 7, the 15 cm
    cleat 17 / 15, the pothole 0 / 0, the washboard 2 / 5. The bare-road controls: 1 to 3 / 1
    to 7. The pothole passed under the left wheel (0.73 / 0.76 m from the car's centre).
  - *fixture_c6b.*

    | rock (top above the road under it) | b1 | b2 |
    |---|---|---|
    | 15 cm static, x 100 (0.150 m) | no object, no points; under the plate (0.28 m from the centre); struck, stopped dead, crept 570 s | no object, no points; under the plate (0.27 m); struck (4.17 to 3.26 m/s in one frame, then down to about 2.3 m/s), scraped over |
    | 15 cm loose, x 200 (0.150 m) | not reached | no object, no points; under the outer left tyre (0.90 m); body up 0.033 m |
    | 8 cm loose, x 300 (0.080 m) | not reached | no object, no points; under the left tyre (0.70 m); no body motion |
    | 35 cm static, x 400 (0.350 m) | not reached | non-ground points from 30.8 m (up to 135 a frame); an object only from 8.0 m (origin to rock, about 4.3 m from the bumper), 10 frames; braking from about x 390 at about 2.2 m/s^2; struck at 0.77 m/s, then crept and struck again for about 500 s, never holding a stop |

  - *The predictions.*
    - Washboard, pothole and the 5 cm cleat give no non-ground points: **FAILED as written** for
      the 5 cm cleat and the washboard. Beside it, the control reading (added after a1, before
      judging): both are at the bare-road floor. The pothole: **held**. No object and no stop
      at any of them: **held**.
    - The 10 and 15 cm cleats are ground (no object, no stop): **held**. The 15 cm cleat stands
      above the bare-road floor in points only (15 to 17 a frame). The hypothesis about the
      faces is not tested further.
    - The pothole, now seen (the amendment): ground, no object, no stop: **held**. Its far rim
      gave no non-ground points, so the rim hypothesis did not show.
    - The 8 and 15 cm rocks passed as ground (no object): **held**, all three rocks, every run
      that reached them. The ego drives over them: **FAILED**. b1 stopped dead on the 15 cm
      static rock and b2 got over it only by striking it, with the rock under the plate both
      times (issue 180). The 15 cm loose and the 8 cm loose went under a tyre in b2 and were
      driven over.
    - 133's amendment (a rock driven over is a finding): recorded per rock above; the static
      rock under the plate is issue 180.
    - The 35 cm boulder is non-ground and an object: **held**. It is first seen at 32 m at most:
      **held** for its points (30.8 m), and its object came at 8.0 m. The ego stops before it:
      **FAILED**: it struck it at 0.77 m/s and kept creeping into it.
    - False stops over the cleats, the pothole and the washboard: 0, **held**.
  - **Judged:** R7's "false obstacles over washboard and ruts", as no stop and no object over the
    washboard and the pothole in both runs: **held** (a1, a2). Neither fixture has ruts.
  - **Findings.** (1) Issue 180: a 15 cm rock is passed as ground and strikes the plate when it
    lies under it. It happened twice in two runs. (2) Issue 181: the boulder becomes an object
    only at 8 m, although its points show from 31 m, so the stack brakes too late. *Hypothesis,
    untested:* the clustering or shape stage drops a low, wide cluster until it is close.
    (3) Issue 182: after the strike, the ego creeps into the boulder again and again for about
    500 s instead of holding a stop. The MRM's emergency stop operated and cancelled 844 times,
    and no stop reason was recorded. (4) Autoware drove 0.27 to 0.28 m left of the lane's centre at x 100 in
    both b runs, and 0.04 to 0.08 m left at c6a's pothole.
  - **No c6b variant (133, 2026-11-25).** The variant starting past x 100, proposed after b1 so
    that the other rocks would be reached, is not needed: b2 got past x 100 and reached every
    rock. It takes the place of the variant's amendment.
- **C6e4. NDT with leverage (a proposal, brought to 133 after C6e3; 133, 2026-11-25).** haruna_down's 16 km/h is why
  C6d's roughness cost localization nothing (the hypothesis above). A pairing with leverage
  needs speed. The plan is a copy of *rough_none* and of smooth Haruna with the lanelets' speed
  limit raised, so that the ego cruises at about 40 km/h where the road allows, three runs a
  side, under C6d's rule.
  - *Prediction (before any run, a hypothesis):* the pose error p95 still rises by less than
    0.05 m.
  - If C6e1 finds that the lidar does not see the detail, C6e4 measures the body's motion
    alone, and its spec says so.

**Blockers found while writing this:** none that stop C6e1 to C6e3. Both fixture courses have
Autoware maps: C5d's fixture ran with Autoware (`isaac_c5d_fixture`). C6e1 needs a new script,
the cloud against the height function. C6e2 waits for a quiet GPU0. C6e4 needs a Haruna copy
with its speed limit raised, and whether haruna_down's 16 km/h comes from the speed limit or
from the planner is checked first.


Order: C1, C2 and C3 make the shared data; C4 and C5 are its first consumers, C5 after C3.
C6 follows C5 (rocks and wheel hop on the record's road). C7 can start after C2 on 0.9.16,
and on 1.0 after 083 step 5. C8 runs beside the others. C9 comes after C5 and C6. 069 E1 and E2 (Track B, unassigned) can start once
C3 has written Haruna's record. About 4-5 weeks of work to C5, which gives one road from the
record to Isaac, Autoware's maps and the planner.

#### C7's spec: CARLA as a second target for the surface record (written 2026-11-25, before any code or run; for 133's review)

C7 is 086's row: the CARLA world server reads the map's `surfaces.yaml` zones as friction
trigger boxes and takes `scensim.zone.<id>.*`, on 0.9.16 first, on 1.0 once 083 step 5 maps the
spec to Chaos. Since 2026-11-25 it also carries 092 K9f-a's two lines: the `ROAD_ZONES`
capability and the zones' state read back in a `RoadConditionReply`, one protocol change with
K9f-a's (below).

**What there is (read writing this spec).**

- The CARLA world server takes `SetRoadCondition` world-wide only
  (`backend/carla/road_condition.rs`): `frictionScaleFactor` times asphalt's wet factor
  (`WET_FRICTION`, the class table's numbers) becomes a factor on every vehicle's
  `WheelPhysicsControl::tire_friction`, set by `apply_physics_control` (which rebuilds the car's
  PhysX vehicle, so only when the tires are not already the road's), kept on each car after
  every spawn (0.9.16 puts a blueprint's tire friction back on live cars of it), and the wet
  look on the weather. Every `scensim.` property is refused ("the CARLA world server has no
  surface map").
- acb's physics check tolerates that factor: it reads the road's factor from wheel 0's
  friction over the spec file's and accepts the same factor on every wheel
  (`acb_bridge/src/vehicle_physics.rs`). A factor that differs between wheels would read as
  drift, and acb exits 4 after 20 frames (CLAUDE.md).
- A zone in `surfaces.yaml` is an id, a class (the class table's `mu` and `wet` factors), an
  optional wetness, water depth and soil, and a map-frame polygon (ROS frame; CARLA's is the
  Y-flip). CARLA's towns have no ground labels per wheel, so outside the zones the road stays
  asphalt, as today.
- CARLA's own friction trigger (`static.trigger.friction`: `friction`, `extent_x/y/z`, a
  transform) is the native way to change tyre friction over an area. What it does to a
  vehicle on 0.9.16 (every wheel or the wheels inside, its value absolute or a scale, what
  happens on leaving, whether `physics_control` reads it) is not documented well enough to
  build on; P0 measures it first.

**The protocol: 092 K9f-a's, as written there** (243, 28574f29 on 092-k9e; *amended 2026-11-25, aca14a95: a separate `ROAD_CONDITION_APPLIED = 14` gates the reply, see C7 on 0.9.16 below*): `CAPABILITY_ROAD_ZONES
= 13` (needs `ROAD_CONDITION`), `ZoneApplied {surface_class, wetness, optional water_depth,
mu}`, `RoadConditionReply {friction_scale_factor, wetness, map<string, ZoneApplied> zones}` in
`Reply`'s oneof at 12, no `PROTOCOL_VERSION` bump. Whichever of K9f-a and C7 lands first adds it
as written. C7's side: the CARLA server declares `ROAD_ZONES` once its boxes take the zone
fields, and answers every `SetRoadCondition` with a reply read back from CARLA (each named
zone's class and wetness as its boxes hold them, its `mu` from the box's friction over the
car's own tyre friction times the reference class's mu; `water_depth` unset, C7 models no
fords; a zone's water depth asked for is refused by name).

**The steps.**

- **P0, the trigger measured** (a probe, CARLA 0.9.16, 118's own CARLA on port 2010, no Autoware,
  a script spawning the Model 3 with the spec's physics and driving it straight at 10 m/s over
  one trigger box 6 m long across the lane, then one under its left wheels only). Logged per
  tick: each wheel's `tire_friction` as `physics_control` reads it, the car's speed, yaw rate
  and deceleration under a fixed brake. Questions, each answered by the log: (a) does a wheel's
  friction change inside the box, and to what (the `friction` attribute absolute, or times the
  car's own); (b) all four wheels or only those inside; (c) back to the car's own on leaving,
  or to the blueprint's 3.5; (d) does `physics_control` read the trigger's value (acb's check
  would see it); (e) the cost a tick with 1 and 20 boxes. And, for the split-mu fallback, (f) an
  `apply_physics_control` setting the left wheels' friction while driving: the step in speed
  and yaw rate at the apply.
  118's predictions: (a) absolute; (b) all four, the trigger acting on the car's overlap, not
  per wheel; (c) back to the value the car had on entry; (d) yes; (e) no measurable cost at 20
  boxes; (f) a step under 0.05 m/s and 0.5 deg/s.
  *Added by 133, 2026-11-25, before P0 ran* (CLAUDE.md's 0.9.16 notes):
  (g) two Model 3s of one blueprint, one in a trigger box, then a per-wheel
  `apply_physics_control` on that one: does the other's tyre friction change? 0.9.16 shares a
  blueprint's tyre object among its cars (the last applied wins; the world server hands it to a
  decoy). 118's prediction: both leak, the trigger's value and the apply's both reaching the
  other car, since both write the shared tyre object. If either leaks, split-mu option (i) is
  out.
  (h) the apply's rebuild: the speed every tick around a mid-drive `apply_physics_control`, raw
  and with the velocity set back after it as the world server does (`apply_kept`). 118's
  prediction: raw, the speed falls to near 0 at the apply (the PhysX vehicle rebuilt at rest);
  with the velocity set back, a dip of one tick and under 0.05 m/s after it, which is what (f)
  above means.
- **C7a, zones as boxes** (code, after P0): the server finds the map's `surfaces.yaml` as the
  Isaac server does (the map directory or the project's state, `names`), turns each zone's
  polygon into oriented boxes (a rectangle within 1 cm is one box; otherwise strips along its
  principal axis, the boxes' area within 2 % of the polygon's, more than 32 boxes a zone
  refused by name), Y-flipped, and spawns a trigger per box at load, with the zone's class mu x
  wet factor x the condition's scale over the reference class's mu, times the ego's own tyre
  friction (if P0 (a) is absolute). `scensim.zone.<id>.<field>` (class, wetness, mu scale)
  replaces that zone's boxes. Back to the map's at `LoadWorld` and `Release`. acb's check: if
  P0 (b) and (d) hold, the trigger is a factor on every wheel at once, which acb already
  accepts; nothing changes in acb.
- **Split-mu** (the row's second check) depends on P0 (b). If the trigger acts on the whole
  car, a zone under one side's wheels cannot be one on CARLA with triggers. Two ways, for 133
  after P0, not chosen now: (i) per-wheel friction by `apply_physics_control` when a wheel's
  zone changes (a few applies per crossing; acb's check extended to a factor per wheel, an acb
  change; P0 (f) says whether an apply mid-drive disturbs the car), or (ii) zones narrower than
  the car's track refused on CARLA by name, and split-mu out of C7's check on CARLA, recorded.
- **C7b, the reply and the capability**: `RoadConditionReply` from the boxes (above), and
  `ROAD_ZONES` declared. Tests without CARLA: the polygon-to-box cut, the reply from a stand-in
  set of boxes, a refused field.
- **C7 on 1.0** after 083 step 5: P0 again on Chaos first (friction triggers on CARLA 1.0 are
  not assumed to exist or to behave the same).

**The acceptance (086's row, with K9f-a's lines), before any run:**

- On Town01, CARLA 0.9.16, the Model 3 under acb (Autoware or a fixed brake test): a wet zone
  (a class and wetness K9f-a's Isaac check also uses) lengthens the stopping distance from
  10 m/s, within 25 % of Isaac's for the same class and zone; and, if split-mu is kept on CARLA
  after P0, its yaw at the same brake within 25 % of Isaac's.
- `RoadConditionReply` lists each named zone's class, wetness and mu read back from the boxes,
  equal to the class table's numbers (mu within 1e-6); a mismatch is an error run (K9f-a's
  rule).
- `ROAD_ZONES` declared on CARLA once C7b lands; `scensim_world_check conformance` passes.
- CARLA's T3 suites unchanged on a map without zones (paired, the same host and port).
- 118's prediction: the wet zone within 15 % of Isaac's stopping distance (both scale the
  tyre's friction linearly in mu; the tyre models differ at the limit).

**P0's result (2026-11-25, 06:14 to 06:16, 118).** CARLA 0.9.16 on 118's port 2010 (GPU0,
offscreen, Town01; started and stopped by its process group; codec told), synchronous at 0.05 s,
`p0.py` (`/mnt/renegade/aeon/isaac-ex/c7p0`, its log `p0.jsonl`). Departure from the spec: the
cars ran the blueprint's physics, not the spec's (the questions are the trigger's and the
apply's; the blueprint's tyre friction is 3.5, as the spec's Model 3). A, the probe's car; B, a
Model 3 parked 40 m behind, never in a box.

| question | 118's prediction | measured | |
|---|---|---|---|
| (a) the trigger's value | absolute | every wheel reads 1.0 (the box's `friction`) from 3.5 | held |
| (b) which wheels | all four, by the car's overlap | all four, from the car's body touching the box (x 57.4 m for a box from 60 m); a box 1.2 m wide under the left track only gave all four 1.0 too | held |
| (c) on leaving | back to the value on entry | back to 3.5 (the car's own and the blueprint's are both 3.5 here, so which of the two is not settled) | not settled |
| (d) `physics_control` reads it | yes | yes (so acb's check would see it, as a factor on every wheel) | held |
| (e) cost | none measurable at 20 | tick p50 / p95 0.46 / 0.66 ms with 1 box, 0.56 / 0.91 ms with 20 | held |
| (g) the trigger on another car of the blueprint | leaks | **B read 1.0 on every wheel while A was in the box**, and 3.5 again after | held |
| (g) a per-wheel apply on another car | leaks | B stayed 3.5 on every wheel; A read [1.0, 3.5, 1.0, 3.5] (per wheel works) | **failed** |
| (h) the apply, raw | the speed near 0 at the apply | 10.1 to 0.0 m/s at the apply, and the car stays at 0 (coasting, no command) | held |
| (f, h) the apply, velocity set back | a dip of one tick, under 0.05 m/s; yaw rate under 0.5 deg/s | a step of about 0.17 m/s (mean 10.05 to 9.88), kept; the yaw rate alternating +-1.05 deg/s every tick from the apply on (the left wheels at 1.0) | **failed** |

What it means for C7:

- **CARLA's friction trigger cannot carry a zone.** It acts on the whole car, and its value
  reaches every car of the blueprint, in the box or not: a wet zone under one Model 3 would make
  every Model 3 in the world wet. Not only split-mu: the trigger is unusable for any zone in a
  world with two cars of one blueprint (an ego and a background AV of the same car, 092's
  seats).
- **A per-wheel `apply_physics_control` is per car and per wheel** (no leak to B), but it
  disturbs the car: raw, it stops it; with the velocity set back, a 0.17 m/s step and a yaw-rate
  chatter. An apply happens each time a wheel crosses a zone edge (four a zone, entering and
  leaving), so a crossing at speed costs a step and a chatter each time.
- So both of C7's mechanisms as planned fail a check. The options, for 133:
  (1) per-car friction by `apply_physics_control` (the world server's existing `apply_kept`,
  decoy and velocity restore) when the car's set of wheels on a zone changes, accepting the
  step, measured and stated; split-mu per wheel by the same apply, and acb's drift check taught a
  per-wheel factor (an acb change);
  (2) C7 on CARLA reduced to whole-world conditions (today's) with zones refused by name, and the
  zone checks on Isaac only, recorded as CARLA 0.9.16's limit; revisit on CARLA 1.0 (Chaos), whose
  P0 comes after 083 step 5;
  (3) P0b first: whether the step comes from the apply's rebuild or from the velocity restore
  (a restore with no apply, an apply with the angular velocity left alone), and whether the chatter
  is the friction split itself (an apply of equal friction on all four). 118's lean: (3) then (1)
  if the step is the restore's and small, else (2).

**P0b (133: option (3), before the run).** The same CARLA, car and cleanup; A coasting at 10 m/s
(the target velocity held to tick 40, then none), one change at tick 50, ticks 0 to 120 logged.
The step: A's mean speed over ticks 51 to 60 less its mean over 40 to 49, less R0's (the coast's
own loss); the chatter: the yaw rate's largest |value| over ticks 51 to 120. Arms:

- R0, no apply: the velocity and angular velocity set back alone (what the restore does);
- R1, an apply that changes nothing (every wheel 3.5), velocity and angular velocity set back:
  the rebuild alone;
- R2, every wheel 1.0, both set back: any change, no split (133);
- R3, the left wheels 1.0, the velocity set back, the angular velocity left alone;
- R4, the left wheels 1.0, both set back: P0's arm again, the control.

118's predictions: R0 no step (under 0.01 m/s) and no chatter (under 0.1 deg/s); R1 the step
P0 saw (0.15 to 0.2 m/s), no chatter: the step is the rebuild's, not the restore's; R2 the same
step, no chatter; R3 and R4 the same step and the chatter (about 1 deg/s), the split's. 133's
rule then: a kept step of 0.05 m/s or more puts C7 on option (2); under it with no chatter on R2,
option (1) for whole-car zones, split-mu out unless the chatter is shown to be the split's
physics. By these predictions, option (2).

**P0b's result (2026-11-25, 06:17 to 06:18, 118; the same CARLA, started and stopped by its
process group, codec told; the blueprint's physics, as P0; `p0b.py`, `p0b.jsonl`).** The step is
net of R0's (the coast's own loss over the same ticks, 0.030 m/s):

| arm | the change at tick 50 | step, m/s | chatter, deg/s |
|---|---|---|---|
| R0 | the velocities set back, no apply | 0.000 | 0.000 |
| R1 | an apply that changes nothing, both set back | 0.154 | 0.000 |
| R2 | every wheel 1.0, both set back | 0.143 | 0.000 |
| R3 | the left wheels 1.0, the velocity set back only | 0.148 | 1.085 |
| R4 | the left wheels 1.0, both set back | 0.148 | 1.086 |

- **Every prediction held.** The step is the apply's rebuild (R1, with nothing changed), not the
  restore (R0), and about the same whatever the friction; the chatter comes only with a split
  (R3, R4; none with an equal change, R2), and the angular velocity's restore does not cause it.
- **133's rule: option (2).** The kept step, 0.14 to 0.15 m/s, is over 0.05 m/s, so no apply per
  zone crossing. C7 on CARLA 0.9.16 stays whole-world (today's road condition), zones and their
  `scensim.zone.` properties refused by name, the zone checks on Isaac only, and this recorded as
  0.9.16's limit; C7 is revisited on CARLA 1.0 (Chaos) after 083 step 5, P0 first there. The
  chatter's nature (the split's physics, or a numerical oscillation: its sign alternates every
  tick, as a step-rate mode would) is not settled, and with option (2) it need not be.
- What C7 keeps on 0.9.16: the protocol's CARLA side for the world-wide part. Whether the CARLA
  server should declare `ROAD_ZONES` at all with no zones (a reply listing none) is 133's and 243's
  call; 118's proposal: not declared on 0.9.16, so K9f-a's checks see a server without zones and
  skip, as they do now.

**C7 on 0.9.16, as decided (133, 2026-11-25, option (2)), before any code.** No zones and no
`ROAD_ZONES` on CARLA 0.9.16. What C7 builds there:

- **The world-wide reply.** The CARLA server answers `SetRoadCondition` with a
  `RoadConditionReply` for the world-wide part, read back from CARLA, `zones` empty:
  `friction_scale_factor` from the ego's tyre friction over its own (`own_friction`, wheel 0 and
  every wheel the same, else refused as an error the bridge reports) divided by the wetness's
  asphalt factor, and `wetness` the level whose look (`WET_LOOK`: the weather's `wetness` and
  `precipitation_deposits`) `world.get_weather()` shows. With no ego, from any vehicle the
  condition was applied to; with none, the request's values, said so in the log. This closes
  095's "unverified" for CARLA's world-wide condition. The CARLA server declares
  `CAPABILITY_ROAD_CONDITION_APPLIED = 14` and not `ROAD_ZONES` (13): 092 K9f-a's protocol as
  amended 2026-11-25 (243, aca14a95 on 092-k9e, with 133's endorsement: the reply gated on 14,
  its zones on 13, which needs 14; the messages and `Reply` slot 12 unchanged; no version bump).
  Whichever of K9f-a and C7 lands first adds the proto text verbatim.
- **A refusal that names the limit.** A `scensim.zone.` property refused with: "CARLA 0.9.16
  cannot apply surface zones: its friction trigger acts on every car of a blueprint and a
  per-wheel physics apply steps the car 0.14 to 0.15 m/s (scensim roadmap 086 C7's P0 and P0b);
  zones are the Isaac world server's", replacing "has no surface map".
- **Tests without CARLA:** the read-back's arithmetic (factor and look to scale and wetness, every
  level, a mismatch between wheels refused), the refusal's text.
- **Acceptance, on 118's CARLA (port 2010), before any run:** for each wetness level at scale 1,
  and scale 0.8 at `wetWithPuddles`, `SetRoadCondition` then its reply: the reply's scale within
  1e-5 of the request's and its wetness the request's, both read back (a test that breaks the
  read-back, the ego's friction set by hand to another factor, gives a reply that differs).
  `scensim_world_check conformance` passes. 118's prediction: all equal (tyre friction is
  float32: 3.5 x 0.6 reads back to within 1e-6 of 2.1, so 1e-5 holds).

**C7 on 0.9.16: the result (2026-11-25, 118).** Code: scensim_world_protocol d1d65c3 (the
proto as 092 states it, `World::applied_road_condition` in both shells) and f2d9103
(`scensim_world_check conformance` reads the reply back at every wetness level and at 0.8 at
wetWithPuddles, and checks the road capabilities' needs); scensim_carla_world 7bbf50f (the
read-back, `ROAD_CONDITION_APPLIED`, the refusal naming the limit) and 4aeceff (below). Run: 118's
CARLA on port 2010 (GPU0; started and stopped by its process group; codec told), the CARLA world
server from that tree on port 5594, conformance with Town01's map (`isaac-ex/c7acc`).

- **The first run failed one check** (06:53): after a wet condition, dry at scale 1 read back
  scale 1.333 and wetWithPuddles. The tyre friction was right (1.0 = 1.333 x 0.75); the look was
  wet. A probe of CARLA's weather calls (06:54) showed set and get immediate, and this CARLA's
  Town01 boot weather already wetness 80 and deposits 40: the server's dry put back the weather
  from before the scenario, wet look and all. So the read-back caught a real fault, not a stale
  read. **Fixed** (4aeceff): once a scenario sets a road condition, its look (dry too) is the
  road's until `Initialize`.
- **The rerun** (06:55): conformance 30 passed, 0 failed. Every level read back, its scale within
  1e-5 of the request's (1.000000 at each level, 0.800000 at 0.8, 0.6999999 at 0.7) and its
  wetness the request's, from a spawned car (the server's fallback, "no vehicle the road has
  reached", never logged). 118's prediction (all equal, within 1e-5 through f32 friction):
  **held** on the rerun. The breaking test (a car's friction at another factor reads back that
  factor) is a unit test, not live.
- *Annotated 2026-11-25, after the result (133, 243's issue 171):* the 30 were read without a
  tick between the apply and the read-back (`CarlaBackend::applied_road_condition` reads the
  weather and `physics_control` straight after `update_environment`). 243's probe on CARLA
  0.9.16 found `get_weather` straight after `set_weather` returning the previous value in 2 of
  6 reads. So the 30/30 is to be rechecked under issue 161, whose fix reads back after a tick.
- *Rechecked under issue 161 (2026-11-25, 21:08, 118, after 161 landed at scensim main 3d334cf7):*
  conformance **33 passed, 0 failed** (2 skipped, as before: no `--slope`, and the autopilot),
  on 118's CARLA 0.9.16 (port 2010, GPU0, Epic), built clean in the gate checkout. That includes
  161's new checks, among them "the step after a road condition carries its read-back
  (READBACK_AFTER_STEP): read back 1 dry". Every wetness level read back as before (1.000000 at
  each level, 0.800000 at 0.8, 0.6999999 at 0.7). NAS: "2026-11-25 086 C7 conformance rerun after
  issue 161 (118)".
- `ROAD_ZONES` is not declared; a zone is refused, in the reply, naming the limit.
- **Who writes the wet look** (133's question; agreed with 243, 2026-11-25): CARLA's `wetness` and
  `precipitation_deposits` are the road condition's alone during a scenario, a dry one included
  (4aeceff). SetEnvironment and K9e's environment form cannot write them (their sky maps to
  cloudiness, precipitation, fog and the sun only), so a scenario's rain falls but does not wet the
  road, as OpenSCENARIO keeps `Weather.precipitation` and `RoadCondition.wetness` apart. The one
  other writer is a static knob's older `weather:` form (CARLA only), set before SSv2 starts: a
  knob value whose `weather:` names `wetness` or `precipitation_deposits` in a scenario with a
  RoadCondition anywhere is refused, in check and run, as two writers, by name (a `knobs.py` rule,
  243's, K9e; without a RoadCondition the knob's look stands, as before). It is in K9e's branch
  (243, `knobs.wet_look_problem`, the run and the testbench check, one test with the dry case),
  landing after C7.

**The hosts.** CARLA on 118 (its own CARLA on port 2010; issue 005 is Isaac's SimReady render on
118's driver, not CARLA's, so 118 runs C7's CARLA side, P0 included). The Isaac reference is
K9f-a's own Isaac Town01 run on 243's host for the same zone and class; if K9f-a's run cannot
match C7's case, 118's point-cloud Town01 (no SimReady render) runs it, non-timing.

### Open

- **The corner's damper** (C6c's spec): R2's two-way damper is assumed (Tesla publishes no
  curves). Its bump side halves the small cleats' body rise against R0's linear damper, and it
  damps the wheel hop at about 0.55 of critical. C6c1's "no hop peak in the chassis" holds for
  that damper only. A wheel hop's damping is commonly taken as lower than that; no source giving
  a typical value for the hop mode was found in writing this (the course notes found give 0.2-0.4
  for the body mode only, where the rig sits at 0.45, and remark that the hop peak is harder to
  control). Settled by a measured damper curve for the car or its class, or a ride measurement.
- **The cams on a box-edged cleat at speed** (C6c's spec): 60 kN on a 10 cm cleat at 20 m/s,
  2.5 times the rigid disc's. Settled by cleat test data at speed.
- **Load-sensitive friction, a candidate** (C6c2, 133, 2026-11-25): friction falling with
  load (Pacejka's load-sensitivity terms) would give grip loss on washboard, and would change
  every world's limit handling, so it needs a sourced coefficient and the user's decision as its
  own item.

- **The budget with two Autoware egos on Haruna** (C6b's two-ego line, which C6b measures with
  two cars without Autoware): when a two-ego Haruna scenario exists. Not built for C6b (133).

### Decisions (accepted by 133, 2026-11-20)

- **The class table in `scensim_world_protocol`** (C2): the alternative is to keep it in the
  Isaac world server and have the CARLA one read a copy. Decided: move it, one table.
- **069 E1, E2, E4 are Track B's** (the planner's side), as the record is the only thing they
  share: Track B, unassigned (085 has no active owner).
- **Dataset revisions** for Haruna and Tsukuba after C3 and C5: the user's to publish.
