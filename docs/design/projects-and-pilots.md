# Projects, Stacks, Runs and Pilots

How a user drives scensim without knowing its insides: a **project**
names what a use case needs; a long-lived **stack** brings up the simulator side and the
**pilots**; **runs** and **suites** go against it and leave **results** and **logs**; a
**seat** keeps stacks on one host apart. The phase that builds this is
[roadmap 076](../roadmap/076-assets-interface-and-docs-by-reader.md); the use-case study
behind it is in [076-study/](../roadmap/076-study/).

## Words

| Word | Means |
|---|---|
| project | a directory (a git repository or a ROS package) holding one use case |
| stack | the long-lived processes of a project on one seat: world server, bridge, relay, pilots |
| run | one scenario (one parameter set, one repetition) against a live stack, ending with a result |
| suite | many runs: a list, a directory, a parameter grid or distribution, repetitions |
| pilot | what drives one scenario entity: a vehicle side scensim starts, plus a driver |
| seat | one stack's share of a host: ROS domains, ports, web port, GPU |

## Ownership

| Fact | Owner |
|---|---|
| map, entities, their cars, which entities an external pilot drives | the scenario (`LogicFile`, `CatalogReference`, `Controller`) |
| which pilot drives an entity name | the project file, `pilots:` |
| which assets, at which versions | the project file `assets:`, pinned by `scensim.lock` |
| the simulator | the project file `simulator:`, overridable per stack |
| seats, GPUs, install paths, log and cache folders | the host settings (files, never exports) |

## Commands

All in the ament_python package `scensim`; the stack is a launch file in `scensim_launch`.

| Command | Does |
|---|---|
| `ros2 run scensim project new <dir> [--template <name>]` | writes a starter project |
| `ros2 run scensim project check [<dir>]` | validates the project against its scenarios and assets |
| `ros2 run scensim assets fetch\|list\|check` | assets into the cache, the lock, links into `assets/` |
| `ros2 run scensim seat take <n>\|auto`, `show`, `release`, `env <group>` | seats |
| `play_launch launch scensim_launch scensim.launch.xml [project:=] [seat:=] [simulator_start:=] ...` | the stack |
| `ros2 run scensim run <scenario.xosc\|suite.yaml> [--repeat N] [--shard i/n] [--resume] [--logs L] [--start-stack\|--stop-stack]` | runs and suites against the stack |
| `ros2 run scensim run --replay <run dir\|record> [--index i]` | a sample record again, the same values and seeds (below, "Sampled runs") |
| `ros2 run scensim runs list\|show\|why\|prune\|summary\|fidelity` | results and logs; `fidelity`: replays against their originals |

Exit codes (`run`, `project check`, `assets check`): 0 success, 1 a scenario failed or a
check found a problem, 2 an infrastructure error, 3 refused (wrong stack, missing asset,
bad input), 4 (`run` only) a debug run, whatever its verdict: a pilot with
`direct_localization` gave the autopilot the true pose, so the run is never an evaluation.

Every command finds its project as `project:=`/`--project`, else the working directory or the
nearest parent with `swb.yaml` (`scensim.config.find_project`). `pkg://<package>` names a ROS
package's share directory that installs a `swb.yaml`.

## The project file

```yaml
# swb.yaml
simulator: carla                        # carla | isaac | <a simulator package>
assets:                                 # see "Assets"
  - dataset: carla-town-autoware-maps
    take: [Town01, Town05]
  - path: ../shared/my_map              # a directory of your own, linked as is
    as: my_map
maps: [Town01, Town05]                  # the maps the stack serves; default: every map
                                        # the project's scenarios name
pilots:                                 # entity name (or fnmatch pattern) -> pilot
  ego:     {kind: autoware, vehicle: tesla_model3}
  bg_av_*: {kind: autoware}
  cut_in:  {kind: command, run: [python3, -m, my_policies.cut_in, --policy, "{param:policy}"]}
vehicles: [vehicles/my_car.yaml]        # own cars: specs (sim_vehicle_spec format)
ground: {}                              # Isaac: per map, surface classes (see "Ground")
logging: {capture: standard, keep: {passed: result, failed: full, error: full}}
judges: []                              # post-run programs over result.json
world: {}                               # the simulation side (see "World settings")
isaac: {}                               # Isaac's world server (see "World settings")
ssv2: {}                                # SSv2's run settings (see "Run settings")
```

Keys not listed are refused by name (`project check`). `simulator`, `pilots` and `assets` are
required; the rest default as shown. `maps` is a list of map names under `assets/maps/`;
give it when runs name maps the project's own scenarios do not (a scenario run by path), or
to fix the order; without it the stack serves the maps its scenarios name.

`project check` (and the stack before it starts):

1. every asset is fetched and matches `scensim.lock`;
2. every scenario under `scenarios/` (and every suite's) parses; its `LogicFile` names
   `$(env SCENSIM_MAPS)/<map>` with `<map>` fetched; every map of `maps:` is fetched;
3. every entity whose controller is `agent`/`Autoware` (SSv2's external control) matches a
   pilot; every pilot kind is valid for the simulator (`carla_basic`: CARLA only);
4. every car named by a scenario or pilot is in a catalog the stack loads, and its spec hash
   agrees;
5. simulator limits (Isaac: one ego, no background AV);
6. `world:`, `isaac:`, `ssv2:` and their files (below); every `autoware` pilot's `args`,
   and a suite's `pilot_args` over them, against the Autoware profile's own
   `check_launch_args` (`scensim.profile`: the profile's `problems()` loaded from its installed
   script, else this workspace's source; the table stays the profile's). A value holding a
   run substitution is left out. So a renamed argument, an `ndt:` outside its choices or a
   pair that cannot work (`ndt: none` with a diagnostic graph judging NDT) is refused before
   the stack starts, not found in a pilot's log.

## Assets

Datasets are Hugging Face datasets (the default namespace `jerry73204`, `repo:` for another).
`fetch`:

1. resolves each dataset to its commit (`revision:` a tag or commit; default the newest tag),
2. downloads only the `take:` subpaths (globs relative to the dataset root) into the cache,
   `<cache>/datasets/<repo>/<commit>/`, read-only once complete; before it does, it compares
   what is still to download (the Hub's file sizes) with the cache disk's free space and
   refuses by name when less than max(10 GiB, 5 % of the download) would stay free, naming
   the host settings `datasets` (a copy this host keeps) and `cache` (another disk); a
   download over 5 GB is announced, and files the Hub gives no size for are fetched with a
   note that the space was not checked (issue 211),
3. verifies each file against the dataset's `MANIFEST.sha256` when it has one,
4. writes `scensim.lock`,
5. links `assets/` from the cache: maps under `assets/maps/<map>/` (a map directory is one
   holding `lanelet2_map.osm`), the CARLA USD set under `assets/carla-usd/`, cars under
   `assets/vehicles/`.

```yaml
# scensim.lock (written by fetch; committed)
version: 1
datasets:
  carla-town-autoware-maps:
    repo: jerry73204/carla-town-autoware-maps
    commit: 3f9c2a1e8b...
    take: [Town01, Town05]
    files: {Town01/lanelet2_map.osm: "sha256:7a41...", ...}
paths:
  my_map: {path: ../shared/my_map}
```

Runs read the lock, never the tag. `check` compares the linked files against it. A file is
hashed once: its digest is kept in `<cache>/verified/<repo>/<commit>.json` under its stat key
(size, mtime, ctime, inode), and `assets fetch`, `assets check`, `project check` and the
stack's start hash only a file whose key changed (G35; rewriting a file moves its ctime,
which cannot be set back). `assets check --hash` and `assets fetch --verify` hash every file. A dataset
without huggingface_hub installed is fetched over plain HTTPS
(`https://huggingface.co/datasets/<repo>/resolve/<commit>/<file>`).

Nothing writes into the cache. What the stack writes for a map (a CARLA signal table, Isaac
ruts, a project's surface map) goes to `<project>/state/<map>/`, and the stack points the
world server at it.

Inside the data, names not paths: scenarios name maps `$(env SCENSIM_MAPS)/<map>`; an Isaac
`world.yaml`'s `usd:` may use `${SCENSIM_CARLA_USD}`; the stack sets both for every process it
starts (`SCENSIM_MAPS=<project>/assets/maps`, `SCENSIM_CARLA_USD=<project>/assets/carla-usd`).

### Ground

`ground:` names, per map, the project's own Isaac surface files:

```yaml
ground:
  Town01:
    surfaces: ground/town01.yaml      # the surface map (mud, gravel, wet asphalt)
    road_detail: ground/rough.yaml    # optional: rocks and ruts on the road
    labels: ground/town01_labels.npz  # optional: the batch's label raster (engine A)
```

The Isaac world server reads `<state>/<map>/surfaces.yaml` and `road_detail.yaml` over the
fetched map directory's. When a stack starts, scensim links each named file there; a link it made
that the project no longer names is removed, and a file a user put there by hand is refused,
never replaced. `project check` reports a named file that is missing.
`labels` is the batch's, not the world server's: it is checked like the others but never linked.
It is engine A's label raster (`python3 -m scensim_batch.ground_labels <map dir> -o <file>`,
in Isaac's Python; batch-executor.md section 11).

`ros2 run scensim assets prune [--dry-run]` removes the cache's commits that no project's
`scensim.lock` names (fetch records each project in `<cache>/projects.json`); the cache is
read-only, so a plain `rm -r` fails.

## Host settings

Read by `scensim.config.host_settings`, highest first: arguments; `<project>/.scensim/local.yaml`
(git-ignored); `~/.config/scensim/host.yaml`; `/etc/scensim/host.yaml`; defaults.

```yaml
# ~/.config/scensim/host.yaml
seat: 2                                  # or auto
gpu: 0                                   # overrides the seat table's
logs: ~/scensim-logs                     # on a fast disk
cache: ~/.cache/scensim
carla: {root: ~/CARLA_0.9.16, host: localhost, port: 2000,
        start: auto, ready_timeout: 300}      # see The simulator, below
isaac: {root: ~/isaac-sim}
autoware: {setup: /opt/autoware/1.5.0/setup.bash}
zenoh: {router: tcp/localhost:7447,      # this host's zenoh router, for pilots on rmw: zenoh
        runtime: "(net: (worker_threads: 8))"}
seats:                                   # the host's table (often in /etc/scensim/host.yaml)
  domains: {base: 1, stride: 8}
  ports: {base: 5555, stride: 100}
  web: {base: 8080, stride: 10}
  count: 7
  gpus: [0, 0, 0, 1, 1, 1, 1]
```

The shell's environment file only sources ROS, Autoware and the workspace.

## Seats

Seat `n` of a table:

| Resource | Value |
|---|---|
| scenario domain | `domains.base + domains.stride * n` |
| pilot domains | the next `domains.stride - 1`, in the order pilots start |
| SSv2 port | `ports.base + ports.stride * n`; its sensor-release sockets +1, +2 |
| relay port | SSv2 port + 5 |
| world server port | SSv2 port + 36 |
| web UI | `web.base + web.stride * n` (+0 stack, +1 the run's scenario) |
| GPU | `gpus[n]` (or `gpu:`) |
| CARLA port | `carla.base + carla.stride * n` when the table has `carla:` (stride at least 3: CARLA uses its port and the two after), else the host's `carla.port` |

Every domain must be 0-57 (the localhost Cyclone profile's DomainGain); a table that breaks
that, or overlaps itself, is refused when read. `seat take` takes an exclusive lock file
`<seat_locks>/seat-<n>.lock` (flock, holding user, pid, project, time; a dead holder's lock is
reclaimed) and writes `seat:` to the user's host.yaml; the stack holds the lock while up. `seat
env <group>` prints `export ROS_DOMAIN_ID=.. RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=..` for `scenario` or a pilot entity, for ROS's own tools.

## The stack

`play_launch launch scensim_launch scensim.launch.xml` (it is `stack.launch.py` with the project's
settings applied):

1. finds the project, reads host settings, takes the seat;
2. runs `project check`; refuses (3) on a problem;
3. sets `SCENSIM_MAPS`, `SCENSIM_CARLA_USD`, the DDS profile and the seat's numbers;
4. starts the simulator side (on CARLA, CARLA itself when `carla.root` is set and nothing
   serves `carla.port`; below), the bridge and the relay in the scenario domain;
5. starts pilots: `lifetime: stack` pilots for the stack's map (below), `lifetime: run` ones
   per run; each in its own domain;
6. writes `<logs>/<project name>/stacks/<stack id>/stack.json`: the fingerprint (hashes of
   swb.yaml and scensim.lock, the pilots, the workspace's build commits), the seat, the domains
   and ports, the pids, the maps, and `state: ready` once every stack pilot is ready; and
   links `<logs>/<project name>/seat-<n>-current` to it.

### World settings

`world:` goes to the simulation side (`side_args` of stack.launch.py: the bridge) and, for
`world_config_file`, to CARLA's world server (`sim_args`); `isaac:` to Isaac's world server
(`sim_args`). Both are merged by name with what the stack gives those launches itself, never
in place of it (`scensim.world`):

| Launch | scensim's own (refused in `world:`, `isaac:` and `stack_args`) | the project's |
|---|---|---|
| bridge (`side_args`) | `state_dir`, `gap_trace_dir`, `contact_report_dir` (unless `world.contact_report_dir`), `world_endpoint`, `ssv2_port`, `agent_port` | `weather` (a preset), `npc_motion`, `config_file`, `contact_report_dir` |
| CARLA world server | `state_dir`, `port`, `ssv2_port`, `carla_host`, `carla_port` | `config_file` (`world.world_config_file`) |
| Isaac world server | `world`, `state_dir` | `ego` (default: by the pilots' vehicle side), `render`, `follow`, `physics_hz`, `wheels_topic`; `preload` appends maps to `world` |

`stack_args` (the developers') merges the same way and wins over `swb.yaml`; it used to
replace the stack's whole `side_args`/`sim_args` text, `state_dir` with it. Weather
parameters (`world.weather` as a mapping) are not a launch argument: the keeper calls the
bridge's `set_weather` once the simulator is up and before the stack is ready, again every
5 s while the bridge does not answer or answers `success: false` (it may not hold the world
server yet), and fails the stack (exit 2, the message in `stack.json`'s `error`) after
600 s. A world server restarted later keeps the preset (the bridge's argument) but not the
parameters. Isaac has no weather service, so `world.weather` is refused on Isaac.

A knob may instead change over the run (roadmap 092 K9): `profile: true`, a `range`, the one
scenario-environment field it `sets` (`fog_visual_range`, `sun_elevation`, `sun_azimuth`,
`precipitation_intensity`, `cloud_cover_oktas`; CARLA takes all five, Isaac all but clouds), a
`default`, an optional `step` (1 % of the range) and an optional `min_interval` (1 s): the
least scenario time between two sends. A scenario binds it to a profile,
`<Property name="scensim.knob.visibility" value="s(west_street): 0 1000; param:fog_start 1000;
param:fog_end param:visibility_min"/>`: breakpoints along the simulation time (`time:`) or the ego's
lane position on a resolved lane (`s(<lane>):`), linear between them. Every run of a testbench
that declares a profile knob sends its profiles to the bridge (`set_knob_profiles`, an empty
list when it binds none); each frame the bridge sends the value as `SetEnvironment` when it
has moved by the step and `min_interval` has passed, or at once when it has crossed a
breakpoint, and the gap trace records the commanded value and the world's read-back. A send
costs the frame it is sent in: on CARLA (Town01, 20 vehicles, 2026-11-22) a send every frame
took the frame time's 95th percentile from 1 to 5 ms to 21 to 222 ms, one a second left it at
1 to 4 ms, and one every 0.25 s gave 3 to 12 ms. So the world trails the profile:

```text
worst lag ~ 2 x min_interval x rate      (rate per s; along a lane, per m x the ego's speed)
```

one interval held between sends, and one more when the world shows a send a tick late. Fog
ramping 15.8 m/s trails by about 31 m at 1 s, which matters near 50 m. `scensim testbench
check` warns, scenario by scenario, of a ramp whose worst lag exceeds 25 % of its end value,
naming the `min_interval` that would keep it within (an `s(<lane>)` ramp at its lane's speed
limit; the warning does not fail the check).
`result.json`'s `knobs.profiles` gives per knob its field, coordinate, breakpoints, step,
`min_interval`, frames, sends, the range commanded, the largest difference between a send and
its read-back (`max_deviation`), how far the world trailed the profile (`max_lag`), and `ok`.
A world may show a send one tick late (CARLA applies a weather at its next tick): a read-back
that equals the send before counts as `lagged`, not as a difference. One off by more than its
tolerance, or missing, is an error run (`knob_profile`). Refused before the run: a value outside the range, a field the simulator
cannot read back, a lane the world lacks or resolved without its centreline, a scenario whose
EnvironmentAction sets the same part, and SSv2's own distribution of a profiled scenario. A
batch refuses a profile by name (`scensim-sample compilable`).

`world.knobs` says what each world knob's values mean on this world (093 D7 gap 1;
scenario-description.md section 3; a world.yaml may carry it later): a value maps to weather
parameters (the world server's names, through `set_weather`) and/or a named surface map, with
an optional friction `mu`, or `physics: none` for a visual-only value. A scenario binds a knob
to a parameter (`<Property name="scensim.knob.surface" value="param:surface"/>`); before each run the
runner sends the stack's weather baseline merged with the run's knobs' parameters, reads them
back with `get_weather`, and records the result in `result.json`'s `knobs` (`scensim.knobs`).
On CARLA that read-back is recorded and not judged (`weather_read: unverified`; a parameter that
differs is listed under `weather_read_off`): CARLA 0.9.16 can return the weather before the send
until it ticks, and nothing ticks between the send and the read (issue 171), so the read cannot
tell a stuck weather from a stale one. A refused `set_weather`, or no answer, still ends the run.
The knob is judged instead from a second `get_weather` at the run's end, while the stack is
still up, hundreds of ticks after the send (issue 161): the world server keeps the weather, and a
scenario `EnvironmentAction` that sets weather beside a weather knob is refused. `result.json`
labels it so (`weather_read: after the run`, `weather_after_run` with the values read and the
parameters off, `applied_after_run` per knob): it is the weather the world held after the run, not
a reading taken before frame 0. One that differs from what was sent makes the run an error run
(`knob_mismatch`); one that cannot be read (the stack gone, no answer) leaves the knob unverified,
and coverage then names its cell `<value> (unverified)`.
Once `world.knobs` is declared, every run sends and checks the baseline, bound knobs or not:
the world server keeps its weather across runs and world loads, so a run without knobs would
otherwise run in the last knobbed run's. A scenario that binds a weather knob and also sets
weather in an EnvironmentAction (Weather, TimeOfDay, Sun, Fog, ...; the bridge forwards them
to the world during the run, after the read-back) is refused by name. So is one that binds a
knob whose `weather:` names the road's wet look (`wetness`, `precipitation_deposits`) and sets a
RoadCondition anywhere, a dry one too: on CARLA the road condition owns that look during a
scenario (roadmap 086 C7), so the knob would be a second writer whose read-back passed before
the condition replaced it. `testbench check` refuses it per scenario, and the run by the same
rule. The coverage report
groups runs by the knob values applied; a surface map not read back (issue 095) is its own
cell, `<value> (unverified)`. A knob the world lacks, a value it does not
declare, a read-back that differs, or a value this simulator cannot honour makes the run an
error run, excluded from rates:

- **Isaac** has no weather service, so a value with weather parameters is refused there (its
  scenario's EnvironmentAction sets the sky). A surface map is applied through the scenario's
  RoadCondition and the project's ground, but not read back yet (issue 095: `unverified`).
- **CARLA** cannot apply a surface map per run, and its wetness is visual: a value naming a
  surface map or a friction is refused, unless it is declared `physics: none`, and then the
  record says the friction was not applied.

`testbench check` holds every declared value to the testbench's simulator by the same rule, so
a value its runs would refuse is refused before any run, naming the knob and the value
(issue 154).

A value may instead set the scenario environment, `environment: {sun_elevation: 1.0472}` (60 deg:
OpenSCENARIO's angles, and so these fields, are radians; the fields
a knob profile sets: `sun_elevation`, `sun_azimuth`, `fog_visual_range`,
`precipitation_intensity`, and `cloud_cover_oktas` on CARLA only). Both world servers apply and
read it back, so it is the form for a knob that one scenario uses on CARLA and Isaac alike
(roadmap 092 K9e); `weather:` stays CARLA's (scenario-description.md section 3 says which to
use when). The run sends it as a profile held at the value from time 0; the bridge sends it on
the first frame and again on the next, and the run judges every frame's read-back from the
second send's on (issue 171: the first may show the value before it, on CARLA until it has
ticked), from the gap trace (`logging.gap_trace` must stay on): `result.json`
`knobs.<knob>.applied.<field>`, and its `profiles` entry `<knob>.<field>`. A value that sets one
quantity in both forms, or a field that the scenario's EnvironmentAction or a profile knob also
sets, is refused by name. So is a value outside its field's range (`sun_elevation` [-pi/2,
pi/2] rad, `sun_azimuth` [0, 2 pi) rad, `fog_visual_range` above 0 m, `precipitation_intensity`
0 or more mm/h, `cloud_cover_oktas` [0, 8]), naming the unit: 60 for `sun_elevation` is refused
as "60 deg is 1.0472 rad". A profile knob's `range` is held to the same. Clouds stop at 8
by design: WMO's 9 oktas is "sky obscured", not an amount, so only a scenario's own
`Weather` sets `nineOktas` (issue 161).

A value may also name a prop layout, `layout: <name>` (roadmap 092 K9f-b): props (OpenSCENARIO
`MiscObject`s, category `obstacle`, the one SSv2 implements) posed on the world's anchors, a lane
position or a point. A testbench keeps its own props in `layouts/<map>/<name>.yaml`; a layout
meant to ship with a map goes in the map's directory, `<map>/layouts/<name>.yaml`, published
with the map's dataset; a name in both is refused. The run adds the props to **its own copy of
the scenario**, `<run dir>/scenario.xosc`, which is what SSv2 then runs: the source with a
`ScenarioObject` and an Init `TeleportAction` per prop (on the lane's literal lanelet and s),
the same bytes for the same source, layouts and anchors. `resolved.yaml` names the source and
the copy with both digests (`scenario.copy`), and `result.json` `knobs.<knob>.layout` each prop's
placement. The copy makes the source's relative paths absolute, so a run record holds this
host's paths and is not portable as it is: the source scenario and `resolved.yaml` are what
reproduce it. `testbench check` and the run refuse, by one rule, a layout neither place has (or
both have), a lane or point the world lacks, an s off its lane, another category, a prop that is
already one of the scenario's entities or in two bound layouts, and a layout knob on SSv2's own
distribution.

A value may also set zones of the scenario's surface map (roadmap 092 K9f-a):

```yaml
world:
  knobs:
    goal_surface:
      values:
        asphalt: {zones: {ice_at_goal: {class: asphalt}}}
        ice: null                      # the map's own: ice_at_goal is ice
      default: ice
```

Each zone takes `class` (a key of the surface class table), `wetness` (an OpenSCENARIO level:
`dry`, `moist`, `wetWithPuddles`, `lowFlooded`, `highFlooded`; "wet" is not one) and
`water_depth` (m, 0 or more). The run writes them into the same copy as the layouts, as
`scensim.zone.<id>.<field>` properties: into the Init's RoadCondition when the source has one,
else into a new Init EnvironmentAction whose Environment holds only that RoadCondition (dry,
scale 1.0). The copy is the same bytes for the same source, layouts and zones, and
`resolved.yaml`'s `scenario.copy.zones` lists each knob's properties and the surface map they
were checked against. The map is the scenario's: the one its Init RoadCondition names
(`scensim.surface_map`, from `ground.<map>.surface_maps`, else the map directory's
`surfaces/<name>.yaml`), else the map's own (`ground.<map>.surfaces`, else its
`surfaces.yaml`). `testbench check` and the run refuse, by one rule, a zone that map lacks, a
class not in the table, a class on a soil zone (its class is its soil's), a zone field the
scenario sets too or two bound knobs set (two writers), a value that also names a
`surface_map`, zones on CARLA (its friction trigger sets a whole car by its body and reaches
every car of the blueprint, 086 C7), and a zone knob on SSv2's own distribution. After the run,
each zone is judged from the truth's first `road_condition` record read back after a step
(`truth-stream.md`): class and wetness equal, water depth and mu within 1e-6 of what was sent
and of the class table (mu: the class's mu times its wet factor at the zone's wetness, the
world's where the zone sets none, times the condition's scale; a zone with no class reads
class "" and mu 0). `result.json` records each zone in `knobs.<knob>.zones`; a mismatch, or no
such record, is a `knob_mismatch` error run. The read-back needs the gap trace:
`logging.gap_trace: false` with a zone knob is refused. A knob value's `surface_map` is judged
the same way (scensim #30), from the first such record whose read-back names a surface map,
which a world declaring `SURFACE_MAP_APPLIED` (Isaac) writes: another map is a
`knob_mismatch`; a trace that names none (CARLA, an older world, no gap trace) leaves
`knobs.<knob>.surface_map.read` `unverified`, as before.

```yaml
world:
  knobs:
    illumination:
      values:
        day:   {weather: {sun_altitude_angle: 60}}
        night: {weather: {sun_altitude_angle: -30, street_lights: 100}}
      default: day
    surface:
      values: {dry: {weather: {wetness: 0}, physics: none},
               wet_look: {weather: {wetness: 80}, physics: none}}
```

`world.anchors` states the world's anchors that a scenario's derived values read, as
`anchor.<name>.<attribute>` (scenario-description.md section 2a, gap 7): a lane's `heading`
(rad, world frame), `length`, `speed_limit` and `lanelet` (its id in the map, which a
scenario's LanePosition binds), a point's `x` and `y`, numbers the project gives for the world
it runs on. `testbench check` refuses another kind or attribute, and the sampler
refuses a distribution whose derived values read an anchor attribute the world does not
declare. A sample record keeps the values it read (`anchors`).

A map's own anchors come with the map: `assets/maps/<map>/anchors.resolved.json`, which its
author makes from the map's `anchors.yaml` ([Maps and assets](../reference/maps-and-assets.md)).
A distribution on that map reads them beside `world.anchors`, a name in both refused. A resolved
lane's heading is read at an arc position, `anchor.<lane>.heading(s)`, and the record names the
file it came from (`anchor_source`: the map, its digest, the file's digest, and the dataset
and commit of the project's lock that holds that file). `testbench check` refuses a scenario
whose bindings the world cannot satisfy (scenario-description.md section 3).

A scenario binds a parameter to an anchor in its FileHeader, `<Property
name="scensim.anchor.<parameter>" value="exit_n.lanelet_at(param:cyclist_s)"/>` (or
`exit_n.local_s(param:cyclist_s)`, `exit_n.lanelet` for a stated lane), and its LanePosition reads
the parameter. `scensim run` sets it from the world before SSv2 starts, refuses an s off the
lane, checks a sample record's value rather than replace it, and records each binding in
`result.json`'s `anchors` (scenario-description.md section 3). The published maps
dataset carries Town01's from its tag `v2026.11e`, which the repository's testbenches lock.

```yaml
world:
  anchors:
    exit_n: {kind: lane, heading: 1.5708}   # CS7: the exit lane its glare is measured against
```

`isaac.preload` names maps the world server loads at start beside the stack's first
(`world:=<first>,<preload...>`); they join the stack's maps, and a run on one moves the
pilots there as a CARLA switch does, where a map not loaded is refused.

### Episode files: the gap trace and the contact reports

The bridge writes one gap trace per `Initialize` (`gap_trace_dir`) and one contact report
per ego run (`contact_report_dir`). Both directories are bridge parameters read once, at
start; the bridge has no service to move them, and a long-lived stack serves many runs.
**Ruling (077, G2)**: the directories are the stack's, `stacks/<id>/episodes/gap_trace/`
and `.../contacts/`, and each run takes its own files by time: the names that appeared
between its start and its end (one SSv2 process; SSv2 despawns every entity at the
scenario's end, which closes the trace and writes the report before SSv2 exits). The runner
waits up to 5 s for a trace's `end` line and for the files to stop growing, then moves them
into `runs/<id>/gap_trace/` and `runs/<id>/contacts/` (a rename, same inode, so a writer
still holding the file finishes into the run's copy). The gap trace is on when
`logging.gap_trace: true` or a judge `needs: [gap_trace]`; since the stack records it for
every run or for none, it is `swb.yaml`'s, and a suite's `logging.gap_trace` is refused by
name. Contact reports are always collected unless `world.contact_report_dir` names another
place (`off`, or a directory of the user's, not cut per run). `keep`: `contacts/` at
`result`, `gap_trace/` at `standard`.

### The simulator

On CARLA, `simulator_start` decides whether the stack starts CARLA: the launch's
`simulator_start:=`, else the host settings' `carla.start`, else `auto` (`scensim.simulator`).
The plan decides, before anything starts:

| `simulator_start` | Nothing on `carla.host:carla.port` | CARLA answers there | Something else answers |
|---|---|---|---|
| `auto` | started, when `carla.root` is set and the host is this one; else external | external | refused (3) |
| `start` | started (refused without `carla.root`, its `CarlaUE4.sh`, or on another host) | refused (3) | refused (3) |
| `external` | external | external | external |

"Answers" is one msgpack-rpc call, `version`, over a plain socket (what
`carla.Client.get_server_version` sends): no carla module, nothing changed on the server.
`external` and `auto` without a root probe nothing.

A started CARLA is the keeper's child: `CarlaUE4.sh -carla-rpc-port=<port> -nosound
-RenderOffScreen -quality-level=Epic` in `carla.root`, in its own session, `VK_ICD_FILENAMES`
pinned to the NVIDIA ICD when unset, its output in `proc/simulator/carla.log` (so runs slice
it). The keeper waits for its RPC (`carla.ready_timeout`, 300 s) before it starts pilots or
calls the stack ready; a CARLA that ends first, or does not serve in time, fails the stack
(the keeper exits 2, the launch with it). One that dies after it was ready is started again
5 s later, and the stack is `starting` until it serves. The keeper stops it on its way out:
SIGINT, SIGTERM, then SIGKILL to its process group, by pid. An external CARLA is never
started or stopped. Quality is Epic, never Low: Low crashes on a town change.

stack.json records `simulator_start` (`started`, `external`, or `world_server` on Isaac,
whose world server starts Isaac) and, on CARLA, `carla` (mode, host, port, pid, log, state,
version, restarts, error).

A keeper killed with SIGKILL leaves a CARLA it started running (the launcher runs the engine
as its child, which does not inherit the keeper's death signal); the next stack then finds it
answering and uses it as external.

### Maps and the keeper

A stack serves several maps: `maps:` of swb.yaml, else every map its scenarios name (each
must be fetched, or the stack is refused). Its `lifetime: stack` pilots run on one of them at
a time, `map` in stack.json; Autoware loads the map's lanelet2 and point cloud at start, so
another map means a pilot restart with another `map_path`.

- **When the pilots start.** On CARLA, for the first run's map (the stack is ready with
  `map: null` and no pilot running), unless `map:=` names one. On Isaac the world server
  loads its world (`world:=`) at start, so the first map is the stack's for its lifetime, and
  a run on another is refused, naming the `map:=` to restart with.
- **Who runs them.** The keeper (`python3 -m scensim.stack keep`), not the launch: a launch cannot
  restart a process with other arguments. Each pilot is a nested play_launch of its kind's
  launch (`scensim_launch/launch/pilots/`) in its own session, with the stack's contract
  (`map_path` and, on CARLA, the state dir's signal table, of the current map), logging under
  `proc/pilot-<entity>/`, respawned 5 s after it ends, as the launch did (an episode end: a
  world load ends `acb_bridge`, exit 3); it dies with the keeper (`PR_SET_PDEATHSIG`), and
  the keeper stops every pilot on its way out: the pilot's launch alone first (SIGINT, or
  SIGTERM when it ignores SIGINT), then what is left of its group, SIGTERM, then SIGKILL
  (`scensim.launcher.stop`, #180).
- **The switch.** A runner whose scenario is on another map writes `switch-request.json`
  (`{id, map}`, atomically) into the stack's directory. The keeper polls it every 0.1 s; on a
  new id it records `switch: {id, map, state: switching}`, stops the pilots, has the bridge
  load the new town (below), sets `map`, `map_path` and the pilots' contract in stack.json,
  starts them again and answers `state: done` (or `failed` with `error`), with `preload`
  saying what came of the town load. The runner waits for that answer (180 s), then for its
  pilots' readiness as every run does. A file, not a socket: the keeper already polls, a
  request survives a slow keeper, and stack.json stays the one record a run reads.
- **The town before the pilots (CARLA).** Only the world server's owner (the bridge) may
  send `LoadWorld`, so the bridge offers it as a ROS service, `/scenario_world_bridge/load_map`
  (`scensim_interfaces/srv/LoadMap`: a map directory or its lanelet2 file; `success`, `message`).
  The bridge's world thread loads the map's world exactly as an `Initialize` would, at the
  last `Initialize`'s step and realtime factor, and answers when the load is done; it is no
  scenario episode (no gap trace, no frame count). It refuses while a scenario is running on
  it (entities spawned, and its SSv2 asked within 5 s). Between the pilots' stop and start
  the keeper runs `python3 -m scensim.load_map <map dir>` in the scenario domain (10 s for the
  service to appear, 120 s for the answer) and records `preload: {state: loaded | failed |
  skipped, message | error, seconds}` in the switch and a `map.preload` event. The pilots then
  start on the new town, and SSv2's Initialize finds it loaded (the CARLA world server does
  not reload a loaded town), so the episode stays and the vehicle stacks start once.
  `skipped`: no bridge serves the seat's SSv2 port yet (the bridge binds it only once a world
  server has taken it), or Isaac. `failed` (a refusal, no answer in time, no ROS): the switch
  still completes and the town loads at SSv2's Initialize as before, which ends the CARLA
  vehicle stacks once more (the keeper respawns them, SSv2 waits for the ego's agent): one
  extra episode. A load that outlasts the keeper's 120 s goes on in the bridge; SSv2's
  Initialize waits behind it.
- **What is refused (3)**: a map that is not fetched, one not among the stack's maps, another
  map on Isaac unless it is in `isaac.preload`. A switch the keeper could not do, or did not answer, is the run's `error`.

A run on the stack's current map restarts nothing.

## Runs

`ros2 run scensim run <x>`:

One run at a time per stack: two SSv2s in one ROS domain drive each other's nodes (their
names are the same), so a runner takes the stack's `run.lock` (flock) at its first run and
holds it until it exits; a second runner is refused, naming the holder.

1. finds the project and seat; reads `seat-<n>-current/stack.json`; refuses (3) when there is
   none, when its fingerprint differs from the project's (naming what differs), or when it is
   not ready;
2. expands `<x>` into run specs (a scenario, or a suite: below), each with an id
   `<time>_<scenario>[_<params>]_r<k>`;
3. per run: moves the stack's pilots to the scenario's map when they are on another (above),
   creates `runs/<id>/`, writes `resolved.yaml`, starts `lifetime: run` pilots and
   waits for every pilot's readiness, notes each stack log's size (the slice start), starts
   SSv2 (`scenario.launch.xml` as a nested play_launch in the scenario domain, with the
   project's `SCENSIM_MAPS`), waits for it to end, notes the sizes again, cuts the slices, builds
   the timeline, writes `result.json`, applies `keep`, prints one line;
4. a suite writes `summary.csv` and a merged JUnit; `--resume` skips run ids with a
   `result.json`; `--shard i/n` takes every n-th spec from the i-th; then the runs are ordered
   by map (the stack's current map first, then by first appearance, stable within a map), so
   a suite over five towns switches at most five times. Sharding comes first, so that every
   host takes the same share.

`scensim.api.run_one(project, scenario, overrides) -> RunResult` does step 3 from Python.

**A stack for the runs.** `--start-stack` starts the project's stack when none is up (step 1
finds none): play_launch of `scensim_launch scensim.launch.xml project:=<dir> seat:=<n> logs:=<root>`,
on the first free seat, web UI on its port, in its own session, its console in
`<logs>/<project>/stack-launches/<time>/`; the runner waits for it to be ready
(`--stack-timeout`, else `--wait` when given, else 1800 s: a first Autoware start can build
TensorRT engines for minutes), runs, and leaves it up, printing how to stop it. `--stop-stack`
does the same and stops the stack it started after the runs, whatever their verdict (SIGINT
to its process group, then SIGTERM and SIGKILL; the keeper stops the pilots and a CARLA it
started on the way out), which `just e2e` runs (the stack-based one is `just e2e-direct`). A
stack that was up already is used and never stopped; one whose fingerprint differs is refused, as always, not replaced. A started
stack that the launch refuses is refused (3); one that ends or times out before it is ready
is an error (2), and the runner stops it. From Python: `run_one(..., {"start_stack": True})`
starts and keeps one; `with scensim.api.stack(project) as ctx:` holds one for a block and stops
it at the end if the block started it.

Two flags, not a launch argument (`end_with:=run`): the runner knows when the runs are over
and whether it started the stack; the launch knows neither, and a stack that ends with one
run cannot serve a suite or a second `run`.

### Suites

```yaml
# suites/c3.yaml
scenarios: [scenarios/cut_in.xosc, scenarios/awf/]   # files, directories
parameters:                                          # a grid over ParameterDeclarations
  gap_m: [6, 10, 14]
  policy: [yield, push]
distribution: scenarios/cut_in_dist.xosc             # or SSv2's ParameterValueDistribution
repetitions: 5
seed: 1000                                           # run k gets seed 1000 + k
expect: {awf/known_issue.xosc: failed}
retry: {on: error, times: 2}
pilot_args: {cut_in: {policy: "{param:policy}"}}
logging: {capture: full, keep: {passed: result}}
```

Pilots receive per-run values by substitution in their `args`/`run`: `{run_dir}`, `{seed}`,
`{run_id}`, `{map_path}`, `{param:<name>}` (the last two for a `lifetime: run` pilot only).

A `scenarios:` item may be a mapping, `{path: <file or directory>, ssv2: {...}}`: run
settings for that item's runs.

### Sampled runs

`sample:` draws sample records with scensim_sampler (`src/scensim_sampler`; the record is
[sample-record.md](sample-record.md)) and makes one run of each. It sits beside the other keys
and changes none of them:

```yaml
sample:                                     # or a list of these
  distribution: scenarios/walker_dist.xosc  # a ParameterValueDistribution (its scenario
  n: 20                                     #   needs scensim.category in its FileHeader)
  seed: 7                                   # the run seed (default: the file's randomSeed)
  proposal: scenarios/near_ttc_short.yaml   # optional: drawn from it, weighted
  knobs: {speed_limit: 13.9}                # optional: world knobs the constraints read
```

A record's run is `<scenario>_s<index>_r0`. SSv2 gets the record's values as override
parameters, derived values included. The seeds go where something reads a seed:

- each `lifetime: run` pilot's `{seed}` is the record's seed for its entity. A stack pilot was
  started before the run, with the stack's seed, so the record's is not applied to it.
  `result.json`'s `sample.pilot_seeds` gives the seed each pilot ran with, and `sample.unbound`
  names each one not applied;
- the scenario's seed is the parameter `scensim_seed`, when the scenario declares it;
- the world's seed is recorded only. No world server takes one yet (issue 092).

The run writes `sample.json`: the record bound to what ran it, with a new id.

- **`world`** is `{name, hash}`. On Isaac the hash is the authored stage's (`stage:sha256:...`).
  A CARLA town has no content hash, so the hash is `carla-<version>:<town>:map:sha256:...`. It is
  a digest of the map directory's files the stack reads: `lanelet2_map.osm` and `carla/**`, as
  sorted `relpath sha256` lines. The `carla/` part (traffic lights, say) changes the world without
  touching the lanelet.
- **`car`** is the ego's vehicle and its `spec_hash`. When the stack names no spec_hash, there
  is no `car`, and `result.json`'s `sample.unbound` says so.

`result.json` gets a `sample` block: the bound and the drawn id, the index, the run seed, the
category and cell, the base, the proposal and the weight. `sample.json` is kept at every
`keep` level.

**Replay.** `scensim run --replay <run dir | record.json | record.yaml | records.jsonl --index
i>` runs one record again, with the same values and seeds, as `<scenario>_s<index>_replay`. A
bound record is unbound first, and its world and car are bound again from the stack that
replays it. A scenario file whose sha256 differs from the record's is refused, naming both. The
result gets a `replay` block: the original record's id (`of`), its run (`of_run`, null for a
record file), and the target (simulator, version, stack, seat, world).

**Fidelity.** `scensim runs fidelity <runs or directories of runs>` pairs each replay with its
original by record and compares their outcomes:

- the verdict;
- contact: whether `contacts/` names a contact of the ego;
- the end: SSv2's JUnit failure or error, else the first collision, `stuck`, `route_complete` or
  `stack.error` event, else success.

It prints the pairs, what differs, and the share that agree; `--json` also writes them. A pair
where either run has a pilot that did not get the record's seed is marked "seeds not applied":
its two runs are not the same sample, so a difference there is not a fidelity gap.

### Run settings

`ssv2:` (`scensim.ssv2`) is what a run hands `scenario.launch.xml` besides the scenario:
`global_timeout`, `frame_rate` (`global_frame_rate`; 100 for a 10 ms step),
`global_real_time_factor`, `initialize_duration`, `managed_ego`. Layers, each replacing the
keys it names: `swb.yaml`'s `ssv2:`, the suite's, the suite item's, then the call's
(`--timeout`, `run_one(..., {"ssv2": {...}, "timeout": s})`). `resolved.yaml` records the
result (`ssv2.settings`). The runner's own wait is `global_timeout` times the scenario's
variants plus 120 s.

A scenario that ends itself on simulation time (its Storyboard's StopTrigger, or an Event
that exits through `CustomCommandAction exitSuccess|exitFailure`, each on a lone
`SimulationTimeCondition`; the earliest of them) is given at least that limit: `global_timeout`
becomes `(limit + initialize_duration) / global_real_time_factor + 60` s when that is larger
than the layers' (G53; haruna_down's 600 s against the default 400 s gets 780 s), and
`resolved.yaml` records it (`ssv2.timeout_raised`). The call's `--timeout` is the last word
and is never raised.

`managed_ego: false` is SSv2's switch for an ego the concealer does not drive (it stands,
or the scenario moves it): no pilot is handed SSv2's ego (the entity with `isEgo` or the
controller `Autoware`), so `project check` asks for none for a scenario some layer runs
unmanaged, and the run neither requires nor waits for one. On Isaac a project whose pilots
have no vehicle side gets the world server's `ego:=none` (a kinematic box) unless
`isaac.ego` names a rig (a standing ego with its sensors, roadmap 037's rear contact).

## Pilots

A pilot = **vehicle side** + **driver** (+ the agent registering the entity with the relay).

| Simulator | Vehicle side (scensim starts) |
|---|---|
| carla | acb: `acb_bridge.launch.xml` (sensors, vehicle interface, physics check) in the pilot's domain |
| isaac | the car's rig inside the world server (aib), its topics in the pilot's domain |

The driver sees Autoware's vehicle interface (`/control/command/*` in, `/vehicle/status/*`
out) and the sensor topics in its domain, whatever the simulator.

| kind | Driver | Agent |
|---|---|---|
| `autoware` | `autoware_sim_profile autoware.launch.xml` (or `autoware_launch:`) | scensim's vehicle agent |
| `carla_basic` | CARLA's BasicAgent; no vehicle side | `scensim_agent carla_basic` |
| `simple` | `simple_pilot` (lanelet2 route, pure pursuit, speed PID) on the vehicle interface; the car's GNSS, heading and velocity report (issue 202; `pose_source: truth_debug`, a debug pilot: the true pose); ignores traffic and does not yield to pedestrians, only its optional `aeb_ttc` block reacts (issue 346) | `scensim_agent simple_pilot` (the driver is its own agent) |
| `launch` | `launch: <pkg> <file>` | scensim's vehicle agent unless `agent: own` |
| `command` | `run: [argv...]`, given `--relay --entity --seed --run-dir` | the program itself |
| `none` | started by the user | the user's |

Common keys: `vehicle`, `args` (launch arguments; substitutions apply), `lifetime: stack|run`
(default `stack`), `ready` (default: the kind's check; `autoware`: `ego_ready`), `inputs`
(`sensors`, `map`, `ground_truth`; recorded in results), `rviz` (bool). A `lifetime: stack`
pilot carries over from the run before: its car may still be rolling when the next run's
recording starts, until SSv2 places it, so a judge should anchor on the scenario's own events
(`context.jsonl`) rather than on the car's first motion.

`lockstep: true` (the `simple` kind on CARLA with `lifetime: run` only; refused by name
elsewhere) runs the pilot frame by frame with the world's ticks ([Time and
ticking](time-and-ticking.md), "Pilots in lockstep"). Only such a pilot takes the
storyboard's start (`story_start`): it holds a goal taken before the story starts and departs
on a frame named from that start, the same frame of the story in every repeat, keeping the
car's speed from the story's start until then. Any other
pilot, the `simple` kind without `lockstep` included, takes its goal on arrival; the relay
answers the bridge's `story_start` for it with `UNSUPPORTED`, which is intended, and the
bridge logs `story_start not used, as intended` (issue 344). An attachment's `lockstep` and a
suite named `lockstep` do not put a pilot in lockstep.

A pilot's middleware (roadmap 096 A): `rmw: cyclone | zenoh` (default `cyclone`, the stack's
profile) and `domain: <n>` (default: the seat's next pilot domain). They are project settings:
what the system under test runs on travels with the testbench; the host says only where its
zenoh router is (`zenoh.router`, one per host; `zenoh.runtime` for `ZENOH_RUNTIME`). A zenoh
pilot's processes connect to that router (`ZENOH_CONFIG_OVERRIDE`), and so do its checks
(`ego_ready`, `scensim seat env <entity>`); its env script applies the set after every
setup.bash it sources, so Autoware's or an overlay's cannot undo it. The scenario side (SSv2,
the bridge, the relay, the world server) stays on Cyclone in the scenario domain, and meets the
pilot over the relay's TCP port as before. A fixed Cyclone domain lies outside every seat's
range and is at most 57; a fixed zenoh domain shares no graph with Cyclone, and the stack holds
`<seat_locks>/zenoh-<router>-<domain>.lock` for it, so a second stack on that router and domain
is refused, naming the first. Refused by name: another RMW, `rmw: zenoh` on Isaac (its rig
publishes the ego's car on the stack's Cyclone profile, issue 252), a zenoh pilot on a host
without `zenoh.router` or without rmw_zenoh_cpp, and `CYCLONEDDS_URI`, `RMW_IMPLEMENTATION` or
`ROS_DOMAIN_ID` in `args`. stack.json, resolved.yaml and result.json record each pilot's `rmw`,
`domain` and zenoh router.

An `autoware` pilot may name the parts the stack does not start (roadmap 096 C): `external:
[driver]` (the stack starts the vehicle side and the agent; Autoware runs elsewhere, as on a
second host) or `external: [vehicle_side, driver]` (the whole ego is its owner's). Its default
readiness is then the agent's registration with the relay and `ego_ready`; the stack never
starts an outside part, at an episode change either, and waits for it. `describe: [argv...]`
(optional) is run before each run and its JSON object is recorded in the run's provenance
(`external`); a run without it, or whose command fails, is `described: false`, and a claim
refuses it.

The launch contract every `launch` pilot receives: `entity`, `relay`, `map_path`, `vehicle`,
`seed`, `run_dir`, `sim`, `use_sim_time:=true`.

## Results

`runs/<id>/result.json`, schema `swb.result/1`:

```json
{
  "schema": "swb.result/1",
  "run_id": "2026-11-14T10-21-07_cut_in_gap6_yield_r2",
  "verdict": "passed | failed | error",
  "reason": "first cause, one line",
  "scenario": {"file": "...", "sha256": "...", "parameters": {}, "repetition": 2, "seed": 1002},
  "ssv2": {"junit": "junit.xml", "failures": 0, "errors": 0, "message": "..."},
  "events": [{"t_sim": 18.4, "t_wall": "...", "type": "collision.vehicle", "entity": "ego", "other": "cut_in"}],
  "metrics": {"duration_s": 24.0, "route_completion": 0.62},
  "pilots": {"ego": {"kind": "autoware", "vehicle": "tesla_model3", "inputs": ["sensors"], "version": "..."}},
  "provenance": {"scensim": "<commit>", "submodules": {}, "simulator": "carla 0.9.16",
                 "swb_lock": "sha256:...", "spec_hash": {"ego": "..."}, "host": "...", "gpu": "...",
                 "stack_id": "..."}
}
```

Metrics: `duration_s`, and the bridge's frame budget (`scensim.frames`) from its slice of the
bridge's log (read from the stack's files between the run's marks, so at every capture
level). The bridge logs one INFO line per 200 frames ("Frame budget, last 200 frames: ...",
p50/p95/max of its processing and of the world's tick); its whole-run line is logged at the
next `Initialize`, so it is the previous run's and is left out. `frame_p50_ms` is the
frame-weighted median of the windows' p50s; `frame_p95_ms`/`frame_max_ms` the largest
window's (an upper bound on the run's); `tick_*` the same for the tick; `frame_windows`,
`frame_count`, `frames_over_budget`, `ticks_over_budget`. A run's last partial window is
not logged, so a run under 200 frames has no frame metrics.

`sample` and `replay` (above, "Sampled runs"), and `knobs` (above, `world.knobs`: per bound knob its `value`, the read-back `applied`, `ok`, and `ok` over all, `sent`, `notes`), and `anchors` (above: per bound parameter its `value`, `anchor` and resolved `source`), and `knobs.profiles` (above, knob profiles) were added to `swb.result/1` without a new version.
Only a sampled run or a replay has them, and the readers of results are scensim's own, changed
with the validator in the same commit.

`pilots.<entity>.composables` (issue 065, also without a new version): how far the pilot's
launch had loaded its composables at the run's end, from its console (`timeline.composables_state`):
under play_launch `{launcher, complete, loaded, declared, pending}` (`pending` the composables
still constructing), under ros2 launch `{launcher, complete, taken, answered}`; null for a pilot
with no console. A pilot is ready only once its launch's load is complete, so `complete` is
true for every pilot of a run that was judged.

Event types (fixed names): `collision.vehicle`, `collision.pedestrian`, `collision.static`,
`red_light`, `off_lane`, `stuck`, `route_complete`, `pilot.restart`, `stack.error`. The verdict
is `error` when the run cannot be judged for the stack's fault (a world server or bridge
error, a pilot that never became ready, SSv2 ending on an infrastructure error), `failed` when
SSv2 failed the scenario, `passed` otherwise.

**Judges** are versioned programs over a finished run, listed in `swb.yaml`:

```yaml
judges:
  - name: comfort                     # writes judges/comfort.json
    run: [python3, -m, my_judges.comfort]
    version: "1"
    on: [passed, failed]              # the default; error runs are not judged
    timeout: 120                      # s
    needs: [gap_trace]                # the stack records the gap trace (above)
```

`python3 -m scensim.gap oracle` and `python3 -m scensim.gap incident --incident N --context <log>`
are the gap tools as judges: they find the run's traces in `gap_trace/` and run
`gap_oracle` (verdict `failed` on a G4 disagreement class, `--fail-on never` for data only)
or `incident_judge` (which also needs a `/simulation/context` state log; nothing in the
workflow records one yet), and a run without a trace is the judge's `error`.

A judge gets the run directory as its last argument (and `SCENSIM_RUN_DIR`), runs in the project
directory and prints one JSON object. scensim adds `name`, `version`, `exit_code`, `duration_s`
and a `verdict`: the object's own `verdict` if it has one, else `passed` for exit 0 and
`failed` for exit 1; any other exit, no JSON object or a timeout is `error`, with the reason
in `message`. A judge's verdict is recorded beside the run's (the run line, `summary.csv`'s
`judges` column, a `judge` event in the timeline), never in place of it: the run's verdict
stays SSv2's, and the scoring stays with the judges.

The one exception is the contact judge, `physical_verdict` (roadmap 021, issue 189). It runs in
every project, listed or not, and **before** the verdict, wherever the run holds a contact
report. It adds its `carla_contact` testcase to the run's `junit.xml`, so a contact the
scenario does not declare (`csbExpectedContacts`) fails the run: with an actor at any
impulse, with the static world above 10 N*s (the floor is the static world's alone). Its
reason names up to three contacts, their impulses and the floor. A run the stack collected
no report for is an error (NoContactReport). A world whose `contact_report_dir` is off or the
user's leaves the run unjudged, with a WARN on its line. Listing it changes its arguments,
and it still runs once, before the verdict; `on`, `needs` and `timeout` are refused on it. A
project turns it off only by name and with a reason, `{name: physical_verdict, off: true,
why: "..."}`, which takes no other key, and `off`/`why` are refused on any other judge.

Some contacts the contact judge cannot observe at all (issue 345): a pedestrian posed with
physics off -- commanded on the tick gate (092 K12) or kinematic -- has no collider, so CARLA
reports nothing when the ego drives through it. From the run's gap trace, `physical_verdict`
names such entities "not observed" on its line and in the testcase's property `not_observed`,
instead of folding them into its pass. The built-in `box_gap` (issue 206: the declared boxes,
the batch's own score) decides contact with them: it runs whenever an entity is commanded (every
pedestrian and vehicle), or else for the not-observed entities alone. A physics-off vehicle or
prop keeps a kinematic collider and stays the contact judge's. The run line says which judge
decided (`contact: not observed by physical_verdict: 'walker' (physics off); box_gap decides`)
and names a disagreement about an entity both judge: box_gap failing on an observed one the
contact judge saw no contact with, or the contact judge failing on a pedestrian or vehicle
(its property `contacted`) that box_gap found clear.
Every run keeps the scenario it ran, `scenario.xosc`: the source's bytes, or the copy with a
layout's props and zones.

## Logs

```
<logs>/<project name>/
  stacks/<stack id>/stack.json  events.jsonl  proc/<group>/<process>.log
  runs/<run id>/   result.json resolved.yaml junit.xml timeline.jsonl   sample.json (sampled)
                   logs/<group>/<process>.log   record/   host.json
                   gap_trace/<time>_<episode>.jsonl   contacts/<time>_e<episode>.json
```

`<project>/runs` links to `<logs>/<project name>/runs`. Groups: `simulator`, `bridge`,
`relay`, `pilot-<entity>`, `scenario`, `judge`.

A **slice** is the byte range of a stack process's log between the run's start and end.
**timeline.jsonl**: one JSON object per line, `{t_wall, t_sim, group, event, ...}`, ordered by
wall time: run start/end, pilot ready, SSv2 milestones, judge events, and every log line at
WARN or above in any slice.

Levels: `result` (result, resolved, JUnit, timeline), `standard` (+ slices, SSv2's logs),
`full` (+ a rosbag of the key topics, `host.json` samples, a lockstep pilot's per-frame logs
`lockstep-*.jsonl`), `debug` (+ every topic).
Per-process ROS log levels (`logging.levels`, DEBUG on named groups as `logging.debug`) are
designed but not built; `project check` refuses both keys by name, so none is silently
ignored. `capture` records; `keep` prunes per verdict after it is known;
At `full` a `ros2 bag record` per pilot domain (pilots sharing a domain share one) records
the key topics (ego state, control command, vehicle status, detected objects, trajectory,
`/scensim/wheels`; `logging.topics` replaces the list) from the moment every pilot is ready until
SSv2 ends, into `record/<entity>/`; at `debug` every topic, the scenario domain's too
(`record/scenario/`). `ros2 run scensim run --capture <level>` records one run at that level and
keeps it whatever the verdict. `budget` (`{per_run: 2GB, total: 200GB}`) refuses a run or suite that cannot fit: `per_run`
times the runs to go must be free on the log disk and, with `total`, fit beside what the runs
directory already holds. `runs why <id>` prints the first WARN/ERROR with its
group.

## Examples

The working examples live in `src/scensim_examples/projects/`: `first_drive` (CARLA, one Autoware
ego), `multi_pilot` (Autoware, `carla_basic`, a `command` agent), `safety_suite` (AWF scenarios
across towns), `isaac_first_drive`, `road_physics` (Isaac surfaces), `simple_drive` (the
`simple` pilot, no Autoware), and the golf cart twin as
a package project in its own repository.
