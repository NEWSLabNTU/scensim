# 267: The dataset's Town01 signal table misses seven of CARLA's lights

> **On GitHub:** [#55](https://github.com/NEWSLabNTU/scensim/issues/55) since the cutover (2026-12-03). This file is history (doc-267); findings go there as comments.

**Status:** open (243, 2026-12-03): cause found; a candidate dataset revision is built and
not published. It goes to the user through 133 first, and so does the pin bump. **Severity:** medium. A CARLA
world server started without a `state_dir` refuses Town01 from the pinned map dataset, so a
bare launch and the conformance check cannot load it. Project stacks pass a `state_dir` and
rewrite the table there, which hides the problem. **Found:** 2026-12-03, by 243, when issue
246's conformance step refused Town01.

## What happened

Issue 246's chain starts its own CARLA 0.9.16 (Town01, Epic, RPC 2100), then the r246 tree's
world server on 5591 with a bare `ros2 launch scensim_carla_world
scensim_carla_world.launch.xml port:=5591 carla_port:=2100`, which passes no `state_dir`. It
then runs `scensim_world_check conformance --map <dataset>/Town01`. The world server refused
the world load:

```
FAIL  load a world: refused: Cannot prepare the map: The traffic light table
.../carla-town-autoware-maps/df499322639f279f588ff5f6fd661169027eb7a8/Town01/carla/traffic_lights.yaml
does not match CARLA's lights (`unmapped` differs; resolved: 29 mapped way(s) in 29 regulatory
element(s); unmapped: 0 lanelet, 7 CARLA). acb_bridge would publish the wrong lights.
```

The server's own log for the same load reads: "Traffic light matching: 29 lanelet element(s),
36 CARLA light(s), 29 newly mapped by position", then "7 CARLA traffic light(s) are not
referenced by the Lanelet2 map".

## The facts

- **Stock Town01 has 36 traffic lights.** A fresh CARLA 0.9.16
  (`~/Downloads/CARLA_0.9.16` on newslab-server243, unmodified since 2025-09-16), with Town01
  loaded at Epic, reports 36 `traffic.traffic_light` actors with OpenDRIVE ids 360 to 395. The
  count was the same 20 s and 120 s after RPC came up, so the lights were not still spawning.
- **The dataset's table maps 29 and lists none as unmapped.** `Town01/carla/traffic_lights.yaml`
  in carla-town-autoware-maps df499322 (the pin of `k13_platoon` and `demo`) has 29 `signals:`
  entries and `unmapped: {lanelet_way_ids: [], carla_opendrive_ids: []}`. Every revision in
  the host's cache has the same `unmapped:` block: 19d52699, 3814a747, 6b1bd8b9, 732fd615,
  df499322 and e9411350.
- **The check is not new.** `resolved_signals::check_table` compares the table's `unmapped`
  lists with the resolved ones and has done so since scensim_carla_world 11f9922
  (2026-11-19, issue 060). Nothing in scensim_carla_world between the 246 "before" tree
  (1b262cc) and main (9526534) touches signals.

**The cause is a map repair that left the table behind.** Dataset v2026.11c (Hub commit
3814a747, 2026-11-20) ran carla_map_gen's `far_traffic_lights` repair (9cb0241). The repair
removes a light element whose lights are all more than 60 m from its stop line. On Town01 it
removed seven, taking the lanelet map from 36 light elements to 29 (lanelet2_map.osm sha256
`3806627a...` to `a85836f5...`). The table lost those seven signals, but their CARLA ids were
not added to `unmapped`. carla_map_gen's repairs do not touch the table, so it was changed
outside them. The ids that v2026.11b's table (6b1bd8b9) maps and v2026.11c's does not are
exactly 360, 367, 371, 372, 378, 384 and 392. v2026.11b's table maps all 36, 360 to 395. The
generator itself is not at fault: `ResolvedTable` lists every CARLA light that no entry maps
(`unmapped_lights_are_listed_on_both_sides`).

## How project stacks hide it

`resolved_signals::decide` keeps a table that matches. A table that differs is rewritten when
the world server has a `state_dir`, and is a hard failure when it has none:

```rust
Check::Differs(why) if have_state_dir => Decision::Write(format!("{why} from the resolved one")),
Check::Differs(why) => Decision::Fail(why.clone()),
```

`scensim run` always gives the world server `state_dir: <project>/state` (`scensim.stack`,
and `scensim.world` lists `state_dir` as scensim's own key). So a project stack meets the
stale table, writes a corrected one to `<project>/state/Town01/`, and acb_bridge reads that
one. The run passes and the dataset's table is never corrected.

A world server without a `state_dir` refuses instead. The launch file's default is empty.
That covers a bare launch, as in 246's conformance step, and `scensim_world_check
conformance` against such a server.

`just run` and the `*-direct` recipes are not affected, although their world server also has no
`state_dir` (`simulation.launch.xml` defaults it to empty). Their Town01 is not the dataset's.
It is `$CARLA_MAPS/Town01`, by default `data/carla-autoware-bridge/Town01`, which
`scripts/download_maps.sh` fills from the carla-autoware-maps `tum-2024-06` release. That copy
has a different lanelet map: 72 `traffic_light` tags, 36 light elements (sha256
`a5346343d143b2dc...`). Its table maps 36 lights and lists none unmapped, which matches stock
CARLA, so the check keeps it.

That is also where the seven come from. The dataset's lanelet map (`a85836f51b628342...`) has
58 `traffic_light` tags, 29 light elements. Seven of CARLA's lights are really not referenced
by it, and the table should list them under `unmapped.carla_opendrive_ids` instead of
leaving that list empty.

Not yet seen live: a
rewritten `state/Town01/traffic_lights.yaml`. No project on this host has one, because the
trees that ran Town01 here have since been deleted. 246's conformance step, now given a
`state_dir`, will show the rewrite in its server log ("was ... from the resolved one; wrote").

## Proposed fix

The fix is smaller than regenerating the whole table. The 29 mapped entries are right for the
dataset's lanelet map. Only the `unmapped` list is wrong. The table's 29 `opendrive_id`s and
CARLA's 360 to 395 differ by seven lights, which the table should list:

```yaml
unmapped:
  lanelet_way_ids: []
  carla_opendrive_ids: ['360', '367', '371', '372', '378', '384', '392']
```

Steps:

1. Build the corrected table and check it against every CARLA light. Done 2026-12-03 as a
   candidate, not published. It is on the NAS under
   `autoveh/logs/267-signal-table/243/candidate-2026-12-03/`, with `SUMMARY.md`, the checks
   and the sha256s:
   - `Town01/carla/traffic_lights.yaml` changes only in `unmapped.carla_opendrive_ids`, which
     now lists the seven ids. Its sha256 goes from `e3a6f678...` to `2097b1f5...`.
   - `Town01_west_street_closed/carla/traffic_lights.yaml` is the same file, with the same fix.
   - The check that every one of Town01's 36 CARLA lights is mapped or unmapped, never both,
     fails on the published table (7 missing) and passes on the candidate.
2. Confirm it live: a world server without a `state_dir` loads Town01 from the candidate and
   reports the table matches. This needs CARLA on the GPU and waits for it. Town02's table,
   the dataset's only other one, is checked the same way then. Town05 has no table.
3. Publish a new revision of carla-town-autoware-maps and bump the pin in each project's
   `scensim.lock`. The dataset change and the pin bump go to 133 before anything is
   published.

Generating the table at fetch time was considered and is not proposed. Fetch has no CARLA,
and the table is resolved against CARLA's live lights, so the work would move to the first
Initialize. A `state_dir` already does that.

Meanwhile, 246's conformance step passes the world server a `state_dir`
(`/var/tmp/aeon/r246-work/conf246.sh`, `state_dir:=$O/state`), as a project stack does.

## A separate question: two Town01 lanelet maps

Two different Town01 lanelet maps are in use. The dataset's has 29 traffic light elements,
and projects run on it. The `tum-2024-06` download's has 36, and `just run` and the
`*-direct` recipes run on it. A scenario's verdict can therefore depend on which map it ran
on, for example where a light the other map does not have would stop the ego. That question is
for later and is not part of this issue's fix.
