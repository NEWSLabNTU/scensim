# 267: The dataset's Town01 signal table misses seven of CARLA's lights

**Status:** open (243, 2026-12-03): documented; fix proposed below, not started. The dataset
change and its pin bump go to 133 before anything is published. **Severity:** medium. A CARLA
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

What is not known: how the dataset's table came to list no unmapped CARLA lights. It may
have been generated against a lanelet map or a CARLA that differed, or written by hand. The
dataset's history may say.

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

Not yet checked: whether `just run` and the `*-direct` recipes hit it. They start the world
server through `simulation.launch.xml`, whose `state_dir` also defaults to empty, but their
Town01 may come from somewhere other than this dataset. Not yet seen live either: a
rewritten `state/Town01/traffic_lights.yaml`. No project on this host has one, because the
trees that ran Town01 here have since been deleted. 246's conformance step, now given a
`state_dir`, will show the rewrite in its server log ("was ... from the resolved one; wrote").

## Proposed fix

Two ways:

1. **A regenerated table in a new dataset revision (recommended).** Run `scensim_carla_world
   --generate-signal-table <map dir>` against a stock CARLA 0.9.16 for every town in the
   dataset that has a table. It writes the dataset's form beside the map (issue 060). Diff
   each new table against the old one, publish a new revision of carla-town-autoware-maps,
   and bump the pin in each project's `scensim.lock`. The table stays a reviewable, versioned
   file, and a run needs no CARLA at fetch time.
2. **Generation at fetch time.** `scensim assets fetch` would produce the table itself. Fetch
   has no CARLA, though, and the table is resolved against CARLA's live lights. This would
   move the work to the first Initialize, which is what a `state_dir` already does, so it
   adds nothing over today's behaviour except for a server without one.

Option 1 also needs checking that the other towns' tables are not stale in the same way:
count each town's lights on a stock CARLA and compare with its table's `signals` plus
`unmapped.carla_opendrive_ids`. The dataset change and the pin bump go to 133 before
anything is published.

Meanwhile, 246's conformance step passes the world server a `state_dir`
(`/var/tmp/aeon/r246-work/conf246.sh`, `state_dir:=$O/state`), as a project stack does.
