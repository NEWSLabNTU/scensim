# Tutorial 11: Replay batch failures on a seat

**Goal**: take failures that a search found in the batch and replay each one on CARLA, then
read the two results side by side. The lesson is which column measures what. A seat's pass is
only evidence about the batch when the pilot, the start and the judge are the batch's.

```
$ python3 tools/replay_table.py --records searches/k11c_fresh_failures.jsonl \
      --batch batch runs/*_replay
| # | record | seats verdict | v at pose (need) | hold m | batch decision | ...
| 0 | 5693d9f7 | failed | 7.986 (7.987772254437139) | 0.0 | 1.21 s, go | ...
...
the walker's decision agrees with the batch on 13 of 14
```

## You will learn

- why a seats replay of a batch record needs the batch's pilot (`aeb_ttc`), and what
  `carla_basic` measures instead;
- how a record whose ego starts at speed starts at it on a seat: CARLA's world server starts
  it at the record's pose and speed (issue 204), and `--pre-roll` remains for a server that
  cannot;
- how to check the alignment record by record: the walker's decision, its corridor entry
  (when, and the TTC then) and the ego's speed at the record's pose, not only the verdict;
- what `box_gap` judges, and why a commanded walker needs it (issue 206);
- what a knife-edge record looks like, and why one disagreement is a finding, not a bug.

## Before you start

- [Tutorial 9](09-search-for-failures.md): a search, its fresh stage and its failures.
- A seat with CARLA 0.9.16 (Tutorial 1) and the `k12_commanded` project's Town01 fetched
  (`scensim assets fetch .` in it).
- About 25 minutes: each replay takes about 40 s on a running stack.

## 1. The records and the batch's own trace

K11c's search (roadmap 092) ran CS1's gap-acceptance walker on Town01's street 6583. It used
the batch's invented emergency brake, `aeb_ttc`: hold the record's speed, then brake at 6 m/s^2
once the time to collision with the walker falls below 1.5 s. Its fresh stage failed 14
records, which the project keeps in `searches/k11c_fresh_failures.jsonl`. Rerun those 14 in
the batch on the CPU, with the truth exported, so every frame can be compared later:

```bash
cd ~/scensim/scenarios/projects/k12_commanded
python3 -m scensim_batch.map_export -o town01.json assets/maps/Town01
scensim search run searches/k11c_fresh_failures.jsonl --on batch --world town01.json \
    --out batch --truth
cat batch/run.json
```

The records file stands in for a search's directory: its records run in one batch into
`batch/`, and the scenario is the one the records name, found from the project.

**Check**: `batch/run.json` says `"failed": 13` and `"errors": 0`. In the batch, every one of the
14 walkers accepts the gap, and 13 are hit. On record 7f24e016 the ego stops 0.12 m short.
`aeb_ttc` senses the walker through the car's lidar (issue 225), and the lidar sees the walker's
near edge in the ego's path a frame or two before its true box would trigger the brake. With
`--walker-source truth_debug` (this project says `purpose: debug`) all 14 are hit, as when K11c
ran (measured 2026-12-08).

## 2. The wrong replay first: carla_basic

The project's ego is `carla_basic`, CARLA's BasicAgent. BasicAgent drives on CARLA's true
state of the car and of the actors around it, not on the car's sensors, so its inputs are
`ground_truth`. The project therefore says `purpose: debug`. Every run here is a debug run: it
is marked in `result.json`, and scensim's evaluation tools (coverage, claims, the gap oracle)
refuse to cite it. That suits this tutorial, which compares a seat with the batch and does not
evaluate a pilot. Replay one record with it:

```bash
scensim run --replay searches/k11c_fresh_failures.jsonl --index 0 --project . \
    --start-stack
```

**Check**: `failed`, by `box_gap` (gap -0.58 m to walker), and the walker's
`attachments/walker/decisions.jsonl` reads `appear`, `go`, `hesitate`, `resume`.

It fails as the batch's record did, but that says nothing yet about the seat:
- `carla_basic` starts from rest and drives at its own 30 km/h, whatever the record's
  `ego_speed`;
- it never brakes for walkers.

The walker saw another ego's approach, so this replay compares two different egos. (Before
issues 205 and 206, 243's carla_basic replay of the same 14 read 0 failures: the walker was
given the wrong file and seed, and the contact went unjudged.)

## 3. The batch's pilot on the seat

`simple_pilot` has an `aeb_ttc` mode that runs the batch's law. It keeps its own route and
steering. The project ships its config, `pilots/aeb_lidar.yaml`:

```yaml
aeb_ttc: {source: lidar, target_speed: $ego_speed}
max_speed_kmh: 60
```

Make it the ego in a copy of the project (`cp -r k12_commanded ~/k11c_seats`), with
`lifetime: run` so that each run's pilot reads that run's parameters:

```yaml
pilots:
  ego:
    kind: simple
    vehicle: tesla_model3
    lifetime: run
    args: {config: pilots/aeb_lidar.yaml}
```

`source: lidar` reads the car's top lidar, moved into `base_link` by its mount. `source:
truth_debug` (`pilots/aeb_truth.yaml`) reads the walker's true box from the truth stream
instead. It is a debug pilot: its runs are marked `debug`, they never count as an evaluation,
and a suite refuses it.

The law counts an obstacle only once it is inside the ego's corridor, the car's width plus
0.1 m, and does not predict anyone's motion. A walker crossing from the side therefore counts
only when it steps in, which can already be too late to stop. In #346 B it stepped in at a time
to collision of 0.63 s, so the brake latched at 0.66 s, and at 6 m/s^2 the car still met it
(scensim #354). `predict: crossing` (off by default, so the law stays the batch's) also watches
3 m beside the corridor up to 30 m ahead. It follows each side's nearest point over the last
three sweeps in the map frame, and counts a point that moves toward the corridor at 0.3 m/s or
more and would reach it before the car reaches it:

```yaml
aeb_ttc: {source: lidar, target_speed: $ego_speed, predict: crossing}
```

A parked car beside the lane does not move, so it does not count. The batch's search takes the
same with `--aeb-predict crossing`. Both numbers are invented, as the law's own are.

**Check**: `scensim testbench check .` passes and names nothing for the lidar pilot. With
`pilots/aeb_truth.yaml` it notes `pilots.ego: aeb_ttc truth_debug is a debug pilot ...`.

## 4. Start at the record's speed

The record's ego starts at `ego_speed`. CARLA's world server starts it there (issue 204): it
holds the car at the record's pose until the scenario starts, then sets it to the record's
speed along its heading. Nothing is moved, so the replay needs no flag:

```bash
scensim run --replay searches/k11c_fresh_failures.jsonl --index 0 --project . \
    --start-stack
```

**Check**: in the run's gap trace, the first frame with `npc_logic_started` reads the ego at
7.986 m/s for record 0 (the record's 7.988). The table in step 5 shows it as `v at pose`.

A world server without INITIAL_SPEED refuses that start by name. There,
`--pre-roll shift` moves the scene downstream by the distance `aeb_ttc` needs to reach the
speed (31.0 m and 5.9 s for record 0), since the record's start is 5 m after a T-junction
with no straight lane behind it. The run's result names the change in `replay.pre_roll`, and
its `check` is the ego's speed where it reaches the record's pose; below 0.95 of the record's
speed the run is an error. The record and its hash are unchanged either way.

## 5. Read it record by record

Run all 14 (a loop over `--index 0` to `13`). Then build the table, which pairs each seats run
with its batch slot by the record it replays:

```bash
python3 tools/replay_table.py --records searches/k11c_fresh_failures.jsonl \
    --batch batch ~/.local/state/scensim/logs/<project>/runs/*_replay
```

Read these columns, not the verdict first:
- **The walker's decision**: the batch's (gap at the decision, accept or reject) against the
  seats walker's events. They agree on 13 of 14.
- **Corridor entry**: when the walker's box first enters the ego's path, in s from the
  scenario's start, and the ego's time to collision then. On five records the TTC is 0 on both
  sides (the walker steps in with the ego upon it), so read the time too. On seats both are
  within 0.05 s of the batch's on every record that enters.
- **Speed at the record's pose**: within 0.003 m/s of the record's on all 14, and the pose held
  (0.0 m) before the start.
- **box_gap**: the ego's box-to-box gap to the walker, the batch's own score. 13 of 14 overlap,
  by 0.23 to 1.27 m. The batch's 13 overlap by 0.09 to 1.28 m, and its record 7f24e016 is
  0.12 m clear. Seats and batch both brake on a lidar here, but they differ by up to 1.2 m on a
  record. Which simulated frame the batch's lidar sweep should see is still open (issue 225),
  so read this column as that gap, not as agreement.

**Check**: the last line reads `the walker's decision agrees with the batch on 13 of 14`.

## 6. The judge that was missing

Before issue 206, those 13 runs *passed*.

A seat's contacts came only from `physical_verdict`, the contact impulses the world server
reports. A walker commanded on the tick gate reports none on CARLA, so the ego passed through
it.

`box_gap` now judges every run that commands an entity, built in, with no off switch. A gap at
or below 0 to a pedestrian or a vehicle fails the run.

**Check**: `judges/box_gap.json` in a failed run reads
`"message": "the ego's box meets walker (pedestrian): gap -0.5739 m ..."`.

## 7. The one disagreement

Record 1's walker accepts in the batch and rejects on the seat. It is a knife edge:
- in the batch it accepted by 0.054 in U (-4.120 against its threshold -4.174);
- on the seat it decided at a gap 0.041 s shorter, about 0.3 m of the ego's position at that
  frame, so U was -4.202 and it rejected.

The seat and the batch differ that little. That record's margin is smaller than the
difference.

**Check**: record 1's row reads `1.38 s, go` for the batch and `reject` for the seat, with a
seats `box_gap` of `0.46`: no contact.

## What happened

**The alignment.** With the batch's pilot, start and judge, the seat agrees with the batch on
13 of 14 records, and on the walker's corridor entry within 0.05 s. Every earlier mismatch
had a named cause: the pilot, the start (issue 204), the scenario and the record the walker
model was given (issue 205), and the judge (issue 206).

**Which column measures what.**

| column | measures |
|---|---|
| the batch, `aeb_ttc` on a point mass | the invented brake against the walker model, on the batch's physics |
| seats, `carla_basic` | another ego (from rest, its own speed, no brake): not the seat |
| seats, `aeb_ttc` (lidar) | the seat's fidelity to the batch, perception included: 13 of 14 agree |
| seats, `aeb_ttc` (truth_debug) | the same without perception, debug only: 13 of 14, the same 13 |

## Exercises

1. **Easy.** Replay record 1 with `source: truth_debug`. Check: its walker still rejects, and
   the run's line ends `[debug: aeb_ttc_truth_debug; not an evaluation]`.
2. **Medium.** Replay record 0 with `--pre-roll back` instead. Check: refused by name before any
   stack starts: `--pre-roll back: 2 lanes before lane 6583 (41654, 42296), 0 of them
   straight`. The T-junction's two lanes in are turns, which is why a server without
   INITIAL_SPEED replays this record with `--pre-roll shift`.
3. **Open.** Put the lidar pilot in a suite of the 14 replays. Check: a lidar suite runs. The
   same suite with the `truth_debug` config is refused by name.

## If it does not work

| Symptom | Fix |
|---|---|
| `pilot ego: its reset failed: aeb_ttc target_speed $ego_speed: no parameter ego_speed ...` | the pilot needs `lifetime: run` to read the run's parameters |
| `the stack ... was started from another project state ...; restart the stack` | `scensim stack . --stop`, then run again |
| `--pre-roll shift: ... past the lane's end` or `... turns more than 2 degrees` | the record's scene cannot shift on this street: `--pre-roll back`, if its lanes behind allow it |
| `--pre-roll: the ego was at ... m/s at the record's pose, under 0.95 x ...` | the pilot did not reach the record's speed: check its `max_speed_kmh` |
| `SetInitialSpeed ... (scensim issue 204)` from the bridge | the world server cannot start a car at speed: `--pre-roll shift` |
| `entity ego: Init speed ... kind autoware: an Autoware ego starts at rest ...` | an Autoware ego cannot start moving: a `kind: simple` pilot replays the record's start |

## Next

[Tutorial 1](01-first-drive.md) puts an autopilot on the seat. Once it drives, the same
replay compares the autopilot with the batch's invented brake, and from there with its batch
twin.
