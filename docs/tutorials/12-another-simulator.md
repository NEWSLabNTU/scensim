# Tutorial 12: The sampler with another simulator

**Goal**: drive a simulator that scensim does not wrap, esmini, from the sampler's records, and
read its results with scensim's coverage report. Your runner, about 130 lines, is all you
write; it imports nothing from scensim.

```
$ python3 run_esmini.py samples.jsonl -o rows.jsonl
50 records, 22 failed, 0 errors, to rows.jsonl (debug: aeb_storyboard_truth, ...)
$ scensim-sample coverage rows.jsonl
DEBUG, not an evaluation: ... (aeb_storyboard_truth; issue 234)
...
R1.rear_end.lead_brakes  surface=dry  50    50      22        44.0%  [31.2%, 57.7%]
```

## You will learn

- where the boundary sits: scensim gives you records, and you give back rows;
- how a record reaches a simulator that reads OpenSCENARIO, with the scenario file unchanged;
- why an ego whose brake reads the simulator's truth makes its rows debug rows, and what that
  changes.

## Before you start

- [Tutorial 8](08-sample-scenarios.md): sample records, weights and seeds. This tutorial is its
  exercise 3, worked through.
- [Tutorial 10](10-coverage.md): reading a coverage report.
- esmini, the OpenSCENARIO reference player (MPL-2.0), from its v3.12.2 release. Download
  `esmini-bin_Linux.zip` (sha256 `5fbbe09a5fcceaa140b45a5ea0bd28eb963c782a833bfb6757c62c8b08674ea1`),
  unzip it anywhere and name its binary:

  ```bash
  export ESMINI_BIN=<unzipped>/esmini/bin/esmini
  ```

  It runs headless on the CPU. No GPU, ROS or CARLA is needed.
- About 5 minutes. The 50 runs took under a second on a 32-thread workstation.

```bash
cd ~/scensim/src/scensim_examples/sampling/esmini
```

The directory holds:

- `lead_brake.xosc`: the scenario;
- `lead_brake_dist.xosc`: its base distribution, which only the sampler reads;
- `straight.xodr`: the road, written by `make_road.py`;
- `run_esmini.py`: the runner, which is your side of the boundary.

**The scenario.** A lead car and the ego drive at `ego_speed`, `gap` metres apart, bumper to
bumper. At `brake_time` the lead brakes at `lead_decel` to a stop. The ego's emergency brake is
in the storyboard itself: when the time to collision falls below 1.5 s, it brakes at 6 m/s^2,
the same law as the batch's `aeb_ttc`. esmini plays the file as it is.

## 1. Draw the records

```bash
scensim-sample draw lead_brake_dist.xosc -n 50 --seed 12 -o samples.jsonl
scensim-sample check samples.jsonl --scenario lead_brake.xosc
```

**Check**: 50 records, 0 problems. Each names the scenario by its path and sha256, its
category `R1.rear_end.lead_brakes`, and its four `values`.

## 2. Run them in esmini

```bash
python3 run_esmini.py samples.jsonl -o rows.jsonl
```

For each record the runner:

1. checks that `lead_brake.xosc` is still the file the record names (its sha256);
2. writes the record's values as OpenSCENARIO's own deterministic distribution with one set,
   and runs `esmini --osc lead_brake.xosc --param_dist <that file> --param_permutation 0
   --headless --fixed_timestep 0.05 --csv_logger ...`;
3. reads esmini's CSV log for the closest bumper-to-bumper gap between `ego` and `lead`;
4. writes one row, `{record, outcome: {score, failed, error, debug}}`. The score is that gap
   in metres, and 0 or less is a contact, which is a failure.

The scenario file is never edited, so a record's sha256 still names the file esmini played,
and the values reach esmini with all their digits.

**Check**: the line reads `50 records, 22 failed, 0 errors`.

## 3. Read the coverage report

```bash
scensim-sample coverage rows.jsonl
```

**Check**: the first line is `DEBUG, not an evaluation: ... (aeb_storyboard_truth; issue 234)`,
and the criticality table gives `R1.rear_end.lead_brakes`, cell `surface=dry`: 50 runs, 22
failures, a rate of 44.0 % in [31.2 %, 57.7 %].

**Why the report says DEBUG.** The ego's brake is a storyboard condition, and esmini evaluates
it on its own true positions. No sensor sits between the lead car and the brake. Under
scensim's rule, a pilot that reads the ground truth produces debug runs: the runner marks
every row `aeb_storyboard_truth`. The report still runs, so you can read it. It carries
`debug: true` and the marks, and no claim tool will cite it. This ego is a scripted stand-in.
A pilot that is evaluated reads the simulator's sensor-like output outside the storyboard.

## 4. Rerun one failure

```bash
python3 -c "
import json
for x in open('rows.jsonl'):
    x = json.loads(x)
    if x['outcome']['failed']:
        print(json.dumps(x['record'])); break" > one.jsonl
python3 run_esmini.py one.jsonl -o one_rows.jsonl --work one_runs
```

**Check**: the one row's score equals that record's score in `rows.jsonl` to the last digit
(-2.244747 m for record 46c06b26). esmini runs on a fixed step, and the record fixes every
value.

## What happened

**The boundary.**

| scensim provides | you write |
|---|---|
| `scensim-sample draw` and `check`: records with values, seeds, weights and the scenario's hash | the scenario for your simulator |
| `scensim-sample coverage`, and `search next` for a search: they read rows `{record, outcome}` | the runner: values in, rows out |

Nothing else of scensim runs here: no seats, no batch, no ROS, no judges.

**Why esmini.** It reads OpenSCENARIO, the sampler's own format, so the same file is the
scenario on both sides. A simulator with its own configuration format works the same way, but
your runner then maps `values` onto that format, and the record's scenario hash names a file
the simulator never read. Say so in your rows.

## Exercises

1. **Easy.** Draw with `--seed 13` and run again. Check: another rate, its interval
   overlapping this one (30 failures of 50, 60.0 % in [46.2 %, 72.4 %]).
2. **Medium.** Change the storyboard's 1.5 s to 2.5 s in a copy of the scenario, and draw
   again from the copy (the records then name the new file). Check: fewer failures (7 of 50
   with seed 12). Then rerun `one.jsonl` against the changed file. Check: its row is an error
   whose `why` names the changed sha256.
3. **Open.** Replace the storyboard brake with a controller of your own that reads esmini's
   OSI sensor output (`--osi_file`) instead of the truth. Check: your rows carry no debug
   mark, and the report has no banner.

## If it does not work

| Symptom | Fix |
|---|---|
| `no esmini: give --esmini or set ESMINI_BIN` | export `ESMINI_BIN` as above |
| `esmini exited ...` in a row's `why` | run the command from step 2 by hand in that record's directory under `esmini_runs/`; esmini's log is `esmini.txt` there |
| `... has changed since the record was drawn` | the scenario was edited after drawing: draw again from it |
| no `DEBUG` line in the report | the sampler predates issue 259: update scensim |

## Next

[Tutorial 9](09-search-for-failures.md) searches for failures. `search next` reads rows of
this shape, so a search spec over this scenario's variables can step on esmini's rows as it
does on the batch's, under the same debug banner.
