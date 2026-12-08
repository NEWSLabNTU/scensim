# Tutorial 9: Search for failures

**Goal**: estimate how often an automatic emergency brake hits a pedestrian who steps out from
behind a parked van, when failures are too rare to find by drawing at random. The tool is an
adaptive search that runs each generation of variants in a batch on the CPU.

```
$ scensim-sample search report search
search e1_cs1_straight: done, stopped: the level reached the threshold
  ...
  failures 74 of 200: rate 0.0265 (se 0.00521), interval [0.0163, 0.0367] ...
```

## You will learn

- how the cross-entropy method moves a proposal toward the failure region;
- why the estimate comes from a fresh stage, and how its interval is read;
- what makes a score searchable;
- that a failure found in the batch is a sample record, which reruns exactly.

## Before you start

- [Tutorial 8](08-sample-scenarios.md): sample records, weights and seeds.
- The scensim source checkout of Tutorial 8, with PyTorch importable (`python3 -c "import
  torch"`). No GPU is needed.
- About 5 minutes. The search took about 3.5 min on a 32-thread workstation (load about 10,
  the system Python's PyTorch 1.8, 2026-12-08); the lidar is most of it.

```bash
cd ~/scensim/src/scensim_examples/sampling
```

The directory holds:

- `cs1_walker_search.xosc`: the scenario;
- `cs1_search.yaml`: the search;
- `straight_world.json`: the world;
- `make_straight_world.py`: the script that wrote the world.

**The scenario.** An ego approaches at `ego_speed`. A walker waits behind a van until the ego's
time to the crossing falls to `ttc_entry`. It then decides whether to take the gap, through a
published gap-acceptance model.

**The ego.** It is a point mass braking on time to collision (`aeb_ttc`), an invented pilot.
It reads its own pose from its sensors: a GNSS receiver with the bridges' noise and the pose
filter that seats use. It senses the walker through the car's lidar, as the seats pilot does
(issue 225): the Model 3's top lidar is cast against every box in the scene, and the pilot
brakes on the gap to the nearest point ahead in its lane. Each outcome names its
`walker_source` (`lidar`). No pilot reads the truth, so this directory's project (`--project
.`) is an evaluation (`purpose: evaluation`) and its runs carry no debug marks. Reading the
walker's true box (`--walker-source truth_debug`) or the ego's true pose (`--pose-source
truth_debug`) is a debug option, refused here: it needs a project whose `testbench.yaml` says
`purpose: debug`, and it marks each outcome. Which simulated frame the lidar sweep should see,
to match the cloud a seats pilot reads at the same step, is still to be pinned against a seats
capture (#225); until then the sweep sees the step's own frame.

**The world.** It is a straight three-lane road, so no map data is needed.

The base distribution of the five searched variables is invented. One of them, `accept_u`, is
the walker's own decision draw.

## 1. Start the search

```bash
scensim-sample search init cs1_search.yaml -o search
```

The command draws generation 0, 200 records, from the base distribution and writes
`search/g0.jsonl`.

**Check**: the command names `search/g0.jsonl` and says what to run next.

## 2. Run each generation, then let the search draw the next

```bash
stage=search/g0.jsonl
while [ -n "$stage" ]; do
  out=$(scensim search run search --on batch --world straight_world.json \
      --margin-k 1.0 --project .)
  stage=$(scensim-sample search next search --outcomes "${out#outcomes }" \
      | grep -o 'search/[a-z0-9]*\.jsonl' | tail -1)
done
```

**`scensim search run --on batch`** runs the search's current stage as one batch, one slot per
record, on the CPU. Each record gets a score: the closest gap between ego and walker, in
metres. A score of 0 or less is a contact, which is a failure. The scores go to
`search/<stage>.out.jsonl`, and the batch's own files to `search/<stage>.batch/`. Without
`--on batch` the same command runs the stage on this host's seats instead.

**`search next`** reads the scores. It refits the proposal to the elite (the 10 % with the
lowest scores) and draws the next generation, until the elite's level reaches 0. It then draws
a **fresh stage** from the final proposal, and the estimate comes from that stage alone.

A search can also stop without reaching 0 (issue 162). It stops after 20 generations (the
cap), or when the level has not moved for 5 generations (`stalled at level ...`; two levels
within 1e-9 m are the same level). Either way it still draws the fresh stage, but its report
then gives no rate (step 3).

**Check**: the loop ends by itself after a few generations. `search/` holds `g0.out.jsonl` up
to about `g5.out.jsonl`, and `fresh.out.jsonl`.

## 3. Read the estimate

```bash
scensim-sample search report search
```

**Check**: the report says `stopped: the level reached the threshold`. The level falls from
about 1.0 at g0 to 0 by g6. The fresh stage has 56 failures of 200: a rate of 0.0158, with an
interval of [0.0112, 0.0204] and n_eff 24 (measured 2026-12-08, as above).

The ego's pose does not enter this search. `aeb_ttc` brakes on the lidar's gap over its own
speed, as the seats pilot does, and reads no pose. In a project that says `purpose: debug`,
`--pose-source truth_debug` (the ego on its true pose) gives the same search to the last digit:
every level, and the same 56 fresh failures. Its outcomes are still marked
`pilot_truth_pose`.

The rate is the base distribution's failure probability. Each fresh record's weight (base
over proposal, capped at 10) corrects for having drawn where failures are frequent. The
interval is approximate. The exact upper bound below it is loose, because it charges every
failure the largest weight.

**When the search did not converge** (issue 162), the report says `not converged` and gives no
rate. That happens when the search stopped at the cap or on a stall, or when the fresh
failures' mean weight is 1 or more. A mean weight of 1 or more means the final proposal finds
failures no more often than the base does: the estimate is then no better than plain sampling
of the same size, and its normal interval hides how skewed it is. The fresh stage's estimate
is printed as a diagnostic only. For a rate, draw a plain Monte Carlo fallback from the base,
run it like a stage, and read it back:

```bash
scensim-sample search next search --fallback mc 10000   # writes search/fallback.jsonl
scensim search run search --on batch --world straight_world.json --margin-k 1.0 \
    --project .
scensim-sample search next search --outcomes search/fallback.out.jsonl
scensim-sample search report search    # the fallback's rate, with an exact interval
```

The report then gives the fallback's rate with Clopper-Pearson's exact interval, and the search
stays `not converged`. This tutorial's search converges: its failures' mean weight is well
under 1.

## 4. Rerun one failure

```bash
python3 -c "
import json
for o in open('search/fresh.out.jsonl'):
    o = json.loads(o)
    if o['outcome']['failed']:
        print(o['record']); break" > one.txt
scensim search run search --on batch --world straight_world.json --margin-k 1.0 \
    --project . --record "$(cat one.txt)" --out one
```

**Check**: the one row of `one/outcomes.jsonl` has the same score, to the last digit, as that
record's row in `search/fresh.out.jsonl`. The record's values and seeds determine
the run.

## What happened

The search is importance sampling with a proposal that it learns. Each generation moved the
proposal toward lower scores until the elite reached contact. The fresh stage then measured
the rate under that proposal and reweighted it to the base.

**What makes it searchable.** The search advances only if the score orders the draws by how
near they came to failing. Most draws end with the walker waiting, at a similar gap whether
it nearly went or not. Two changes from roadmap 092's earlier Town01 searches (K11c, K11d)
give the score an order:

- `accept_u`, the walker's decision draw, is searched as a variable;
- the score is sloped on the waiting branch (`--margin-k 1.0`): a walker that waited adds the
  margin by which it declined, in metres per logit.

With both, the level falls from 1.0 to 0.75 by g2 and 0.65 by g4, and reaches 0 at g6.
With `accept_u` alone (no `--margin-k`), it stays near 0.55 for all 20 generations: the search
stops at its cap, not converged (both measured 2026-12-08, with the lidar). With neither change,
it stayed near 0.55 for 13 generations, as K11c's did (measured before the lidar, #225).

## Exercises

1. **Easy.** Change `seed: 11` to `seed: 12` in `cs1_search.yaml`, remove `search` and `one`,
   and run again. Check: another estimate and interval. Compare the two intervals.
2. **Medium.** Run step 2 without `--margin-k 1.0`. Check: every level stays near 0.55, the
   search stops at the generation cap (20), and the report says `not converged`.
3. **Open.** Replay the fresh stage's failures on a CARLA seat with `scensim run --replay`
   (Tutorial 1's testbench, on Town01). Check: whether they still fail there is the
   batch-to-seats gap.

## If it does not work

| Symptom | Fix |
|---|---|
| `ModuleNotFoundError: torch` | install PyTorch for the system Python; a CPU build suffices |
| `... purpose: debug ...` with `--walker-source truth_debug` or `--pose-source truth_debug` | these read the truth: run them from a project whose `testbench.yaml` says `purpose: debug`, not this one |
| `... the stage has its outcomes ...` | the stage was run already: step the search with `scensim-sample search next` |
| `search/<stage>.batch: not empty` | a stage stopped half way: remove that directory and run step 2 again |
| `cs1_search.yaml: changed since the search started` | the spec was edited during a search: start again in a new directory |

## Next

[Tutorial 10: coverage](10-coverage.md), which reports what this search did and did not
cover.
