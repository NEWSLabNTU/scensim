# Testing framework, step 8: implementation plan

**Goal.** Build the search, the failure archive and confirm (docs/design/testing-framework.md
section 11, step 8; sections 2.5 and 2.6): a bandit that picks which cell to search next, K11's
cross-entropy search within the cell, a MAP-Elites archive of the most critical run per bin,
ranked by the base's mass of the bin, and confirm, which reruns flagged records and a sample of
passed ones k = 3 times on seats and reports the agreement both ways. Accepted when a search of
the walker dart-out family on the batch, with the surrogate pilot, fills an archive whose
elites confirm on seats with their x/3, and the agreement both ways is reported with its counts.
Claims, attribution (section 2.7) and the comparison claim are out.

**Status.** Approved by the user 2026-12-02, with 133's leans on the two open points (the
bandit's reward, the pass sample's size; Self-review). Owners: 118 tasks 1 and 3, 139 task 2,
241 tasks 4 and 6, 243 task 5. Code lands in stacked gates, slots from 133.

**Architecture.** As in steps 1 to 7, the statistics are pure functions in `scensim_sampler` with
no simulator: the archive, the bin masses, the bandit and the confirm arithmetic. The search
loop is stepped from outside, as K11's is (`scensim-sample search init/next/report`,
sample-record.md section 10): a new `scensim-sample explore` drives one K11 search directory per
cell, the bandit choosing which one steps next, and any executor runs the draws and writes the
outcomes. Two executors exist: the batch (`scensim_batch/scripts/search_run.py`, a surrogate
pilot) and, new here, seats (`scensim search run`, through `scensim.run.run_suite`), the only
place Autoware runs. Confirm is a `scensim confirm` command over seats, built on K3's replay
(`scensim run --replay`) and its pairing (`scensim.sampled.fidelity`).

**Tech stack.** Python 3.10 (Humble) and 3.12 (Jazzy), numpy, scipy (`scipy.stats.beta`),
PyYAML, pytest. No new dependency.

**Spec.** [docs/design/testing-framework.md](../../design/testing-framework.md) sections 2.3
(the four streams), 2.5, 2.6, 7 (items 1 and 6), 9 (item 5) and UC3, UC4;
[sample-record.md](../../design/sample-record.md) section 10 (K11). It builds on the first
build's interfaces ([2026-12-02-testing-framework.md](2026-12-02-testing-framework.md)): task
1's `robustness`, task 2's result block, task 3's `system_under_test` and `same_system`, task
4's `classify`, task 6's counting by verdict and task 7's `gate_scalar`.

**Running tests.** As the first build's plan: in a worktree built from a clean environment, with
its `install/setup.bash` sourced, `python3 -m pytest -q <test file>`.

## Global constraints

- **Three streams, never mixed** (section 2.3). Search and confirm runs never enter a claim,
  and claim runs never seed a search. Every run line records its `stream` (`search`,
  `confirm`).
- **Rates from search** (section 7, item 1; section 9, item 5): only K11's fresh stage, or a
  draw whose proposal was fixed before it and whose weight is exact, counts toward a rate, and
  only as a **per-cell conditional** P(failure | cell). It becomes a joint only through the
  cell's `cell_mass` (K7). A batch-level joint over bandit-driven draws is refused by name. Every
  other search rate is printed as diagnostic. The headline rate is the claim stream's only.
- **The score** a search minimises is task 7's gate scalar over the run's safety requirements
  (robustness / scale, clipped at `GATE_CLIP`, the minimum); a run fails at a score at most 0.
  For `no_contact` alone at scale 1 m it is K11's closest gap, so K11's searches keep their
  meaning.
- **The archive**: MAP-Elites over 2 or 3 descriptors, each a **parameter** (a base variable or
  a derived value of the record) or a **behaviour** (measured from the run's truth trace). A bin
  keeps its most critical run (the lowest score); a tie keeps the earlier run. Bins are fixed
  before the search (each descriptor's `low`, `high`, `bins`); a value outside them, NaN or
  missing goes to the archive's `outside` list, never into an edge bin.
- **Ranking by the base** (section 2.5): a bin is ranked by the base's mass of it over the
  **parameter** descriptors, computed by drawing from the base (no runs), `mass_draws` 100 000 by
  default, with its binomial standard error. An archive with a behaviour descriptor ranks by
  the mass of the parameter descriptors' marginal bin and says so; one with only behaviour
  descriptors is not ranked, by name. Modes are ranked within their subtype only (UC3: no
  exposure weights across subtypes).
- **Where it runs** (section 2.5): Autoware's search runs on seats, or on the batch with a
  surrogate pilot whose failures are **candidates** for Autoware, marked so in the archive
  (`pilot: surrogate`), never reported as Autoware's.
- **One system under test per archive** (UC4): the archive records task 3's
  `system_under_test`; a run of another system is refused, by the key that differs. After a
  pilot update the archive is rebuilt, not reused; the old elites are replayed as a regression
  suite.
- **Confirm** (section 2.6): each flagged record runs k = 3 times on seats; the result is x/3.
  A mode is **reproduced** at x ≥ 1 and **stable** at x = 3. **Fixed** after 8 passes in a row
  ((2/3)⁸ = 0.039 < 0.05). **Agreement both ways**: a random sample of the records the batch
  passed also runs k = 3 on seats; its size and seed are declared before the first confirm run.
- **Errors in confirm**, by verdict as in task 6: a harness error is rerun, not counted (at most
  `harness_retries` 2 a slot, then the slot is `void`); toward **reproduced** only judged
  failures and pilot errors count (an unattributed error does not reproduce a mode); toward
  **fixed** any outcome but `passed` breaks the run of passes.
- **Determinism**: every random choice (the bandit's draws, K11's draws, the pass sample) is
  seeded from the spec's seed and the step's key, so a resumed search or confirm makes the same
  choices as an uninterrupted one.

## Review focus

The inputs and failure modes the spec implies that the acceptance tests alone would not catch,
most likely first. Each has its test in the owning task.

1. **A batch-level rate over bandit-driven draws.** The bandit moves the mixture of cells from
   step to step, so pooling the cells' fresh-stage estimates into one "P(failure)" is
   meaningless. `explore report` must give per-cell conditionals and joints through `cell_mass`
   only, and refuse the pooled number by name. Test in task 3:
   `test_no_pooled_rate_over_cells`. Issue 256 (2026-12-03): a cell whose scenario fixes its
   attributes has mass 1 within that scenario, not a share of the population, so its joint and
   any summed joint need declared exposure weights (`exposure:` in the explore spec); tests in
   test_explore.py's `Exposure`.
2. **Ranking by a behaviour descriptor, or by pointwise density.** Both depend on things the
   base does not fix (the pilot's behaviour, the parameterisation). Test in task 1:
   `test_behaviour_only_archive_not_ranked` and `test_mass_invariant_under_reparameterisation`
   (a descriptor given as x or as log x, bins mapped alike, gives the same masses within 3
   standard errors).
3. **An errored run's descriptors.** An errored run has no score and often no behaviour
   descriptor (no trace). It must not enter a bin, and a NaN behaviour value must not land in
   an edge bin. Test in task 1: `test_errored_and_nan_go_outside`.
4. **The unattributed error in confirm.** Counted as a failure toward "reproduced" it would
   confirm a batch mode on a harness fault mis-classed. Test in task 5:
   `test_unattributed_does_not_reproduce`; and it must break a "fixed" run of passes:
   `test_any_non_pass_breaks_fixed`.
5. **The pass sample chosen after the fact.** A sample of passed records picked after seeing
   seats results biases the miss rate. It is drawn and written before the first confirm run,
   from the declared size and seed, and a change after that is refused. Test in task 5:
   `test_pass_sample_frozen`.
6. **A resumed search diverging.** A crash between steps must not change which cell steps next
   or what it draws. Test in task 3: `test_resume_same_choices`.
7. **A run of another system entering the archive.** After a pilot or car change the old
   archive's bins mean something else (UC4). Test in task 1: `test_other_system_refused`.

## Tasks

| # | Task | Suggested owner | Depends on |
|---|---|---|---|
| 1 | Archive and bin masses | 118 | first build task 7 |
| 2 | Bandit over cells | 139 | none |
| 3 | Explore loop (`scensim-sample explore`) | 118 | 1, 2, K11 |
| 4 | Seats executor for search (`scensim search run`) | 241 | first build tasks 2, 3, 4 |
| 5 | Confirm (`scensim confirm`) | 243 | first build tasks 3, 4 |
| 6 | Step 8 end to end | 241 | 3, 4, 5 |

Tasks 1, 2 and 5 can start at once; 4 once the first build's tasks 2 to 4 are on main.

### Task 1: archive and bin masses

Suggested owner 118. Depends on the first build's task 7 (`gate_scalar`).

**Files.** Create `src/scensim_sampler/scensim_sampler/archive.py`,
`src/scensim_sampler/test/test_archive.py`.

**Interfaces.**
- Consumes: `scensim_sampler.Sampler` (drawing from the base), `gates.gate_scalar`,
  `gates.GATE_CLIP`.
- Produces:
  - `Descriptor(name: str, kind: str, low: float, high: float, bins: int, source: str)`,
    `kind` in `parameter`, `behaviour`; `source` names the record's variable or derived value
    (parameter) or the behaviour quantity (`brake_onset_delay`, `min_ttc`, `max_decel`);
  - `Archive(descriptors: tuple, system: dict, pilot: str)`, `pilot` in `under_test`,
    `surrogate`;
  - `Archive.bin_of(values: dict) -> tuple | None` (None when a value is outside, NaN or
    missing);
  - `Archive.insert(run: dict) -> str`, `run` = `{record_id, values, score, error, system,
    run}`, returning `new_failing_bin` (a failure, score at most 0, in a bin that held none),
    `elite` (new or replaced otherwise), `kept` (the bin's elite stays), `overflow` (a failure
    whose values are numbers outside every bin, kept in `Archive.overflow`; 133's call on 139's
    review), `outside` (a pass outside, or a NaN or missing value), `error` (not inserted,
    counted);
  - `Archive.elites() -> list[dict]` (per bin: the bin, its elite run, the runs it saw);
  - `bin_masses(sampler, descriptors, draws: int = 100_000, seed: int = 0) -> dict` (bin over
    the parameter descriptors -> `{mass, se}`, plus `outside`);
  - `Archive.ranked(masses) -> list[dict]` (elites by their bin's mass, largest first) or
    `ArchiveError` naming why it cannot rank;
  - `save(archive, path)`, `load(path) -> Archive` (schema `scensim.archive/1`);
  - `ArchiveError(ValueError)`.

**Steps.**
1. Failing tests:
   - `test_lowest_score_kept`: scores 0.5, -0.2, 0.1 into one bin keep -0.2; a tie keeps the
     earlier.
   - `test_errored_and_nan_go_outside` (review focus 3): an errored run is `error`, a NaN or
     out-of-range value is `outside`, and neither is in a bin.
   - `test_other_system_refused` (review focus 7): a run whose `system` differs by `car` raises
     `ArchiveError` naming `car`.
   - `test_behaviour_only_archive_not_ranked` (review focus 2).
   - `test_mass_invariant_under_reparameterisation` (review focus 2): a log-normal variable
     binned on x and on log x with mapped edges gives the same masses within 3 standard errors.
   - `test_round_trip`: `load(save(a))` equals `a`.
2. Run: expect FAIL.
3. Code: `archive.py`.
4. Run: expect PASS.
5. Commit: "scensim_sampler: the MAP-Elites archive and its bins' base mass (testing framework
   step 8)".
6. **Acceptance** `test_archive_acceptance`: on a synthetic score over two normal variables with
   a known failure region (score = a linear function, no simulator), 2000 runs drawn from the
   base fill the archive; every bin's elite has the lowest score among the runs in that bin; the
   bin masses of a 5 x 5 grid sum, with `outside`, to 1 within 1e-12 and each lies within 3
   standard errors of the product of the normal CDF differences.

### Task 2: bandit over cells

Suggested owner 139. Depends on nothing.

**Files.** Create `src/scensim_sampler/scensim_sampler/bandit.py`,
`src/scensim_sampler/test/test_bandit.py`.

**Interfaces.**
- Produces:
  - `reward(failed: bool, new_bin: bool) -> float` (the user's, 2026-12-02): **1.0** for a
    failure landing in a new archive bin, **0.5** for a failure in a bin already holding one
    (improving its elite or not), **0.0** for a pass (even a new or improved near-miss elite):
    the bandit chases failure modes, not margins. Task 3 calls it; the rule lives in one place;
  - `cell_key(cell: dict) -> str`: a cell's name, its canonical JSON (sorted keys); stable
    across processes and cell order, it keys `masses` (133, 2026-12-02);
  - `Bandit(cells: list[dict], masses: dict | None, seed: int)`: Thompson sampling, one
    Beta(1, 1) per cell, `masses` keyed by `cell_key`; a cell whose base mass is 0 is never
    chosen;
  - `Bandit.choose(step: int) -> dict` (the cell; its draws seeded by (seed, step));
  - `Bandit.update(cell: dict, reward: float)`: r in [0, 1], applied by the Bernoulli trick: a
    Bernoulli(r) draw, seeded by (seed, n) with n the update's ordinal (kept in the state), is
    added to the cell's Beta; a reward outside [0, 1] or an unknown cell is refused by name;
  - `Bandit.state() -> dict`, `Bandit.from_state(state) -> Bandit` (a resumed bandit chooses
    and updates as an uninterrupted one).

**Steps.**
1. Failing tests:
   - `test_zero_mass_never_chosen`: a cell with mass 0 is not chosen in 1000 steps.
   - `test_seeded`: two bandits with one seed and the same rewards choose the same cells.
   - `test_resume`: state after 50 steps, restored, chooses as the original for 50 more.
   - `test_reward_levels`: `reward` gives 1, 0.5, 0 and 0 for (failed, new bin), (failed, known
     bin), (passed, new bin) and (passed, known bin).
   - `test_fractional_reward`: a constant reward of 0.5 over 4000 updates gives a posterior
     mean within 0.03 of 0.5.
2. Run: expect FAIL.
3. Code: `bandit.py`.
4. Run: expect PASS.
5. Commit: "scensim_sampler: the bandit over cells (testing framework step 8)".
6. **Acceptance** `test_bandit_acceptance`: five simulated cells (seed 0) whose steps give 1,
   0.5 or 0 with chances (0.02, 0.03), (0.05, 0.05), (0.05, 0.05), (0.1, 0.1), (0.25, 0.15):
   after 2000 steps the best cell has at least 0.7 of the pulls, and every cell has at least
   10 (no cell starved).

### Task 3: explore loop

Suggested owner 118. Depends on tasks 1 and 2 and K11 (`scensim_sampler.search`).

**Files.** Create `src/scensim_sampler/scensim_sampler/explore.py`,
`src/scensim_sampler/test/test_explore.py`; modify `src/scensim_sampler/scensim_sampler/cli.py`
(`explore`).

**Interfaces.**
- Consumes: `search.init`, `search.next_step`, `search.report` (one K11 directory per cell);
  task 1's `Archive`, `bin_masses`; task 2's `Bandit`.
- Produces:
  - the spec (`explore: 1`): `id`, `scenario`, `model`, `cells` (each a K11 cell: the
    constraints or fixed values that pin it), `variables`, `n`, `seed`, `steps` (the bandit's
    budget), `descriptors`, `requirements` (names, for the score), `pilot` (`under_test` or
    `surrogate`);
  - `scensim-sample explore init spec.yaml -o dir` (the K11 directory of each cell, the
    archive, the bandit, the first cell's draws);
  - `scensim-sample explore next dir --outcomes out.jsonl` (the outcomes of the drawn records:
    `{record, outcome: {score, error, descriptors, system}}`; updates the archive, gives the
    bandit the step's reward, task 2's `reward(failed, new_bin)` with `failed` true when any of
    the step's runs failed and `new_bin` when any returned `new_failing_bin` or `overflow` (a
    failure outside every bin is a mode the grid did not foresee, the most novel there is: reward
    1, 133's call), steps that cell's K11 search, chooses the next cell and writes its draws; a
    repeat after a kill between the cell's state and the explore's finishes the step without
    taking its runs into the archive twice, and a cell of base mass 0 is never open; 139's
    review);
  - `scensim-sample explore report dir [--json]` (schema `scensim.explore/1`; the archive's
    `grid_too_small` when its overflow list is not empty: per cell its K11
    report, its conditional rate where K11's fresh stage gave one and its joint through
    `cell_mass`; the ranked archive; the bandit's pulls);
  - `explore.load_dir(dir) -> dict`.

**Steps.**
1. Failing tests, with K11's tests' synthetic scenario and a fake scorer:
   - `test_no_pooled_rate_over_cells` (review focus 1): the report has no field that pools
     cells, and asking for one (`--pooled`) is refused naming section 2.5.
   - `test_resume_same_choices` (review focus 6): stopping after step 3 and running `next` from
     the saved directory gives the same cells and record ids as an uninterrupted run.
   - `test_outcome_needs_descriptors`: an outcome missing a declared behaviour descriptor goes
     to the archive's `outside`, and the step says so.
   - `test_stream_is_search`: every drawn record's `search` block names the explore id and its
     cell.
2. Run: expect FAIL.
3. Code: `explore.py` and the `explore` subcommand.
4. Run: expect PASS.
5. Commit: "scensim_sampler: the explore loop, the bandit over K11's cells (testing framework
   step 8)".
6. **Acceptance** `test_explore_acceptance`: on the synthetic scenario, three cells of which one
   holds the failure region, 20 bandit steps of n = 200 (fake scorer, seed 0): the failing
   cell's search ends (its fresh stage done), the bandit's posterior mean is highest there, the
   archive holds at least one elite with score at most 0 in it, and that cell's fresh-stage
   conditional rate lies within its interval of the true one. (Changed when built, accepted by
   133: the draft asked that the failing cell get the most steps, which cannot hold. A K11
   search ends at its fresh stage, and the failing cell, whose level reaches the threshold
   first, ends first and is not chosen again, while the cells that never fail keep stepping to
   the generation cap.)

### Task 4: seats executor for search

Suggested owner 241. Depends on the first build's tasks 2 (the result's requirement block), 3
(`system_under_test`) and 4 (`classify`).

**Files.** Modify `src/scensim/scensim/cli.py` (`search` in `COMMANDS`); create
`src/scensim/scensim/search_seats.py`, `src/scensim/test/test_search_seats.py`.

**Interfaces.**
- Consumes: an explore (or K11) directory's drawn records; `scensim.run.run_suite(ctx, specs,
  suite_dir=None, resume=False, retry=None)`; `requirements.resolve`; `gates.gate_scalar`;
  `claim.system_under_test`; `error_classes.classify`.
- Produces: `scensim search run <dir> [--seat N] [--testbench T]`: runs every record of the
  current stage on seats, then writes `<dir>/<stage>.out.jsonl` in `explore next`'s format; each
  run line `{record, run_dir, stream: "search", host, seat, score, error, error_class,
  descriptors, system}`; `outcomes_from_seats(run_dirs, requirements, descriptors) -> list`.
- Behaviour descriptors from the truth trace (`brake_onset_delay`: s from the hazard's onset to
  the ego's first deceleration over 1 m/s²; `min_ttc`, `max_decel`), NaN when undefined.

**Steps.**
1. Failing tests, with a fake runner writing canned results and traces:
   - `test_score_is_gate_scalar`: a run with `no_contact` 0.8 m and `ttc_min` 0.3 s (scales 1)
     scores 0.3.
   - `test_error_has_no_score`: an errored run has `score: null`, `error: true` and its class.
   - `test_retry_never_passed`: `runner` is called with `retry == {}`.
   - `test_stream_search`: every line has `stream == "search"`, `host`, `seat`.
2. Run: expect FAIL.
3. Code: `search_seats.py` and the `search` subcommand.
4. Run: expect PASS.
5. Commit: "scensim: search on seats (testing framework step 8)".

### Task 5: confirm

Suggested owner 243. Depends on the first build's tasks 3 and 4.

**Files.** Modify `src/scensim/scensim/cli.py` (`confirm`); create `src/scensim/scensim/confirm.py`,
`src/scensim/test/test_confirm.py`.

**Interfaces.**
- Consumes: an archive (task 1) or a K11 report's failures, a batch's outcomes JSONL;
  `scensim.run.replay_specs`, `run_suite`; `scensim.sampled.fidelity`; `classify`;
  `same_system`.
- Produces:
  - `scensim confirm open <archive.json | outcomes.jsonl> --k 3 --pass-sample M --seed S`
    (M default 20, the user's):
    writes `confirms/<id>/plan.json` (the flagged records, the pass sample drawn now, k, seed)
    and its sha256;
  - `scensim confirm run <id> [--seat N]`: each slot (record, repeat) on seats by replay, a
    harness error rerun up to `harness_retries` (2), `confirms/<id>/runs.jsonl` lines `{record,
    repeat, run_dir, stream: "confirm", host, seat, outcome, error_class}`;
  - `scensim confirm until-fixed <id> <record>`: replays one record until 8 passes in a row or
    a failure (UC4);
  - `report(confirm_dir) -> dict` (schema `scensim.confirm/1`): per flagged record x/3,
    `reproduced` (x ≥ 1), `stable` (x = 3); the agreement both ways: flagged records that
    reproduce (count, share, Clopper-Pearson 95 %) and sampled passed records that fail on
    seats (count, share, interval); slots `void`; the system under test.

**Steps.**
1. Failing tests, with a fake runner of known per-record failure chances:
   - `test_x_of_k`: outcomes failed, passed, failed give x = 2, reproduced, not stable.
   - `test_unattributed_does_not_reproduce` (review focus 4): three unattributed errors give
     x = 0.
   - `test_any_non_pass_breaks_fixed` (review focus 4): 7 passes, an unattributed error, then
     8 passes: fixed after the second run of 8, not the first.
   - `test_harness_rerun`: a harness error is rerun; three in a slot make it `void`.
   - `test_pass_sample_frozen` (review focus 5): changing `plan.json` after the first run makes
     `confirm run` refuse, naming the sha256.
2. Run: expect FAIL.
3. Code: `confirm.py` and the `confirm` subcommand.
4. Run: expect PASS.
5. Commit: "scensim: confirm on seats, k = 3, and the agreement both ways (testing framework step
   8)".
6. **Acceptance** `test_confirm_acceptance` (fake runner, seed 0): a mode failing with chance
   1/3 is called fixed in at most 0.05 of 10⁴ simulated regressions (expected 0.039); the
   counts of x/3 over 50 records with chances 0, 1/3, 1 match a hand count from the canned
   outcomes.

### Task 6: step 8 end to end

Suggested owner 241. Depends on tasks 3, 4 and 5.

**Files.** Create `docs/measurements/<date>-testing-framework-step8.md`; no code unless the run
finds a defect (then an issue, numbered by 133).

**The scenario must load on seats** (241, 133, 2026-12-03). Step 2 replays the batch's records
on seats, so the scenario the batch explores must name a map a seat can load.
`cs1_walker_search.xosc` sits on the sampling examples' synthetic straight road
(`maps/town_street`, `make_straight_world.py`), which no simulator has: it is batch only, and its
records cannot be confirmed. Task 6 runs on its Town01 twin, `scenarios/projects/k12_commanded/
scenarios/cs1_town01_k11d.xosc` (the same cell attributes and variables, plus `street`), with
the batch's world exported from Town01 and the seats testbench a copy of k12_commanded whose ego
is the simple pilot in aeb_ttc mode on the car's top lidar (`source: lidar`, Tutorial 11). The
user's rule (2026-12-03): no ground truth in the autopilot; it uses the simulated vehicle's
sensors, so `source: truth_debug` is not used. Confirm therefore tests whether the batch's
failures carry over to a perceiving pilot (Tutorial 11's lidar column: 13 of 14 agreed), and the
predictions name that carry-over rate. The straight-world runs made first (r1, r2) stay
batch-only results.

**Steps.**
1. On the batch, with the surrogate pilot (`aeb_ttc` point mass): explore the walker dart-out
   search scenario's cells (`src/scensim_examples/sampling/cs1_walker_search.xosc`, batch only;
   on Town01 its twin, above:
   illumination x surface) with descriptors `ttc_entry`, `ego_speed`
   (parameter) and `brake_onset_delay` (behaviour), 30 steps of n = 200, `pilot: surrogate`.
2. Confirm the archive's elites with score at most 0 (at most 20, by bin mass) and a pass sample
   of 20 on seats with the `simple` pilot, k = 3.
3. Record: the archive ranked by bin mass, each elite's x/3, the agreement both ways with its
   counts and intervals, the bandit's pulls per cell, and the wall time.
4. **Acceptance (section 11, step 8)**: the archive holds at least one elite marked
   `surrogate` with its bin mass; every flagged elite has its x/3; the agreement both ways is
   reported with counts; `explore report` refuses a pooled rate; no search or confirm run
   appears in a claim's `runs.jsonl`.

## Self-review

- **Spec coverage.** Section 2.5: the bandit (task 2), K11 within a cell and the score (task 3),
  the archive and ranking by base mass (task 1), seats and the surrogate (tasks 3, 4), rates per
  cell only (task 3). Section 2.6: k = 3, reproduced, stable, fixed after 8, agreement both
  ways (task 5). UC3 is task 6; UC4's regression is task 5's `until-fixed` and task 1's refusal
  of another system.
- **Left to the builder by the spec, fixed here** (section 10): the bandit (Thompson sampling,
  fractional rewards by the Bernoulli trick; 139), the descriptor bins (declared in the spec,
  equal width between `low` and `high`), the behaviour quantities (`brake_onset_delay`,
  `min_ttc`, `max_decel`), the pass sample (declared size, drawn at `open`).
- **Decided by the user** (2026-12-02, 133's leans). The bandit's reward: 1 for a failure in a
  new archive bin, 0.5 for failures only in known bins, 0 for none, so breadth is worth twice
  depth (task 2). The pass sample: 20 batch passes (task 5's `--pass-sample` default), which
  bounds the miss rate at 0.14 (one-sided 95 %, Clopper-Pearson) when none of the 20 fails on
  seats; a tighter bound needs more seats hours (each confirm slot is about 2 minutes, section 3;
  20 records x 3 is about 2 hours).
- **Types.** `Descriptor`, `Archive`, `Bandit` and the run lines are each defined once and
  consumed by name; the streams are `search` and `confirm` everywhere.
