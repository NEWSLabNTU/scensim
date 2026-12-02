# Testing framework, first build: implementation plan

**Goal.** Build the claim path end to end (docs/design/testing-framework.md section 11, steps 1
to 7): requirements and their margins, the claim spec and claim stream, automatic error
classing, the zero-failure and mixture tests, the gates, the claim report, and the coverage
changes. Accepted when the `simple` pilot passes a zero-failure claim at p₀ = 0.05 on seats and
fails one it cannot meet. Search, archive, confirm (step 8) and the later phase are out.

**Architecture.** Requirements are evaluated after a run from its truth trace
(`scensim.truth`), and their robustness lands in `result.json`. The statistics (tests, gates,
coverage) are pure functions in `scensim_sampler`, next to K7's estimators, with no simulator.
A new `scensim claim` command opens a claim spec, runs its stream through the existing suite
runner (`scensim.run.run_suite`), steps the test after every run, and writes the report.

**Tech stack.** Python 3.10 (Humble) and 3.12 (Jazzy), numpy, scipy (`scipy.stats.beta`,
`scipy.special.betainc`), PyYAML, pytest; the lanelet bounds from `scensim_batch.map_export`;
box geometry from `gap_geometry.signed_distance` (loaded as `scensim.truth` loads it).

**Spec.** [docs/design/testing-framework.md](../../design/testing-framework.md), approved
2026-12-02 (cfed67d4).

**Running tests.** In a worktree built from a clean environment, with its `install/setup.bash`
sourced: `python3 -m pytest -q <test file>`. A bare pytest without the install gives false
failures.

## Global constraints

- α = 0.05 for every claim; p₀ is the claim's, the tests are checked at p₀ = 0.01 and 0.05.
- Family: headline plus m critical cells, each at α' = α/(m + 1) (Bonferroni).
- Zero-failure n = ⌈ln α' / ln(1 − p₀)⌉: 299 (p₀ 0.01, m 0), 368 (m 1), 408 (m 2), 459 (m 4);
  59, 72, 80, 90 at p₀ 0.05.
- Mixture e-process (uniform prior over p₁ in [0, p₀]) at p₀ 0.01, α 0.05: holds at 449, 683,
  882 runs with 0, 1, 2 failures; 535 at 0 failures with m = 1.
- Refuted: the mirror mixture (uniform over p₁ in [p₀, 1]) reaching 1/α'.
- Outcomes: `open` (the stream still running), `holds`, `not_shown`, `refuted`, `void` (with
  its reason).
- Harness cap: 2 % of the claim's runs by default, declared in the spec; per cell, void when the
  one-sided 95 % Clopper-Pearson lower bound on the cell's harness rate exceeds the cap (1 of 5
  gives 0.0102, under 0.02).
- Exchangeability gate: level 0.01 shared by Bonferroni over its tests (early half against late
  half within each stack; one k-sample test across stacks when there are two or more).
- Gate scalar: minimum over the claim's safety requirements of robustness / scale; errored runs
  left out.
- A run fails a requirement at robustness ≤ 0; `always` is the minimum of step margins,
  `eventually ... before T` the maximum up to T.
- Error classes: `pilot` (a failure), `harness` (excluded, replaced by a fresh draw),
  `unattributed` (a failure). Today's 57 reasons: 31, 23, 3.
- Retry is refused in a claim; a spec is frozen at opening (its sha256); reclassing after the
  first result is refused.
- Coverage: a cell or t-tuple is covered at 3 judged runs; seeds-not-applied runs enter, marked.
- Confirm k = 3 and "fixed after 8 passes" belong to step 8 and are not built here.

## Review focus

The inputs and failure modes the spec implies that the acceptance tests alone would not catch,
most likely first. Each has its test in the owning task.

1. **An NPC pilot's error carries `error.kind: pilot`** (results.py marks any "pilot <entity>"
   message so). Classed by kind alone, "pilot lead is not coming up" would count against the
   pilot under test. Test in task 5: `test_npc_pilot_error_is_harness`.
2. **A lost run** (a draw with no run directory, a host that died) must count as an
   unattributed failure, not shrink n. Test in task 8: `test_lost_draw_counts_as_failure`.
3. **TTC degenerate geometry**: both stopped, the other behind, a closing speed of 0. The margin
   must be the cap minus τ, never NaN or an exception. Test in task 1:
   `test_ttc_not_closing_is_capped`.
4. **The e-process underflows** at large n: p₀ᵏ(1 − p₀)ⁿ⁻ᵏ is below 1e-308 near n = 70 000 at
   p₀ 0.01. It must run in log space. Test in task 6: `test_mixture_log_space_large_n`.
5. **Ties in the gate**: robustness clipped at a cap makes every scalar equal, and an odd n has
   no even halves. The gate must pass (p = 1) on ties and put the middle run in the late half.
   Test in task 7: `test_gate_ties_and_odd_n`.

## Tasks

| # | Task | Owner | Depends on |
|---|---|---|---|
| 1 | Requirement evaluator | 139 | none |
| 2 | Requirements in a run: resolution and result block | 241 | 1 |
| 3 | Claim spec and system under test | 243 | none |
| 4 | Error reason table and classifier | 243 | none |
| 5 | Classifier acceptance on today's 57 | 243 | 4 |
| 6 | Zero-failure and mixture tests | 118 | none |
| 7 | Gates | 118 | none |
| 8 | Claim stream runner (`scensim claim open, run`) | 241 | 2, 3, 5, 6, 7 |
| 9 | Claim report and end-to-end acceptance | 241 | 8 |
| 10 | Coverage changes | 118 | none |

Tasks 1, 3, 4, 6, 7 and 10 can start at once.

### Task 1: requirement evaluator (step 1)

Owner 139. Depends on nothing.

**Files.** Create `src/scensim/scensim/requirements.py`, `src/scensim/scensim/requirements.yaml`
(the catalogue), `src/scensim/test/test_requirements.py` (hand-made traces written with
`test_truth.py`'s helpers).

**Interfaces.**
- Consumes: `scensim.truth.load(run_dir, require_end=False) -> list`,
  `scensim.truth.boxes(trace, frame) -> dict`, `gap_geometry.signed_distance(a, b) -> float`,
  `scensim_batch.map_export.export(map_dir) -> dict` (`lanelets[id].left_bound/right_bound`).
- Produces:
  - `Predicate(quantity: str, op: str, threshold: float, args: dict)`;
  - `Requirement(name: str, kind: str, temporal: str, predicates: tuple, horizon_s: float |
    None, scale: float)`, `kind` in `safety`, `quality`; `temporal` in `always`, `eventually`;
  - `catalogue() -> dict[str, Requirement]`;
  - `parse(spec: dict | str) -> Requirement`, accepting exactly three forms (139's T1,
    pinned 2026-12-02):
    1. a catalogue name: `"no_contact"` (`no_contact`, `ttc_min`, `in_lane`,
       `comfort_decel`, `reach_goal`);
    2. a catalogue name with arguments, no `always` or `eventually` key, the arguments merged
       into each predicate's: `{"name": "reach_goal", "args": {"goal": [120.0, -5.0]}}`
       (`reach_goal` needs `args.goal`);
    3. a one-level user formula: `name` (default `formula`), `kind` (`safety` or `quality`,
       default `safety`), `scale` (> 0, default 1.0), exactly one of `always` or
       `eventually` holding a predicate or a list of them (a list is "and", the minimum of
       their margins), and for `eventually` an optional `before` (T, s from the first
       frame; the dataclass field is `horizon_s`). A predicate is `"<quantity> <op>
       <threshold>"` or `{quantity, op, threshold, args?}`; quantities `gap`, `ttc`
       (`args.cap_s`), `lane_margin`, `ax`, `goal_distance` (`args.goal`); ops `>`, `>=`,
       `<`, `<=`. Example: `{"name": "keep_3m", "always": ["gap > 3"]}`.

    Nesting, an unknown quantity, op or name raise `RequirementError` naming it;
  - `margins(req, traces, map_dir=None) -> list[tuple[float, float]]` ((sim_time, margin) per
    frame);
  - `robustness(req, traces, map_dir=None) -> float`;
  - `RequirementError(ValueError)`.

**Built-in quantities.** `gap` (min over others of `signed_distance`, box to box, m; +∞ when
the run has no other entity, kept unclipped here, task 7 clips it); `ttc`
(gap / closing speed, closing speed from consecutive frames' centres over sim_time; +∞ when not
closing or the other is not on the shared path, clipped at `cap_s`); shared path: the other's
centre lies in the lanelet containing the ego's centre or its successor ahead, and ahead of the
ego along its heading; `lane_margin` (min over the ego box's corners of the signed distance
inside the lanelet polygon containing the ego's centre, m); `ax` (longitudinal acceleration from
consecutive speeds); `goal_distance` (m to the goal pose, for `reach_goal`).

**Steps.**
1. Failing tests in `test_requirements.py`:
   - `test_catalogue_names`: `catalogue()` has exactly `no_contact`, `ttc_min`, `in_lane`,
     `comfort_decel`, `reach_goal`; `comfort_decel.kind == "quality"`, the others `safety`.
   - `test_always_is_min_eventually_is_max`: on a hand trace with margins 3, 1, 2,
     `always` gives 1; `eventually` with horizon covering all gives 3, and with a horizon
     ending after the first frame gives 3.
   - `test_contact_gives_nonpositive`: a trace whose boxes overlap at one frame gives
     `robustness(no_contact) <= 0`.
   - `test_ttc_not_closing_is_capped` (review focus 3): both stopped, then the other behind:
     margin equals `cap_s - tau`, finite.
   - `test_lane_margin_hand`: an ego 0.4 m inside a 3.5 m lanelet's right bound gives 0.4 within
     1e-6.
   - `test_nested_refused`: `parse({"always": {"eventually": ...}})` raises `RequirementError`
     naming "nesting".
   - `test_no_ego_frames_refused`: an empty trace raises `RequirementError("no ego frames")`.
2. Run: expect FAIL (module missing).
3. Code: the dataclasses and functions above in `requirements.py`; the catalogue in
   `requirements.yaml` with τ = 2.0 s, `cap_s` = 10 s, `a_comfort` = 3.0 m/s², and scales 1 m
   (`no_contact`), 1 s (`ttc_min`), 0.5 m (`in_lane`), 1 m/s² (`comfort_decel`), 10 m
   (`reach_goal`).
4. Run: expect PASS.
5. Commit: "scensim: requirements and their margins over the truth trace (testing framework step
   1)".
6. **Acceptance (section 11, step 1)**: `test_no_contact_matches_closest`: on traces written
   with `test_truth.py`'s helpers (`entity`, `frame`, `write`) for three cases (boxes
   overlapping, a 1.5 m gap, two cars side by side), `robustness(catalogue()["no_contact"])`
   equals `truth.closest(traces)["gap"]` within 1e-9.

### Task 2: requirements in a run (step 1, recording)

Owner 241. Depends on task 1.

**Files.** Modify `src/scensim/scensim/project.py` (suite key `requirements`),
`src/scensim/scensim/run.py` (evaluate after the run), `src/scensim/scensim/results.py`
(`RunResult.requirements`, `problems`); create `src/scensim/test/test_run_requirements.py`.

**Interfaces.**
- Consumes: task 1's `parse`, `robustness`, `catalogue`.
- Produces: `resolve(scenario_names: list[str], suite: list, goal: list[float] | None = None)
  -> Resolved`, in `requirements.py`, where `Resolved(requirements: tuple, sha256: str,
  overrides: list[dict])`; `goal` (the run's goal, x and y) is merged as `args.goal` into every
  `goal_distance` predicate that has none, and a `reach_goal` left without one is refused;
  the result block `requirements: {sha256, overrides: [{name, scenario, suite}],
  items: {name: {kind, robustness, passed}}}`.
- The scenario declares names in its `FileHeader` property `scensim.requirements` (comma
  separated); a suite's `requirements:` entry with the same name replaces it.

**Steps.**
1. Failing tests:
   - `test_suite_overrides_by_name`: scenario `no_contact,ttc_min`, suite `ttc_min` with τ 3.0:
     resolved τ is 3.0 and `overrides == [{"name": "ttc_min", "scenario": ..., "suite": ...}]`.
   - `test_resolved_hash_stable`: the same inputs give the same `sha256`; a changed threshold
     gives another.
   - `test_goal_injected_into_reach_goal`: `resolve(["reach_goal"], [], goal=[120.0, -5.0])`
     gives `args.goal == [120.0, -5.0]`; a suite's own goal is kept; no goal is refused.
   - `test_result_block_validates`: a `RunResult` with the block passes `results.validate`; a
     block missing `robustness` is a problem.
2. Run: expect FAIL.
3. Code: `resolve` in `requirements.py`; `RunResult.requirements: dict = None`; the evaluation
   call after the judges in `run.py`, writing the block; `problems` checks the block's shape.
4. Run: expect PASS.
5. Commit: "scensim: a run's requirements, resolved and recorded (testing framework step 1)".

### Task 3: claim spec and system under test (step 2, the spec)

Owner 243. Depends on nothing.

**Files.** Create `src/scensim/scensim/claim.py`, `src/scensim/test/test_claim_spec.py`.

**Interfaces.**
- Consumes: `scensim.results.provenance(workspace, project=None, build=None) -> dict`; a run's
  `sample.json` (`car.spec_hash`, `world.hash`).
- Produces:
  - `ClaimSpec` (dataclass): `id, scenario, requirements, p0, alpha, critical_cells: list[dict],
    test: str, budget: int | None, harness_cap: float, reason_table: dict, run_seed: int,
    system: dict, scales: dict`;
  - `load_spec(path) -> ClaimSpec`; `open_claim(spec: ClaimSpec, claims_dir: Path) -> Path`
    (writes `spec.json` and its sha256, refuses an existing id);
  - `system_under_test(result: dict, sample: dict) -> dict` with keys `pilot`, `car`, `world`,
    `simulator`, `scensim`;
  - `same_system(a: dict, b: dict) -> list[str]` (the keys that differ);
  - `problems(spec: dict) -> list[str]` (every problem, as `results.problems` does);
  - `ClaimRefused(Exception)`.

**Steps.**
1. Failing tests:
   - `test_spec_defaults`: `harness_cap == 0.02`, `alpha == 0.05`.
   - `test_retry_refused`: a spec carrying `retry` raises `ClaimRefused` naming "retry".
   - `test_opened_spec_frozen`: changing `spec.json` after `open_claim` makes `load_opened`
     raise `ClaimRefused` naming the sha256.
   - `test_system_mismatch_named`: two results differing only in `car.spec_hash` give
     `same_system(...) == ["car"]`.
   - `test_test_kind`: `test` outside `zero_failure`, `mixture` is refused; `mixture` without
     `budget` is refused.
2. Run: expect FAIL.
3. Code: the dataclass and functions above; `load_opened(claim_dir) -> ClaimSpec`.
4. Run: expect PASS.
5. Commit: "scensim: the claim spec and the system under test (testing framework step 2)".
6. **Acceptance (section 11, step 2, spec part)**: `test_step2_refusals` runs the three refusals
   (retry, changed opened spec, differing system) and checks each message names its cause.

### Task 4: error reason table and classifier (step 3)

Owner 243. Depends on nothing.

**Files.** Create `src/scensim/scensim/error_classes.py`,
`src/scensim/scensim/error_classes.yaml` (version 1), `src/scensim/test/test_error_classes.py`.

**Interfaces.**
- Consumes: a result dict (`verdict`, `reason`, `error: {kind, message}`).
- Produces: `Table(version: int, rules: tuple)`, `load_table(path) -> Table`,
  `classify(result: dict, table: Table, ego: str) -> str` returning `pilot`, `harness`,
  `unattributed` or `None` for a run that did not error. A rule is `{match: <regex on reason or
  error.message>, class}`, first match wins; a "pilot <entity>" message is `pilot` only when
  the entity is `ego`, else `harness`.

**Steps.**
1. Failing tests:
   - `test_unknown_reason_unattributed`: reason "something new" gives `unattributed`.
   - `test_npc_pilot_error_is_harness` (review focus 1): `error: {kind: pilot, message: "pilot
     lead is not coming up: ..."}` gives `harness`; "pilot ego: its reset failed ..." gives
     `pilot`.
   - `test_passed_run_none`: a passed result gives `None`.
2. Run: expect FAIL.
3. Code: `error_classes.py`; the table's rules for the design's section 3 mapping.
4. Run: expect PASS.
5. Commit: "scensim: the error reason table and its classifier (testing framework step 3)".

### Task 5: classifier acceptance on today's 57 (step 3)

Owner 243. Depends on task 4.

**Files.** Create `src/scensim/test/data/error_reasons_57.jsonl` (the 57 `{reason, error}` pairs
of the design's section 3, host paths replaced by `<path>`), and a test in
`src/scensim/test/test_error_classes.py`.

**Steps.**
1. Failing test **(acceptance, section 11, step 3)** `test_todays_57`: classifying the file gives
   31 `pilot`, 23 `harness`, 3 `unattributed`.
2. Run: expect FAIL until the table covers every reason.
3. Code: add the missing rules to `error_classes.yaml` only.
4. Run: expect PASS.
5. Commit: "scensim: the reason table covers the 57 errors of 2026-12-02 (testing framework step
   3)".

### Task 6: zero-failure and mixture tests (step 4)

Owner 118. Depends on nothing.

**Files.** Create `src/scensim_sampler/scensim_sampler/claimtest.py`,
`src/scensim_sampler/test/test_claimtest.py`.

**Interfaces.**
- Produces:
  - `family_alpha(alpha: float, m: int) -> float` (α/(m + 1));
  - `zero_failure_n(p0: float, alpha: float) -> int`;
  - `log_mixture_e(n: int, k: int, p0: float) -> float`: log of
    (1/p₀)∫₀^p₀ pᵏ(1 − p)ⁿ⁻ᵏ dp / (p₀ᵏ(1 − p₀)ⁿ⁻ᵏ), the integral as
    `betainc(k+1, n-k+1, p0) * beta(k+1, n-k+1)`, all in log space;
  - `log_refute_e(n: int, k: int, p0: float) -> float`: the same with the prior uniform over
    [p₀, 1];
  - `Test(kind: str, p0: float, alpha_prime: float, budget: int | None)` with
    `step(outcome: str) -> str`, `outcome` one of `passed`, `failed` (judged), `pilot`,
    `unattributed`; returning `open`, `holds`, `not_shown` or `refuted`. Counting by verdict
    (spec section 2.4): toward `holds`, `failed`, `pilot` and `unattributed` are failures;
    toward `refuted`, only `failed` and `pilot` are, and `unattributed` is a pass.

**Steps.**
1. Failing tests:
   - `test_zero_failure_counts`: `zero_failure_n(0.01, family_alpha(0.05, m))` is 299, 368,
     408, 459 for m = 0, 1, 2, 4; at p₀ 0.05: 59, 72, 80, 90.
   - `test_zero_failure_stops`: a `zero_failure` Test returns `holds` at step 299 with no
     failure and `not_shown` at the first failure, and never `open` after a terminal state.
   - `test_mixture_log_space_large_n` (review focus 4): `log_mixture_e(100000, 0, 0.01)` is
     finite and above log 20.
   - `test_unattributed_by_verdict`: a mixture Test fed only `unattributed` outcomes never
     returns `holds` and never returns `refuted`; fed only `pilot` outcomes at p₀ 0.05 it
     returns `refuted`.
2. Run: expect FAIL.
3. Code: the functions above in `claimtest.py`.
4. Run: expect PASS.
5. Commit: "scensim_sampler: the claim's zero-failure and mixture tests (testing framework step
   4)".
6. **Acceptance (section 11, step 4)** `test_step4_acceptance`: the mixture first reaches
   `log 20` at n = 449, 683, 882 for k = 0, 1, 2, and at n = 535 for k = 0 with m = 1; over
   10⁴ simulated claims at true p = p₀ = 0.05 (seed 0), the share that hold is at most 0.05 for
   both kinds.

### Task 7: gates (step 5)

Owner 118. Depends on nothing.

**Files.** Create `src/scensim_sampler/scensim_sampler/gates.py`,
`src/scensim_sampler/test/test_gates.py`.

**Interfaces.**
- Produces:
  - `GATE_CLIP = 10.0`; `gate_scalar(robustness: dict[str, float], scales: dict[str, float])
    -> float` (min over requirements of robustness / scale, each clipped to [−GATE_CLIP,
    +GATE_CLIP] first; +∞ becomes +10);
  - `cp_lower(k: int, n: int, level: float = 0.95) -> float` (`beta.ppf(1 - level, k, n - k + 1)`,
    0 at k = 0);
  - `harness_gate(harness: dict, runs: dict, cap: float) -> dict` (per cell and overall;
    `{void: bool, cells: {cell: {k, n, lower}}, overall: {k, n}}`);
  - `exchangeability_gate(scalars: dict[str, list[float]], level: float = 0.01, permutations:
    int = 10000, seed: int = 0) -> dict` (`{void: bool, tests: [{name, p}], level_each}`).
    Two-sample statistic: difference of means, the late half taking the middle run on odd n;
    k-sample statistic: between-stack sum of squares; each test at level / number of tests.

**Steps.**
1. Failing tests:
   - `test_cp_lower_one_of_five`: `cp_lower(1, 5)` is 0.0102 within 1e-4.
   - `test_gate_scalar_clipped`: `gate_scalar({"no_contact": inf, "ttc_min": 50.0},
     {"no_contact": 1.0, "ttc_min": 1.0}) == 10.0`; with `ttc_min` at −30.0 it is −10.0.
   - `test_harness_small_cell_not_void`: 1 of 5 in a cell at cap 0.02 does not void.
   - `test_harness_bad_cell_void`: 8 of 20 in one cell voids, overall below the cap.
   - `test_gate_ties_and_odd_n` (review focus 5): 299 equal scalars give p = 1 and no void; the
     150th run is in the late half.
2. Run: expect FAIL.
3. Code: the functions above in `gates.py`.
4. Run: expect PASS.
5. Commit: "scensim_sampler: the harness and exchangeability gates (testing framework step 5)".
6. **Acceptance (section 11, step 5)** `test_step5_acceptance` (seed 0, 1000 permutations a
   test): over 2000 repetitions of 299 i.i.d. normal scalars on one stack, and of 150 + 150 on
   two stacks, the void share is at most 0.02 (0.01 expected, its 3-sigma band); a step of one
   standard deviation between the halves, or between the two stacks, voids in at least 0.95 of
   200 repetitions.

### Task 8: claim stream runner (step 2, the stream)

Owner 241. Depends on tasks 2, 3, 5, 6, 7.

**Files.** Modify `src/scensim/scensim/cli.py` (`claim` in `COMMANDS`); create
`src/scensim/scensim/claim_run.py`, `src/scensim/test/test_claim_run.py`.

**Interfaces.**
- Consumes: `claim.load_opened`, `claim.system_under_test`, `claim.same_system`;
  `error_classes.classify`; `claimtest.Test`; `gates.gate_scalar`; `scensim.sampled.draw`;
  `scensim.run.run_suite(ctx, specs, suite_dir=None, resume=False, retry=None) -> int`.
- Produces: `scensim claim open <spec.yaml>`, `scensim claim run <claim id> [--seat N]`;
  `run_claim(claim_dir: Path, ctx, runner=run_suite) -> str` (the terminal state); the
  spec's requirements are a suite's forms (a name, a name with args, a formula), parsed before
  the first run (an unparsable one refused by name), given to each run as written and judged
  and scaled by the parsed name (2026-12-02, 133);
  `claims/<id>/runs.jsonl`, one line per draw: `{index, record_id, run_dir, stream: "claim",
  host, seat, unbound, error_class, robustness, outcome, scalar, state}`, `outcome` as task 6's
  `Test.step` takes it.
- Draws: the sampler's run seed is the spec's; a critical cell's shortfall is drawn from the
  base and kept only when its cell matches, the rejected count recorded; a harness error's
  draw is replaced by the next index.

**Steps.**
1. Failing tests, with a fake `runner` writing canned results:
   - `test_stream_recorded`: every line has `stream == "claim"`, `host`, `seat`, `unbound`.
   - `test_lost_draw_counts_as_failure` (review focus 2): a draw whose run directory is absent
     is `error_class == "unattributed"`, `outcome == "unattributed"`, and n counts it.
   - `test_harness_replaced`: a harness error is excluded and the next index is drawn; n of
     judged-or-failed runs still reaches 59 at p₀ 0.05.
   - `test_other_system_refused`: a result with another `spec_hash` is refused and not counted.
   - `test_retry_never_passed`: `runner` is called with `retry == {}`.
2. Run: expect FAIL.
3. Code: `claim_run.py` and the `claim` subcommand.
4. Run: expect PASS.
5. Commit: "scensim: the claim stream (testing framework step 2)".
6. **Acceptance (section 11, step 2, stream part)** `test_step2_stream_acceptance`: with the fake
   runner, a zero-failure claim at p₀ 0.05 stops at exactly 59 counted runs with `holds`, and at
   the first failure with `not_shown`.

### Task 9: claim report and end-to-end acceptance (step 6)

Owner 241. Depends on task 8.

**Files.** Create `src/scensim/scensim/claim_report.py`, `src/scensim/test/test_claim_report.py`;
`scensim claim report <id> [--json]`.

**Interfaces.**
- Consumes: `claims/<id>/runs.jsonl`, `spec.json`, `gates.harness_gate`,
  `gates.exchangeability_gate`.
- Produces: `report(claim_dir: Path) -> dict` with schema `scensim.claim/1`: `verdict` (`open`,
  `holds`, `not_shown`, `refuted`, `void`; `open` while the stream runs, and `report_problems`
  flags it where a final verdict is expected), `void_reasons`, `n`, `failures`,
  `errors: {pilot, harness, unattributed}`, `bracket` (the verdict with every harness run counted a failure), `gates`,
  `system`, `spec_sha256`; `format_report(rep) -> str`; `report_problems(rep: dict) ->
  list[str]`.

**Steps.**
1. Failing tests on canned `runs.jsonl`:
   - `test_void_on_harness_cap` (139's arithmetic; the cap is tested on the Clopper-Pearson
     lower bound over all the claim's runs, harness errors included): 59 counted runs plus 4
     harness errors (63 runs, lower bound 0.0220) gives `verdict == "void"`, reason naming the
     cap; plus 3 (62 runs, 0.0133) does not void. Corrected: the plan's earlier 7 in 299 has a
     lower bound of 0.0110 and does not void under that rule.
   - `test_bracket`: a holding claim with 2 harness errors has `bracket == "not_shown"`.
   - `test_void_on_gate`: a step in the scalars between halves gives `void`, reason
     `exchangeability`.
2. Run: expect FAIL.
3. Code: `claim_report.py` and the `report` subcommand.
4. Run: expect PASS.
5. Commit: "scensim: the claim report (testing framework step 6)".
6. **Acceptance (section 11, step 6)**, on seats, recorded under `docs/measurements/`: the
   `simple` pilot on a scenario with a fitted base, `no_contact` and `in_lane`, a zero-failure
   claim at p₀ 0.05: `holds` after 59 counted runs; the same pilot with `ttc_min` τ set above
   the TTC it keeps: `not_shown` at its first failure. `report_problems` is empty for both.

### Task 10: coverage changes (step 7)

Owner 118. Depends on nothing.

**Files.** Modify `src/scensim_sampler/scensim_sampler/coverage.py`
(`report(items, catalogue=None, failure="verdict", t=None, min_runs=3)`),
`src/scensim_sampler/test/test_coverage.py`.

**Interfaces.**
- Consumes: `outcomes_from_runs(paths)` rows with `seeds_not_applied`.
- Produces: in `scensim.coverage/1`, per cell and per t-tuple `judged` and `covered` (judged ≥
  `min_runs`), the cell's base-mass weight, and `seeds_not_applied` counts; such runs no longer
  set apart from the rates.

**Steps.**
1. Failing tests:
   - `test_covered_at_three`: a tuple with 2 judged runs and 1 error is not covered; with 3
     judged it is.
   - `test_unbound_enter_rates_marked`: a cell of 10 runs, 4 with seeds not applied, has n 10
     and `seeds_not_applied == 4`.
2. Run: expect FAIL.
3. Code: the changes in `coverage.py`; the design's sample-record.md section 8 text updated in
   the same commit.
4. Run: expect PASS.
5. Commit: "scensim_sampler: coverage at three judged runs, unbound seeds counted (testing
   framework step 7)".
6. **Acceptance (section 11, step 7)** `test_step7_hand_count`: on a fixed set of 30 recorded
   outcomes in `test/data/coverage_hand.jsonl`, the report's covered cells, tuples and counts
   equal the hand count written in the test.

## Self-review

- **Spec coverage.** Steps 1 to 7 map to tasks 1 and 2, 3 and 8, 4 and 5, 6, 7, 9, 10. Each
  section 11 acceptance test is the last test of its task. Step 8 and the later phase are out.
- **No open items.** Every algorithm the spec left to the builder that steps 1 to 7 need is
  fixed here: the refutation test (the mirror mixture), draws within a cell (base draws kept by
  cell), the gate's statistics (difference of means, between-stack sum of squares), the
  catalogue's thresholds and scales.
- **Types.** `Requirement`, `Resolved`, `ClaimSpec`, `Table`, `Test` and the `runs.jsonl` line
  are each defined once and consumed by name. States are the four strings above everywhere.
- **Proportion.** Ten tasks, five of them statistics or tables of under a few hundred lines;
  tasks 1 and 8 carry most of the code.
