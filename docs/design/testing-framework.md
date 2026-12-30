# Testing framework

Status: **approved by the user 2026-12-02 (cfed67d4)**, 2026-12-02 (241, for 133's user).
Nothing here is built. It turns the study
[survey-testing-and-sampling.md](survey-testing-and-sampling.md) and the user's decisions
(section 1) into one model (section 2). Section 4 walks six use cases through the model; what
they found is fixed in section 2, and section 6 lists the changes. Section 5 lists the conflicts
with existing docs, and section 7 the user's decisions on what the walk-through left open
(decided 2026-12-02, folded into sections 2 to 5). Section 8 lists what still does not fit,
section 9 133's proposals on what it listed before, and section 10 the decisions after the
builder review, with the build order (section 11), all folded in.

## 1. The decisions this draft starts from

Decided by the user (via 133, 2026-12-02), as given:

| # | Decision |
|---|---|
| R | **Requirements**: STL-style formulas over truth, declared per scenario or suite, with a catalogue of named defaults (no contact, gap box to box; TTC ≥ τ; stay in lane; comfort deceleration; reach the goal by a deadline). Each gives one signed margin per step: the search score, the RL signal, the report line, and the claim's pass or fail (its sign at the run's end) |
| S | **Three run streams, never mixed.** Search: adaptive; counts toward rates only through importance weights (K7). Claim: fresh draws from the declared reference distribution; claims only. Confirm: repeats on seats of what the batch flagged; measures agreement |
| P | **Claims only on a fixed pilot** (one version or a frozen checkpoint). Learning agents get signals, not claims |
| H | **Claim scope**: the headline is one overall rate under the ODD's reference distribution (cells weighted by exposure), plus a joint per-cell bound for the cells the user declares critical |
| O1 | Stop: an anytime-valid e-process, checked after every run, stops when the claim holds or fails. Zero-failure claims use a fixed n (59, 299) |
| O2 | Errored or lost runs count as failures; the run count must equal the batch size |
| O3 | The headline's weights come from the scenario's fitted base; crash or exposure statistics only when the user supplies them |
| O4 | A bandit selector across cells, for search runs only |
| O5 | A MAP-Elites failure archive over 2 or 3 behaviour descriptors; each mode replayed on seats |
| O6 | The batch screens; each batch failure is confirmed on seats with k = 3 repeats; claims run on seats only |
| O7 | Module attribution by ground-truth substitution (perception, then prediction), 1 or 2 extra runs per failure |
| O8 | Coverage counts a cell after k = 3 runs, weighted, never as a safety claim |
| O9 | Signals at the pilot's control rate, plus events |

## 2. The model

### 2.1 Requirements and margins

- **A requirement** is a formula over the truth stream ([truth-stream.md](truth-stream.md)):
  **one** top-level `always`, or `eventually ... before T`, over a fixed set of predicates, each
  a quantity against a threshold, combined by "and" (the minimum of their margins). No nesting
  yet (section 10, item c). Each predicate is a signed margin in its own unit. A requirement has
  a **kind**: `safety` (it may decide a claim) or `quality` (reports and signals only), and a
  **scale** (section 2.4, the gate), with a catalogue default.
- **What a user writes**: a catalogue name, or such a formula over built-in quantities. `in_lane`
  (the ego's box against its lane's edges) and the shared-path test for `ttc_min` are built-in
  predicates, not user formulas.
- **The catalogue** gives named defaults:

  | Name | Kind | Predicate margin per step | Formula |
  |---|---|---|---|
  | `no_contact` | safety | the ego's gap to each object, box to box, m | always gap > 0 |
  | `ttc_min` | safety | TTC − τ, s; TTC = gap / closing speed on a **shared path**, +∞ when not closing, clipped at a cap | always TTC > τ |
  | `in_lane` | safety | distance of the ego's box to its lane's edge, m | always inside |
  | `comfort_decel` | quality | a_x + a_comfort, m/s² | always a_x > −a_comfort |
  | `reach_goal` | safety | none per step (see below) | eventually at goal, before T |

- **Pass or fail is the trace's robustness**, not the step margin at the end: for `always`, the
  minimum over the run of the step margins; for `eventually ... before T`, the maximum up to T.
  A run fails a requirement when its robustness is ≤ 0 (K11's score rule, "at most the
  threshold", sample-record.md section 10).
- **A liveness requirement has no step robustness.** `reach_goal`'s robustness exists only at
  T. Its per-step signal is a declared progress proxy (route progress against a reference
  speed), labelled as a proxy, never used for pass or fail.
- **A claim is on the conjunction** of its safety requirements: a run fails the claim when any
  of them fails. One test per claim, not one per requirement, so requirements add no
  multiplicity.
- **Declared where.** A scenario may declare requirements it describes; a suite adds
  requirements and **overrides a scenario's by name** (section 7, item 8). The run records the
  resolved set, its hash, and each override (the name, the scenario's formula and the suite's).
  A **claim's requirements** take a suite's forms: a catalogue name, a name with args, or a
  one-level formula (a named formula, not a catalogue entry, for a one-off such as T9's
  unmeetable `ttc > 11 s`). The run resolves each as a suite entry; the claim judges and
  scales it by its name, parsed before the first run (2026-12-02, 133).
- `ttc_min` is for same-path conflicts (a lead car, a cut-in). For a crossing walker TTC is
  ill-defined (survey section 5); there `no_contact` and a distance margin decide.

### 2.2 What a claim is about: the system under test

A claim names the **system under test**, all of it: the pilot (its version, or the checkpoint's
hash), the car (`spec_hash`), the world (`world.hash`), the simulator and its version, and the
scensim commit (which pins Autoware's overlay, acb, aib and the car). Any change to one of them
is a new system, and its claims start from nothing. Issue 222 is the example: a brake-blending
change moved `spec_hash` with no change to the pilot.

**Several seats and hosts** (section 10, item b). A claim's runs may spread over seats and hosts
only when every one runs the identical system under test: the same commits, car spec, world
and simulator. Each run records its host and seat; a run whose system differs from the claim's
is refused, not counted.

**Claims are per simulator** (section 9, item 7). The same pilot on Isaac and on CARLA is two
systems under test. A statement across simulators is a family of claims, one per simulator,
corrected as critical cells are (section 2.4).

### 2.3 Four streams

Each run records its stream in `result.json`. A run counts only in its own stream.

| Stream | Drawn from | Runs on | Gives | Never |
|---|---|---|---|---|
| search | adaptive proposals (K11, the bandit, the archive) | batch, or seats for a pilot the batch cannot run | failure modes, the archive; a rate only from draws whose proposal was fixed before the draw and whose weight is exact (section 7, item 1), else diagnostic | a claim |
| claim | the base, or the base within a critical cell; run seed declared before the first run | seats | the claim | adaptive draws, retries |
| confirm | the records search flagged, plus a random sample of the records it passed | seats, k = 3 each | reproduced or not, and the agreement between fidelities | a rate |
| diagnostic | a failed run's record, replayed with a module replaced by truth | seats | which module | a claim or a rate |

The diagnostic stream is new (from UC6): a run whose pilot reads truth is never a sample of the
system under test. It belongs to a later cross-repository phase (section 10, item d); the first
plan has no diagnostic runs.

### 2.4 Claims

**The estimand.** p = P(a safety requirement fails, or the run ends in a pilot error) under the
base. The headline is **per scenario** (one subtype each, under its own base; section 10, item
e); a critical cell's p is under the base conditioned on the cell. A category's headline needs
exposure weights across its subtypes (section 7, item 4); until they are supplied, the subtypes'
headlines are reported side by side.

**Errors, by cause** (section 7, item 3). Every errored or lost run is classed:

| Class | What | In the claim |
|---|---|---|
| **pilot** | the system under test did not do its part: Autoware never engages, its ADAPI does not answer, a node of the ego stack exits, its localization stays initializing, its reset fails | a failure |
| **harness** | scensim, SSv2, the world server or a scenario's own NPC pilot failed: a failed frame, no response from the simulator, a spawn refused, the preprocessor refusing a draw, the lockstep check, an NPC pilot that does not come up | excluded, and replaced by a fresh draw; the claim is **void** when harness errors exceed a cap declared before the first run (default 2 % of the claim's runs) |
| **unattributed** | the run timed out with no cause in its logs, or a run was lost | depends on the verdict (below, and section 9, item 4) |

**Counting by verdict** (section 9, item 4, corrected). Each verdict takes the conservative
side of the bracket. The test toward **holds** counts judged failures, pilot errors and
unattributed errors as failures. The test toward **refuted** counts only judged failures and
pilot errors; an unattributed run counts there as a pass. So an unattributed run can stop a
claim from holding, and can never make it refuted.

Excluding a harness error assumes it is independent of the outcome. The cap bounds what that
assumption can cost; the claim reports, beside its verdict, the verdict it would have with
every excluded run counted as a failure (K7's bracket, sample-record.md section 5).

- **Per cell** (section 9, item 3). Harness errors are reported per cell, and the claim is also
  void when any one cell's harness error rate is demonstrably over the cap: the one-sided 95 %
  Clopper-Pearson lower bound on that cell's harness rate exceeds the cap. One error in a small
  cell does not void (1 of 5 gives a lower bound of 1.0 %, under a 2 % cap); a region of the
  base that keeps breaking the harness cannot hide behind a low overall rate.
- **Classing is automatic** (section 10, item g). At a run's end its error reason is matched
  against a table of reason strings (section 3's mapping, versioned, named in the claim spec),
  so the e-process steps after every run. An unmatched reason is unattributed, counted as the
  verdict's conservative side (above).
- **Attribution by hand** (section 9, item 4) changes the table, not a claim's runs: a reason is
  reclassed only before a claim is opened, never after any of its results. Whoever triages
  records `error_class` and the evidence (the log lines, the process that failed) on the run,
  and the next claim's table carries the new entry.
- **Reducing the errors** is issue 235 (assigned separately), not part of this design.

**Seeds not applied** (section 7, item 2). A claim may use runs whose pilot under test did not
take the record's seed (Autoware never does: a stack pilot is started before the run). The run
records it (`sample.unbound`), and the pilot's own randomness is part of the system under test.
The scenario's and the NPC pilots' seeds must apply; a run where they did not is not the
record's sample and is a harness error.

**The family.** The headline plus m critical cells are m + 1 claims made together, each at
α/(m + 1) (Bonferroni; with e-values, reject at e ≥ (m + 1)/α). It holds under any dependence,
so the claims may share runs.

**The test**, declared before the first run, never changed after:

- **Zero-failure**: n = ⌈ln(α') / ln(1 − p₀)⌉ runs, α' = α/(m + 1). It is the e-process with
  p₁ = 0, checked after every run (survey section 2): it holds at run n with no failure, and is
  **not shown** at the first failure. Switching to another test after that failure is
  forbidden: the choice would depend on the data.
- **Mixture e-process** (uniform over p₁ in [0, p₀]): checked after every run; holds when
  e ≥ 1/α'; tolerates failures at a cost in runs; stops **not shown** at a budget declared
  before the first run.
- **Refuted** (the rate is above p₀) needs its own test: a confidence sequence whose lower end
  passes p₀ (survey reference B10). "Fails" in O1 is split into *refuted* and *not shown*.

A claim's verdict is one of **open** (its stream is still running: no test has stopped and no
gate has been applied; a report of an open claim says so, and `report_problems` flags it
anywhere a final verdict is expected), **holds**, **not shown**, **refuted**, or **void** with
its reasons.

**Runs at p₀ = 0.01, α = 0.05** (computed for this draft):

| Critical cells m | Zero-failure n per claim | Runs, claims separate | Mixture e-process, 0 failures |
|---|---|---|---|
| 0 | 299 | 299 | 449 |
| 1 | 368 | 736 | 535 |
| 2 | 408 | 1224 | |
| 4 | 459 | 2295 | |

At p₀ = 0.05 the zero-failure n is 59, 72, 80, 90. **Sharing**: a headline draw that lands in a
critical cell is a draw from the base within that cell, so it counts toward the cell's claim
too; only the shortfall is drawn within the cell. With one critical cell of base mass c, the
runs are 368 + 368 (1 − c): 626 at c = 0.3.

**Power.** A pilot that never fails still passes a zero-failure claim only with probability
(1 − e)ⁿ, e the pilot error rate (section 3).

**What must hold for the runs to be a sample.** The claim's runs are exchangeable, and retry is
off (a suite's `retry: {on: error}` replaces an error with an outcome). The pilot is **reset
between runs within one stack** (section 7, item 7), and every claim passes an
**exchangeability gate** (section 9, item 1):

- **the scalar**: each run's minimum, over the claim's safety requirements, of the requirement's
  robustness divided by its declared scale (section 10, item f), each ratio first clipped to
  [−10, +10] (`GATE_CLIP`), so one requirement's unbounded value cannot dominate or break the
  test: `no_contact` is +∞ in a run with no other entity, and stays so in the requirement's own
  result. Robustness, not pass or fail: a zero-failure claim has no failures to compare. Errored
  runs are left out of the gate; the error rules already count them;
- **the tests**, permutation tests on that scalar: the early half against the late half in run
  order **within each stack**, and, when the claim ran on more than one stack, the stacks
  against each other (one k-sample test; section 10, item b). The tests share the gate's level
  0.01 (Bonferroni over them), so a valid claim is still voided about once in 100;
- it is a **validity gate, not part of the claim's α**. If it fails, the claim is void and is
  run again with a full stack restart per run;
- it catches a stack that changes between the halves (a degrading process, a leak). It **misses
  slow drift** within the claim and any dependence between neighbouring runs;
- it **does not see error bursts**: errored runs are left out of its scalar, so a stack
  that degrades into errors (issue 235's 2026-11-16 windows, 11 of 15 runs errored) is
  voided by the harness cap, not by the gate; the gate sees only a change in the passed
  runs' margins;
- **the level is a trade-off**: at 0.01 it voids about 1 valid claim in 100 (each a full rerun,
  about 10 hours at p₀ = 0.01), against 1 in 20 at 0.05, and it has less power against a stack
  that degrades between the halves: a smaller change goes undetected.

### 2.5 Search (O4, O5)

- **The selector** is a bandit over cells: which cell's search runs next. Within a cell, K11's
  cross-entropy search proposes the draws.
- **The archive** is MAP-Elites over 2 or 3 descriptors. A descriptor is a parameter (lead
  deceleration, headway at onset) or a behaviour (the ego's brake onset delay). Each cell of
  the archive keeps its most critical run (lowest robustness).
- **Where it runs.** On the batch for a pilot the batch can run. **Autoware cannot**: a
  per-process pilot runs on seats only (scenario-description.md section 6). Its search runs on
  seats, or on the batch with a surrogate pilot whose failures are candidates for Autoware,
  not Autoware's failures.
- **Ranking modes by the base.** A point's base density depends on the parameterisation (it
  changes under a change of variables), and the record holds base/proposal, not the base's
  density. A mode is ranked by the base's mass of its archive bin over the **parameter**
  descriptors, computed by drawing from the base without running anything. Behaviour
  descriptors need runs, so they cannot rank by base mass.
- **Rates from search** (section 7, item 1): a search draw counts toward a rate only when its
  proposal was fixed before the draw and its weight is exact (`normaliser` 1, or the search's
  `normaliser` making it exact). K11's fresh stage qualifies; its cross-entropy generations
  count only where they meet the same rule. Every other search rate is labelled diagnostic.
  Search runs never enter a claim.
- **Bandit-driven search runs give per-cell conditional rates only** (section 9, item 5). A
  bandit changes the mixture of cells from draw to draw, so K7's batch-level estimate of
  P(failure and cell), n the batch's draws, does not apply to them. A per-cell rate, P(failure |
  cell), needs the cell's base mass (`cell_mass`) to be turned into a joint. **The headline rate
  comes from the claim stream only.**

### 2.6 Confirm (O6)

- Each record the search flagged runs k = 3 times on seats. The result is x/3, reported as
  such. A mode is **reproduced** at x ≥ 1 and **stable** at x = 3; Autoware is not deterministic
  run to run (survey section 4, Fremont et al.).
- A mode counts as **fixed** after **8 passes in a row** (section 7, item 6): a mode whose
  failure chance is 1/3 or more passes 8 in a row with probability at most (2/3)⁸ = 0.039, below
  0.05. Seven would leave 0.059.
- **Agreement both ways.** A random sample of the records the batch passed also runs on seats.
  Without it only the share of batch failures that reproduce is known, not the share of seats
  failures the batch misses.
- The agreement is a measured quantity of the pair (batch, seats) for one system under test,
  reported with its counts.
- **By strike** (scensim #411). A failure's outcome names which face of the ego's declared box
  the other box first came through (`strike`: `front`, `rear`, `side_after_ahead` after being
  ahead of the ego in its lane, `side_never_ahead` without). The batch's outcomes and
  `box_gap`'s record carry it, agreement's `box_gap` component shows both sides', and confirm
  keeps each flagged record's batch label and reports its reproductions per label
  (`by_strike`). A frontal brake law cannot stop a walker that walks into the ego's flank, so a
  flank strike reproduced on seats is not the same finding as a front strike. It is a label
  only: what fails and what the search flags are unchanged. Task 6 r3's 606 batch failures
  were 494 front, 30 flank after ahead and 82 flank never ahead.

### 2.7 Attribution (O7): a later phase

Ground-truth substitution moves to a later cross-repository phase (section 10, item d). The
first plan has margins and failure modes, without module attribution. What follows is the
design for that phase.

- **A diagnostic run** replays a failed record with one module's output replaced by truth:
  - **perception**: the pilot's object list is the truth stream's objects;
  - **prediction**: other agents' future is their recorded truth, valid only for agents that
    do not react to the ego (a reactive agent's recorded future is not what it would do).
- **Runs per failure.** The original is first repeated (k = 3) to know how often it fails; each
  swap then runs k = 3. With nondeterminism, one swap run that passes says little: a failure
  that reproduces 1 time in 3 passes a single run 2 times in 3. Up to 9 runs per failure, not
  1 or 2.
- **Planning against control** needs no run: from truth, the friction utilisation
  √(aₓ² + a_y²)/(μg) of the planned trajectory. Demand above μg is the planner's; large
  tracking error below it is the controller's (survey section 5).
- **The rule.** No design doc found forbids a pilot reading truth (the `simple` pilot drives on
  the true pose, projects-and-pilots.md). This draft adds one: truth reaches a pilot under test
  only in a diagnostic run, marked in `result.json`, counted in no claim and no rate.
- **Missing**: a component that publishes truth as Autoware's perception output in the ego
  domain.

### 2.8 Coverage (O8)

A cell, or a t-tuple, is covered after **3 judged runs** (errors and lost runs not counted),
weighted by its base mass. The report gives coverage beside the claim, never as one.

The coverage report's rates follow decision 2 (section 9, item 2): runs whose pilot did not take
the record's seed enter them, marked as such, as they enter claims.

### 2.9 Signals (O9)

Each requirement's step margin, at the pilot's control rate (the truth stream is per frame;
between frames the last value holds), and events: contacts, each requirement's violation, the
run's end. scensim computes margins as judge outputs; the reward stays the learner's (section
5, C8).

## 3. Numbers this draft rests on

Measured on 241 (`~/swb-logs`, every `result.json`, 2026-11-15 to 2026-12-02):

- **Seats throughput.** Within one stack, consecutive runs start a median **121 s** apart (66
  intervals, 39 to 588 s). A run is 91 to 152 s of wall time; the tick is 81 to 159 ms at p50,
  6 to 12 ticks a second. So **299 runs are about 10 hours**, 736 about 25, 626 about 21, before
  stack restarts.
- **Errors.** 57 of 208 runs errored (27 %), bring-up projects included. On the
  Autoware-on-Isaac suites (`isaac_basic`, `isaac_road_physics`, `isaac_rough_road`,
  `isaac_first_drive`, `isaac_demo`, `isaac_autoware`) 9 of 70 (13 %). The commonest reasons:
  Autoware's state did not transition in time (19 of 57), a failed frame (6), the
  operation-mode service (7). The samples are small and the projects were changing; this is an
  order of magnitude, not a rate.
- **The 57 errors by class** (section 2.4), every `reason` mapped:

  | Class | Reasons (count) | Runs |
  |---|---|---|
  | pilot | Autoware's state stayed INITIALIZING past the wait for WAITING_FOR_ROUTE (19); the ADAPI `change_to_stop` failed 30 times or was not ready, "the ego's Autoware is not reachable" (7); `pose_instability_detector` exited during the run (4); the ego's reset failed, localization stayed INITIALIZING (1) | 31 |
  | harness | a failed frame reported by the simulator (6); no response from the simulator over ZMQ (2); SSv2 refused a spawn, of the ego (2) or an NPC (3); the preprocessor refused the scenario (3); the lockstep check (3); an NPC pilot that did not come up (4) | 23 |
  | unattributed | "the simulation has timed out" with no cause given (3) | 3 |

  On the Autoware-on-Isaac suites (71 runs with the first paired run): 6 pilot and 3 harness
  errors. The harness share is 4.2 %, over the default 2 % cap, so a claim run under the same
  conditions would be void; the pilot share, 8.5 %, alone makes a 1 % claim impossible.
  Bringing them down is issue 235.

Computed (α = 0.05):

- A never-failing pilot passes a zero-failure claim of n runs with probability (1 − e)ⁿ: at
  n = 299, **0.74 at e = 0.1 %**, 0.22 at 0.5 %, 0.05 at 1 %, 10⁻⁴ at 3 %, and 10⁻¹⁸ at 13 %.
  With pilot errors counted as failures (section 2.4), a 1 % claim needs a pilot error rate
  near 0.1 %, two orders below today's.

## 4. Use cases

### UC1: Autoware (one commit) avoids a darting walker, P(fail) ≤ 1 %, night a critical cell

- **Declares.** The dart-out scenario with its fitted base and `scensim.cell_attributes`
  including `illumination`; requirements `no_contact` and a distance margin (not `ttc_min`, a
  crossing); the claim: p₀ = 0.01, α = 0.05, critical cell `illumination: night`, test
  zero-failure; the system under test (section 2.2).
- **Runs.** 368 headline draws from the base on seats; the night ones count toward the night
  claim, and the shortfall is drawn within the cell: 626 runs at a night mass of 0.3, about 21
  hours. Retry off; the pilot reset between runs.
- **Out.** Each claim holds, is not shown, or (with a refutation test) is refuted, with n, the
  failures and the errors.
- **Found.**
  - The decisions' 299 is the cost without a critical cell; one critical cell makes it 368 per
    claim (section 2.4).
  - At today's error rates the claim cannot pass: pilot errors alone are 8.5 %, and harness
    errors at 4.2 % would void it (section 3).
  - The night cell must be computed from an applied knob (scenario-description.md section 7).
    Whether Isaac's seats apply night lighting is not checked here.
  - Every Autoware run is "seeds not applied"; the claim may use them, recording it (section
    2.4), but today's coverage report still leaves them out of every rate (section 5, C2).
  - The exchangeability check runs on the claim's own runs (section 2.4).

### UC2: train a policy on the batch, then claim on a frozen checkpoint

- **Declares.** A batch training set-up with requirements and their step margins as signals
  (O9); the learner's reward from them (ml-training-interface.md D9); after training, the
  checkpoint's hash and the claim spec.
- **Runs.** Training on the batch (search stream, not counted). Then a confirm sample on seats
  (agreement both ways). Then the claim on seats, with the policy as a seats pilot (C3,
  cross-fidelity replay), its own seed applied.
- **Found.**
  - A reward built only from safety margins is maximised by not moving; `reach_goal`'s progress
    proxy must be in it (survey section 5).
  - **Fresh means unseen.** The claim's run seed is declared after the checkpoint is frozen, so
    no claim draw can have been a training draw.
  - The claim is about the checkpoint on seats; the batch's agreement is reported beside it, not
    folded in.

### UC3: failure modes of the lead-car-brakes family, ranked by the base

- **Declares.** The family's subtypes (one category, a scenario each, each with its base); a
  search spec with the bandit over cells and the archive's descriptors (lead deceleration,
  headway at onset; optionally the ego's brake onset delay).
- **Runs.** For Autoware, search on seats (a night is 200 to 300 runs) or on the batch with a
  surrogate pilot; each elite confirmed k = 3 on seats.
- **Out.** The archive: per bin, the elite, x/3, and the bin's base mass.
- **Found.**
  - Autoware does not run on the batch (section 2.5).
  - Ranking by pointwise base density is parameterisation-dependent; rank by the bin's base mass
    over parameter descriptors.
  - Ranking across subtypes needs each subtype's weight: one base per scenario does not give it.
    Without supplied exposure statistics, modes are ranked within their subtype only, as the
    headline is per category (section 7, item 4).

### UC4: a regression after a pilot update

- **Declares.** The new system under test; the old archive as a regression suite.
- **Runs.** Every claim of the old system is void; the new one starts at "not shown". Each old
  elite record is replayed on the new pilot (`scensim run --replay`); then a new search seeded
  from the old elites; then a fresh claim.
- **Out.** Per old mode: still failing (x of k), or not seen in k runs.
- **Found.**
  - A record has no pilot identity, so it replays on any pilot; good. A replay rebinds `world`
    and `car` from the replaying stack (projects-and-pilots.md), so a car or world change shows
    in the bound record; a changed scenario file refuses to replay.
  - **"Fixed" needs more runs than "reproduced".** A mode that failed 1 time in 3 still passes 3
    runs with probability 0.30. The regression report gives counts and calls a mode fixed after
    8 passes in a row (section 2.6).
  - The old archive's behaviour descriptors were measured on the old pilot; the new pilot's
    behaviour moves runs between bins, so the archive is rebuilt, not reused.
  - Replaying the archive is a check on selected records, never a claim.

### UC5: pilots A and B on the same samples

- **Declares.** One claim stream, each record run on both pilots.
- **Common random numbers.** A record holds the values, the scenario's seed and the NPC pilots'
  seeds and no pilot identity, so both pilots meet the same draw. The world's seed is recorded
  only (no world server takes one yet), and Autoware's own randomness is not seeded: those are
  not common.
- **Out.** Each pilot's own claim (the runs are fresh draws from the base for each), and the
  paired difference: the discordant pairs (A fails, B passes; and the reverse) give a sign test,
  sequentially an e-process on the discordant pairs.
- **Found.** "Is B no worse than A" is a **comparison claim**, a third kind besides the headline
  and the cell. It comes after the first build (section 7, item 5); until then each pilot's own
  claim is made from the shared draws, and the paired counts are reported without a verdict.
  No report pairs runs by record across pilots; `scensim runs fidelity` pairs a replay with its
  original on the same pilot.

### UC6: a developer report attributing a failure to perception

- **Declares.** The failed run.
- **Runs.** The original repeated 3 times; perception swapped 3 times; if still failing,
  prediction swapped 3 times (non-reactive agents only). Up to 9 diagnostic runs.
- **Out.** Per module, failing counts with and without the swap; the friction utilisation for
  planning against control.
- **Found.** The decision's 1 or 2 extra runs do not separate a module from nondeterminism; the
  truth-to-perception component is missing; the diagnostic stream and its rule are new
  (section 2.7). The whole case is a later phase (section 10, item d).

## 5. Conflicts with existing docs

| # | Doc | It says | This draft | Resolution |
|---|---|---|---|---|
| C1 | sample-record.md section 5 (K7) | an errored run is filled in at its cell's failure share, with a bracket; a lost run is not in n | errors by cause (section 2.4) | **settled** (item 3): the claim stream classes errors; pilot errors and lost runs are failures, harness errors are excluded under a cap with K7's bracket beside the verdict; K7's own rule stays for rates outside claims |
| C2 | sample-record.md section 8; projects-and-pilots.md | runs with seeds not applied are never pooled into rates; a stack pilot (Autoware) never gets the record's seed | claims on Autoware | **settled** (item 2; the report by section 9, item 2): such runs count in claims and in the report's rates, marked, with the exchangeability gate. Section 8 changes when built |
| C3 | sample-record.md section 8 | a t-tuple is covered at one run | 3 judged runs, weighted | change section 8 when built |
| C4 | sample-record.md section 10 (K11) | the generations' own estimate is biased; a search record's `normaliser` is null; the rate comes only from the fresh stage | a search draw counts toward a rate only with a proposal fixed before the draw and an exact weight | **settled** (item 1), and consistent with K11 as built: its fresh stage qualifies, its generations do not today |
| C5 | survey-risk-categories.md question 4 | category weights from local statistics, the U.S. typology as a labelled placeholder until then | one headline per category | **settled** (item 4): no cross-category headline until exposure statistics are supplied; this replaces the placeholder for claims |
| C6 | scenario-description.md section 5 | the scenario carries its base, the suite how it is explored | requirements in either | **settled** (item 8): the suite overrides by name, recorded |
| C7 | scenario-description.md section 6 | a per-process pilot runs on seats only | O6: the batch screens | the batch screens only pilots it can run (section 2.5) |
| C8 | ml-training-interface.md D9 | scensim streams observations and events, not rewards | O9: scensim computes margins | margins are judge outputs; the reward stays the learner's. D9's wording gains "margins" |
| C9 | the T3 and example suites | `retry: {on: error, times: 1}` | errors by cause | retry off in the claim stream; a harness error is replaced by a fresh draw, not retried on the same record |
| C10 | gap-campaign.md | confirm by 3 re-runs; MAP-Elites and bandits for verdict gaps | O4 to O6 | consistent; the same designs, a different target |

## 6. Changes made by the walk-through

Against the decisions as first written (section 1):

1. Pass or fail is the trace's robustness (the minimum over the run for `always`), not the step
   margin at the run's end (R).
2. A liveness requirement has no step robustness; its signal is a declared progress proxy (R).
3. A claim tests the conjunction of its safety requirements, one test per claim (R).
4. Requirements have a kind; `comfort_decel` is a quality requirement and decides no claim (R).
5. `ttc_min` is for same-path conflicts only (R).
6. "A fixed pilot" became the whole system under test: pilot, car, world, simulator, scensim
   commit (P).
7. A fourth stream, diagnostic, for runs whose pilot reads truth (S, O7).
8. A claim's outcome is holds, not shown or refuted; refuted needs its own test; the test and
   its budget are declared before the first run; after a zero-failure claim's first failure no
   other test may be chosen (O1).
9. The joint bound is Bonferroni over the headline and the critical cells, α/(m + 1); its cost
   is in section 2.4 (H).
10. Headline runs in a critical cell count toward its claim; only the shortfall is drawn within
    the cell (H).
11. The estimand includes errors and lost runs, and the measured error rate makes a 1 % claim
    unpassable today (O2, section 3).
12. Retry is off in the claim stream (O2).
13. Exchangeability (the pilot reset between runs) is stated as an assumption to check.
14. The batch screens only pilots it can run; Autoware's search runs on seats or with a
    surrogate (O6).
15. The confirm stream also samples the batch's passes, so agreement is measured both ways
    (O6).
16. Confirmation reports x/3; reproduced at 1 or more, stable at 3 (O6).
17. Modes are ranked by the base mass of a parameter-space bin, not by pointwise density (O5).
18. Attribution repeats the original and each swap 3 times, up to 9 runs, not 1 or 2; prediction
    swaps only non-reactive agents (O7).
19. A regression calls a mode fixed only at a declared repeat count; the archive is rebuilt for
    the new pilot (UC4).
20. A claim's run seed is declared after the checkpoint is frozen (UC2).
21. Coverage counts judged runs only (O8).

From the user's decisions on section 7 (2026-12-02):

22. Errors are classed pilot, harness or unattributed; harness errors are excluded under a cap
    (default 2 %), with the all-failures bracket beside the verdict; today's 57 are mapped
    (section 3).
23. Claims use runs whose pilot did not take the record's seed, recorded, with an
    exchangeability check on robustness, early runs against late ones.
24. One headline per category; no cross-category headline without supplied exposure.
25. A mode is fixed after 8 passes in a row.
26. The suite overrides a scenario's requirement by name, and the override is recorded.

Of 133's suspicions: (a) confirmed, and larger: 299 seats runs is about 10 hours, and with one
critical cell 626 to 736 runs, 21 to 25 hours. (b) confirmed: Bonferroni, cost in section 2.4.
(c) confirmed: 13 % on the Autoware-on-Isaac suites, against about 0.1 % needed. (d) partly: the
record supports common values, scenario seeds and NPC seeds; not the world's seed or Autoware's
randomness. (e) no written rule exists either way; the draft adds one.

## 7. Decisions (user, 2026-12-02)

The walk-through left eight questions; the user decided each (via 133). They are folded into
sections 2 to 5.

1. **Search runs and rates.** A search run counts toward a rate only if its proposal was fixed
   before the draw and its weight is exact; otherwise it is diagnostic. K11's generations count
   only where they meet that (section 2.5).
2. **Seeds not applied.** Claims may use runs where the pilot did not take the record's seed.
   The fact is recorded, and an exchangeability check (early runs against late runs) is run
   (section 2.4).
3. **Errors, by cause.** A pilot-caused error (Autoware never engages, say) counts as a
   failure. Harness errors are excluded, but a claim is void if they exceed a declared cap,
   default 2 %. The classes and today's 57 errors mapped onto them: sections 2.4 and 3.
4. **No cross-category headline** until exposure statistics are supplied; one headline per
   category.
5. **The comparison claim** ("B no worse than A") comes after the first build. Not yet: until
   then, paired counts without a verdict (UC5).
6. **Fixed** after 8 passes in a row: a failure chance of 1/3 or more is excluded at 95 %
   (section 2.6).
7. **Reset, not restart.** The pilot is reset within one stack, with the exchangeability check;
   the full stack restarts per run only if the check fails (section 2.4).
8. **Requirement precedence.** A suite overrides a scenario's requirement by name, and the
   override is recorded (section 2.1).

**Not yet** (after the first build): the comparison claim (item 5).

## 8. What still does not fit

Section 9 answers the seven items this section listed at 7dfff5f9; its items 1 and 3 were then
corrected on the two this section listed at 5ed3ee97 (the per-cell cap at small counts, the
gate's false voids). What remains:

1. **Many cells, one cap.** The per-cell test runs once per cell, each at 95 %. In a cell whose
   true harness rate sits at the cap the test fires by chance about 1 time in 20; with many such
   cells some claim will be voided spuriously. It bites only when the harness rate is near the
   cap, where a void is cheap to defend; left as is.
2. **Reducing the errors** (issue 235) decides when the first claim on Autoware on Isaac is
   possible; nothing in this design changes the rates of section 3.
3. **Hand attribution and open claims** (section 10, item g). Since a reason can be reclassed
   only before a claim opens, a harness error with a new reason that appears during a claim
   stays a failure in that claim. A new harness failure mode found mid-claim can therefore end
   a zero-failure claim as "not shown". That is the conservative choice; the reason table should
   be grown from search and confirm runs before claims are opened.
4. **The gate's split** (section 10, items b and f). Sharing the gate's 0.01 over its tests (this
   pass's choice, Bonferroni) keeps false voids at about 1 in 100 however many stacks run, at
   less power per test; testing each at 0.01 would void about (s + 1) in 100 claims on s
   stacks. 133's proposal named the tests, not their level; the user may correct it.
5. **The scales** (section 10, item f) set how requirements are weighed against each other in
   the gate's minimum. A badly chosen scale makes one requirement dominate the gate and hides a
   drift in the others; the catalogue's defaults are a builder item.

## 9. Proposals on section 8 (133, 2026-12-02; the user may correct them)

1. **Exchangeability is a validity gate**, not part of the claim's α: a permutation test on
   robustness, early half against late half, at 0.01 (corrected from 0.05: about 1 false void
   in 100 claims, at less power against a degrading stack). If it fails, the claim is void and
   is rerun after a full restart. It misses slow drift (section 2.4).
2. **The coverage report follows decision 2**: runs whose pilot did not take the record's seed
   enter its rates, marked as such (section 2.8).
3. **Harness errors per cell.** They are reported per cell, and a claim is also void when any
   one cell's one-sided 95 % Clopper-Pearson lower bound on its harness rate exceeds the cap
   (corrected: no 5-draw minimum, which voided on a single error in a small cell) (section 2.4).
4. **Unattributed errors** take each verdict's conservative side (corrected, from 139's review
   of T6, accepted by 133): toward **holds** they count as failures, toward **refuted** they do
   not (only judged failures and pilot errors count there). The attribution is recorded per run
   as `error_class` and evidence, by whoever triages it (section 2.4).
5. **Bandit-driven search runs** give per-cell conditional rates only, which need `cell_mass`;
   the headline rate comes from the claim stream only (section 2.5).
6. **The error rates** are issue 235, assigned separately, not a design item (sections 2.4, 3).
7. **Claims are per simulator.** A statement across simulators is a family of claims, corrected
   as critical cells are (section 2.2).

## 10. After the builder review (2026-12-02)

Decided by the user:

- **(a) The first build** is the claim path end to end (requirements, margins, the e-process, the
  gates, the report) on a pilot that can pass a claim: the `simple` pilot or a frozen RL
  checkpoint. Search, the archive and confirm come next. Autoware claims wait on issue 235.
  Section 11 gives the build order.
- **(b) Seats and hosts.** A claim's runs may spread over several seats and hosts only when each
  runs the identical system under test (the same commits, spec, world and simulator). Host and
  seat are recorded per run. The gate compares the stacks with each other, and early against
  late within each stack (sections 2.2, 2.4).
- **(c) Requirement forms.** The catalogue, plus user formulas of one top-level `always` or
  `eventually` over a fixed set of predicates with thresholds. No nesting yet. `in_lane` and the
  shared-path test for `ttc_min` are built-in predicates (section 2.1).
- **(d) Ground-truth substitution** (truth to perception) moves to a later cross-repository
  phase. The first plan has margins and failure modes, without module attribution (sections
  2.3, 2.7, UC6).

133's calls, proposals the user may correct:

- **(e) The headline is per scenario** (one subtype each). A category headline needs exposure
  weights across its subtypes (decision 4); until then the subtypes are reported side by side
  (section 2.4).
- **(f) The gate's scalar** is each safety requirement's robustness divided by a declared scale
  per requirement (a catalogue default), the minimum over requirements. Errored runs are
  excluded from the gate; the error rules already count them (section 2.4).
- **(g) Error classing is automatic** at the run's end, from a table of reason strings
  (section 3's mapping), so the e-process can step every run. An unmatched reason is
  unattributed and counts as a failure. Manual reclassing only before a claim is opened, never
  after a result (section 2.4).

Left to the builder: the confidence sequence for *refuted*, draws within a cell, the bandit's and
the cross-entropy search's details, the archive's descriptor bins, and the catalogue's scales.

## 11. Build order

Each step has acceptance tests that must pass before the next starts. Steps 1 to 6 are the first
build (section 10, item a).

| Step | Builds | Accepted when |
|---|---|---|
| 1 | **Requirements and margins**: the catalogue and one-level user formulas, evaluated on the truth stream; per-step margins and the trace's robustness | on recorded runs, `no_contact`'s robustness equals the closest gap of `scensim.truth closest`; a run with a contact gives robustness ≤ 0; each catalogue predicate on a hand-made trace gives the margin worked out by hand; a nested formula is refused by name |
| 2 | **The claim spec and the claim stream**: p₀, α, critical cells, the test and its budget, the harness cap, the scales, the reason table's version, the run seed, the system under test; draws from the base or within a cell | a spec with `retry` is refused; a change to an opened spec is refused; a run whose system under test differs (another commit, spec hash, world, simulator) is refused and not counted; each run records stream, host, seat and unbound seeds |
| 3 | **Error classing**: the reason table, automatic at the run's end | section 3's 57 reasons map to its classes, 31 pilot, 23 harness, 3 unattributed; an unknown reason is unattributed; reclassing after the claim's first result is refused |
| 4 | **The tests**: zero-failure and the mixture e-process, stepped after every run, with the Bonferroni family | on simulated Bernoulli runs: zero-failure holds at exactly 299 runs for p₀ = 0.01, α = 0.05, and 368 per claim with one critical cell; the mixture reaches 449, 683, 882 runs at 0, 1, 2 failures; at true p = p₀ the share of claims that hold is at most α over 10⁴ repetitions |
| 5 | **The gates**: the harness cap overall and per cell (Clopper-Pearson), the exchangeability gate on scaled robustness, within stacks and across them | on simulated runs: 1 of 5 harness errors in a cell does not void at a 2 % cap, a cell whose lower bound passes the cap does; i.i.d. runs are voided at most about 1 time in 100 over 10⁴ repetitions; a step change in the mean scalar between the halves, or between two stacks, is detected |
| 6 | **The report**: the verdict (holds, not shown, refuted, void and why), n, failures, errors by class, the all-failures bracket, the gates' results, the system under test | end to end on seats: the `simple` pilot (or a frozen checkpoint) on a scenario with a fitted base passes a zero-failure claim at p₀ = 0.05 (59 runs, about 2 hours); the same pilot under a requirement it cannot meet (a `ttc_min` threshold above what it keeps) ends not shown at its first failure |
| 7 | **Coverage changes**: 3 judged runs per cell or t-tuple, weighted; runs with unapplied seeds entering, marked | the report's counts on a recorded set match a hand count |
| 8 | **Search, archive and confirm** (next): the bandit over cells, K11 within a cell, MAP-Elites, confirm k = 3 and the agreement both ways | to be written with the step |
| later | ground-truth substitution (section 2.7); Autoware claims (after issue 235); the comparison claim (section 7, item 5) | |
