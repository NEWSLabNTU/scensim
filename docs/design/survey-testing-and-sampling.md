# Testing and sampling: claims, feedback and search (study)

Status: literature study, 2026-12-02 (241, for 133's user). It is not a design. The user builds
the framework from principles after it; section 7 offers candidates.

**The question.** A testing and sampling framework, from principles, for three things:

1. **A capability claim with stated confidence for the fewest runs.** "Autoware avoids
   obstacles": P(fail) ≤ p in each cell, at 95 %.
2. **Quantitative feedback from the scene to the autopilot**, as an RL training signal and as
   a report.
3. **A sampler and scenario selector** that reach high coverage and exploit failures, at the
   least test effort.

Five areas answer it: A (a rare rate with confidence), B (stopping and allocation), C
(coverage), D (failure search), E (feedback). Each method is given with its assumptions, the
guarantee it gives, its cost in runs and how it fits what we have:
[survey-risk-categories.md](survey-risk-categories.md) (cells, purposes A and B),
[sample-record.md](sample-record.md) section 5 (K7's estimators), section 8 (the coverage
report) and section 10 (K11's search), and
[scenario-description.md](scenario-description.md) sections 5 and 7.

**Sources.** Every reference in section 8 was located online during this study, with its link.
The marks say how far it was read: **[F]** full text, **[A]** abstract, listing or catalogue
page only, **[S]** seen in search results with a matching title and metadata, not opened. A
claim that could not be checked is marked **UNVERIFIED** where it is made. Run counts without a
reference were computed for this study (scipy, α = 0.05) and say so.

**Our cost of a run.** On seats, an Isaac T3 run of Autoware takes about 3 minutes with its stack
start (241, 2026-12-02: six runs in 19 minutes). A night is a few hundred runs, a cell's 300
runs is 15 hours. The batch executor (Isaac Lab) runs a compilable scenario many times faster
but without Autoware. Every method below is judged by what it asks of that budget.

## 1. Area A: a rare failure rate with confidence

The baseline: plain Monte Carlo on i.i.d. runs needs about 43/p runs for a 30 % relative
half-width at 95 % (1.96² (1 − p) / (0.3² p), computed): 43 000 runs for p = 10⁻³. Every method
in this area trades an assumption for runs. Corso et al. [D20] frame the whole field as three
tasks (falsification, most-likely failure, failure-probability estimation); area A is the third.

| Method | Assumptions | Guarantee | Cost in runs |
|---|---|---|---|
| **Zero-failure bound** (rule of three [A1], Clopper-Pearson [A2]) | i.i.d. runs from the distribution the claim is about | exact one-sided coverage ≥ 1 − α at any n fixed in advance | n = ln α / ln(1 − p) ≈ 3/p: 59 for p = 0.05, 299 for 0.01, 2995 for 0.001; with failures more: 93 (one), 124 (two), 208 (five) at p = 0.05 (computed) |
| **Beta posterior** (Jeffreys; Brown, Cai and DasGupta [A3]) | exchangeable runs; the prior is part of the claim | a posterior statement, exact given the model; no frequentist coverage at zero failures (Jeffreys under-covers at the boundary: UNVERIFIED, recalled, not re-read) | 0 failures: the 95 % upper credible bound is ≈ 1.92/n, 36 % below Clopper-Pearson's 3/n (computed); much less only with an informative prior |
| **Conservative Bayesian inference** (Zhao, Robu et al. [A4, A5]) | partial prior knowledge (a previous version, other ODDs) stated as constraints | the most pessimistic posterior consistent with them | fewer than 3/p when the prior evidence is good; [A5] shows "conservative" priors that are in fact optimistic |
| **Importance sampling with cross-entropy**, accelerated evaluation (Zhao, Lam, Peng [A6, A7, A8]) | a closed-form naturalistic density P(x) of a few variables per scenario type; q > 0 wherever P·1[fail] > 0 | unbiased under the modelled P; CLT interval (asymptotic) | 2 000 to 20 000x over naturalistic driving on cut-ins [A6, A]; 300 to 100 000x on car following [A7, A]; deep IS 43x fewer than plain MC for 10 % relative error [A8, A]; the CE stages cost runs of their own |
| **NADE and D2RL** (Feng, Liu et al. [A9, A10]) | a naturalistic multi-vehicle environment (NDE) with P(u \| s) evaluable at every step; Markov behaviour models; a surrogate of the AV for criticality | unbiased **with respect to the NDE**, not to real roads; defensive IS q = ε·P + (1 − ε)·criticality keeps q > 0 | tests to a 30 % relative half-width: about 500x and 6000x below the NDE in 2021 (ε = 0.5 recommended); D2RL about 2100x in simulation, and **Autoware on a Lincoln MKZ** on test tracks: 156 and 117 tests, about 10⁵x [A10, F]. The adversary's training is not counted |
| **Subset simulation, multilevel splitting** (Au and Beck [A11]; Cérou and Guyader [A12, A13]) | a continuous score whose levels nest toward failure; splitting needs a mid-run clone of the state, subset simulation only parameter-space MCMC | fixed-level splitting unbiased; AMS unbiased with a CLT; subset simulation asymptotically unbiased | about L = log p / log p₀ levels of N runs: p = 10⁻⁶, p₀ = 0.1, N = 1000 is 6000 runs (computed). Norden et al. [A15]: AMS **in CARLA** on OpenPilot, failures at about 10⁻⁴ a run, up to 10x lower variance, ahead of MC only below 10⁻³ [F] |
| **CE-IS on a full stack** (O'Kelly et al. [A14]) | a search space of about 500 dimensions; perception included | adaptive IS, asymptotic | 2 to 20x over plain MC, with CE stages of 20 to 100 iterations of 10³ to 5·10³ runs [F] |
| **"Driving to Safety"** (Kalra and Paddock [A16]) | miles i.i.d. from deployment; constant rate | frequentist | 275 M failure-free miles to bound fatalities below the human rate; 8.8 B to estimate it to ±20 %; 11 B to show 20 % better with 80 % power [F]. The same arithmetic holds per simulated run |

**What these say.** The cheap claims are only as good as the distribution they are made under.
Accelerated evaluation and NADE are unbiased under a fitted naturalistic model, and say so; a
zero-failure bound is about the distribution the runs were drawn from, not the road's. Splitting
needs a clone of the autopilot's state mid-run, which Autoware does not allow; subset simulation
over scenario parameters (each step a full run) does not. The one published figure near our
budget is D2RL's: an Autoware rate to a 30 % half-width in about 150 tests, after training an
adversary and against an NDE.

**How it fits ours.**

- K7's **plain estimate** (`Σ w f / n`, its `normaliser` exact) is the IS estimator of [A6]
  and [A9]; its condition (base and proposal normalised on one support) is their support
  condition.
- K11's **cross-entropy search** is [A6]'s CE, and its **defensive mixture** 0.9 g + 0.1 base
  is NADE's ε-defensive IS with ε = 0.1 (NADE recommends 0.5).
- K11's **`upper_exact`** (weight cap × Clopper-Pearson) is the zero-failure bound carried
  through bounded weights.
- **The estimand** (P(failure and cell) under the base, `cell_mass` for the conditional) is the
  "unbiased with respect to the NDE" statement made explicit.
- **The base** is fitted from public datasets (survey-risk-categories.md, question 1), as
  NADE's NDE is from naturalistic data. A claim about Taiwanese roads needs that base, or an
  argument like [A4]'s.

## 2. Area B: stopping with the fewest runs, and spreading runs over cells

A fixed-n bound holds only for an n fixed before the data. Looking after every run and stopping
when the bound clears p inflates the error, toward 1 with unboundedly many looks (the law of the
iterated logarithm). "Run 59; if one failed, run 34 more" is the same mistake.

| Method | Assumptions | Guarantee | Cost in runs (computed unless cited) |
|---|---|---|---|
| **SPRT** (Wald [B1]; optimality, Wald and Wolfowitz [B2]) | i.i.d. Bernoulli; H0 p = p₀ and H1 p = p₁ < p₀ fixed in advance | type I ≤ α, type II ≤ β at p₀ and p₁; no promise inside (p₁, p₀); among tests with no larger errors it minimises the expected runs at p₀ and p₁ | p₀ = 0.05, p₁ = 0.01, α = 0.05, β = 0.1: 70 expected runs if the system never fails, 96 at p = 0.01, a peak of 104 at 0.02, 48 at 0.05, 18 at 0.1; the fixed-n test with the same errors needs 153. A narrow zone costs ∝ 1/(p₀ − p₁)² |
| **SPRT in statistical model checking** (Younes and Simmons [B3]; Legay et al. [B4]) | as above | as above | Chernoff-Hoeffding sizing ignores small p: ε = 0.01 is about 18 400 runs |
| **E-values, test martingales** (Shafer et al. [B5]; Grünwald et al. [B6]; Ramdas et al. [B7]) | E[X \| past] = m under the null; no alternative needed | type I ≤ α at **any** stopping time (Ville's inequality); e-values from successive batches multiply | a uniform mixture over p₁ in [0, p₀], p₀ = 0.05: 88 runs at zero failures (fixed n: 59), 134 at one (93), 277 at five (208); about 1.3 to 1.5x. Committing to "no failure at all" (p₁ = 0) costs nothing: exactly 59, but one failure ends that test |
| **Confidence sequences** (Howard et al. [B8, B9]; Waudby-Smith and Ramdas, betting [B10]) | bounded runs; a martingale model | intervals that hold at every n at once | width × √(log log n) against fixed n; tuned boundaries cost 1.2 to 2x in runs over practical horizons [B8]; the betting CS adapts to the small variance p(1 − p), where a Hoeffding CS is about 10x too wide |
| **"Anytime validity is free"** ([B11], authors UNVERIFIED, not read) | | claims a fixed-n test can be made anytime-valid at no cost | |

**Many cells.** "P(fail) ≤ p in **each** cell" is a joint claim and needs the family-wise error,
not the false discovery rate:

- **Bonferroni** (each cell at α/m; with e-values, reject at e ≥ m/α) needs no independence and
  holds with per-cell e-processes stopped at will. Zero failures at p = 0.05: 135 runs a cell
  for m = 50 cells instead of 59 (ln(m/α)/p against ln(1/α)/p), 6750 in all. The cost grows with
  log m.
- **e-BH** (Wang and Ramdas [B12]) controls the false discovery rate under any dependence:
  triage ("which cells look safe"), not certification.
- **Thresholding bandit** (Locatelli et al. [B13]): with a fixed budget, classify every cell as
  above or below p; runs go to the cells near the threshold; error decays as exp(−T/H). It
  is not a per-cell certificate; pair it with an e-process for the claim. Best-arm
  identification with fixed confidence (Kaufmann et al. [B14]; Garivier and Kaufmann [B15];
  lil'UCB [B16]) is the same machinery for "find the worst cell".
- **OCBA** (Chen et al. [B17]) and **feasibility determination** (Szechtman and Yücesan
  [B18]): asymptotic allocations, no finite-sample guarantee, a normal approximation poor near
  p = 0.
- **Neyman allocation** [B19] is right for one **aggregate** rate over cells with exposure
  weights (n_c ∝ w_c σ_c), wrong for a per-cell claim.

**In AV testing.** Zhao, Aghazadeh-Chakherlou et al. [B20] argue that scenario-based testing
lacks stopping rules and residual-risk estimates, and that full coverage bounds no
per-scenario failure probability [A]. SMC has been applied to AV controllers [B21, B22];
Katz et al. [B23] combine Gaussian-process smoothing with thresholding bandits for perception
requirements (aircraft, not cars); SAVME [D16] is a Thompson bandit over scenarios and
simulator fidelity. **No paper was found that applies e-values or confidence sequences to AV
scenario budgets with per-cell certification**, on one targeted search: an open niche, or a
gap in the search.

**How it fits ours.** We have no stopping rule. A batch is drawn at a size fixed in its spec
(K11's `n`), and the coverage report (section 8) computes Wilson or plain intervals at that n.
A study that reads the report and draws more runs where an interval is still wide is peeking,
and the report's 95 % no longer holds. The overall rate over categories (`exposure`) is a
weighted mean with an approximate interval, not a joint per-cell claim.

## 3. Area C: coverage

**None of the ODD standards defines a coverage metric.** They define the space.

| Source | What it defines | Coverage? |
|---|---|---|
| ISO 34503:2023 [C1, A] | a hierarchical ODD taxonomy and a definition format; excludes test procedures for ODD attributes | none |
| BSI PAS 1883:2020 [C2, A] | the minimum taxonomy ISO 34503 took over; withdrawn (2025, per BSI's portal) | none |
| ASAM OpenODD (concept paper [C3, F]; 1.0.0, 2025) | a machine-readable ODD language | the concept paper proposes, as an extension: equivalence-class bins, a minimum of hits per bin ("e.g. at least 10"), the share of bins that meet it, optionally weighted by exposure; and warns the dimensions are not independent. The standard's page lists none |
| PEGASUS: Menzel et al. [C4, F]; the 6-layer model [C5, A] | functional, logical (parameter ranges, distributions, relations) and concrete scenarios; layers L1 road to L6 digital information | Menzel et al. say the sampling methods of the time lack a method for meaningful test coverage (paraphrase); no metric, no run counts |
| SOTIF, ISO 21448:2022 [C6, A] | four areas (known or unknown, hazardous or not); triggering conditions; acceptance criteria and validation targets | none; the validation target is an exposure argument (hours, km, scenario exposure), Putze et al. [C7, A]. The exact normative definitions are UNVERIFIED (paywalled) |
| de Gelder et al. [C8, A] | coverage of driving data by a scenario database: tag, time, actor and actor-over-time metrics | 100 % reachable under conditions, on more than 200 000 highD scenarios |

The operational definitions, with a number and what it guarantees:

| Notion | "Covered" means | Cost | Main assumption |
|---|---|---|---|
| **t-way covering arrays** (Kuhn et al. [C9, C10, F]) | every t-tuple of factor levels at least once | grows as vᵗ log n: an Android example needs 29, 137, 625, 2532, 9168 tests for t = 2 to 6, 0.02 to 5.3 % of exhaustive [C10, F] | failures involve few factors (NIST's studies: 1 to 6); no event sequences; levels chosen well |
| **k-projection** (Cheng, Huang and Yasuoka [C11, F]) | every k-projection of class combinations hit a **required number** of times, with weights | exact coverage under constraints NP-hard; minimal sets by 0-1 programming | classes and weights given |
| **Situation coverage** (Alexander et al. [C12, F]) | each situation (or combination of situation elements of an ontology) exercised | a product space unless k-wise | the ontology is complete |
| **Trajectory coverage** (Hu et al. [C13, A]) | road blocks the ego drove | cheap; a fuzzing signal | the grid is meaningful |
| **Low-dispersion sequences** (Paracosm [C14, S]) | every point of the box within d of a run | (1/d)^D | a continuous box |
| **Neuron coverage** (DeepXplore [C15, S]) | neurons above a threshold | cheap | shown misleading: more coverage went with fewer defects found [C16, S], [C17, S] |

**Evidence that coverage helps.** On AV functions it is thin. Situation coverage found about as
many faults as random generation, in a simple simulated car [C18, F] and in CARLA at an
intersection [C19, F], where it gave more insight into edge cases. On an AEB function, t = 3
combinatorial testing found every fault type, and search-based and random testing not in every
experiment (Klück et al. [C20, S]). Sim-ATAV (Tuncali et al. [C21, S]) puts covering arrays on
the discrete parameters and falsification inside each cell: the common hybrid.

**What every notion assumes.** A discretised space, a trusted partition, and factors treated
as orthogonal (constraints remove infeasible tuples). None implies safety: a factor the model
lacks is SOTIF's area 3, and coverage is 100 % without it.

**How it fits ours.** The coverage report (section 8) already has three of these: categories
covered (a catalogue), **t-wise coverage** of each category's cell attributes, and per-cell
rates. Its cells are computed from what the world applied, never labelled (scenario-description
section 7), which none of the sources requires and which closes a hole they leave open. It
counts a tuple covered at one run: no minimum hits (ASAM, k-projection), no weights on tuples
(only `exposure` on categories), and no notion of continuous coverage inside a cell. The
6-layer model and ISO 34503 are candidate attribute vocabularies for `cell_attributes`.

## 4. Area D: failure search

Every method here treats the stack as `x → trace → score`. They differ in what x is (a vector
fixed at the start, or a disturbance per step), the score (a Boolean, a robustness, a
likelihood-weighted reward), and what comes out (one counterexample, an error table, an
archive). **None gives a failure rate**; the rate is area A's.

| Method | Assumptions | Guarantee | Cost (reported) |
|---|---|---|---|
| **Scenic and VerifAI** (Fremont et al. [D1, D2, D3]; Dreossi et al. [D4]): samplers random, Halton, CE, annealing, BO; a UCB bandit over per-variable buckets (Viswanadha et al. [D6], not Ghosh) | a low-dimensional vector fixed at start; a scalar ρ; x → ρ a function | none; an error table; random sampling of the Scenic prior gives an empirical failure fraction | **LGSVL and Apollo** [D5, F]: 1294 runs, about 2 % violated (about 26 counterexamples); on the track, 62.5 % of sim-unsafe tests were unsafe and 93.3 % of sim-safe tests safe; **five reruns of one test spread**, Apollo being nondeterministic. RV 2021 on CARLA: 5 workers, 3 to 5x the runs an hour; the bandit found fewer counterexamples than CE but more diverse ones |
| **STL falsification** (robust semantics, Fainekos and Pappas [D7]; Donzé and Maler [E1]; S-TaLiRo [D8]; Breach [D9]; ARCH-COMP [D10, D11]) | a deterministic model; quantitative STL; cheap runs | none, except Part-X: 95 % bounds on the falsifying volume, the only probabilistic one in 2024 | ARCH-COMP 2024: 10 trials a requirement, at most 1500 runs each [F]; 1500 runs is 75 hours of ours |
| **Adaptive stress testing** (Lee et al. [D12, D13]; Koren et al. [D14]; reward augmentation, Corso et al. [D15]) | per-step control from a deterministic start; all randomness from a settable seed; a per-step disturbance likelihood | the (approximately) most likely failure found, unnormalised; no completeness, no rate | 1.85·10⁶ to 1.6·10⁹ simulator steps by MCTS, 8·10⁵ to 10⁶ by deep RL, on a crosswalk [D14]; collisions "mostly the pedestrian's fault" in two of three scenarios |
| **Quality-diversity** (MAP-Elites [D17]; DeepHyperion [D18]; DeepJanus [D19]; HRI scenarios [D21]) | 2 to 4 computable feature descriptors; valid mutations | coverage of the chosen feature map | DeepHyperion, BeamNG: 140 to 213 failures per 10 hours against 5 for DeepJanus [F]; DeepJanus's frontier was "almost exclusively unrealistic roads" |
| **Bandits and competitions** (SAVME [D16]; AmbieGen [D22]; SBST and SBFT CPS tool competitions [D23, D24]) | discrete arms; fixed budgets | none on rate | SAVME up to 18x faster discovery over high fidelity alone; SBFT 2023 scored tools by **the share of a 4-D feature map their failures covered** (diversity), and an entry with the most tests had more than half invalid |
| **Multi-fidelity** (MF-BO, Shahrooei et al. [D25, D26]; AST and the backward algorithm, Koren et al. [D27]; ARIsTEO, Menghi et al. [D28]) | correlated fidelities; known cost per fidelity; for [D27] a reset to mid-trajectory states | counterexamples confirmed at the highest fidelity; absence proves nothing | [D27]: 6 to 44 % of the high-fidelity steps; ARIsTEO about 24 % more violations in 31 % less time than S-TaLiRo [A]; MF-BO "comparable at much lower cost" [A] |

**What these say.**

- **Budgets are out of reach on seats.** 1294 runs for 26 counterexamples [D5] is 65 hours of
  ours; ARCH-COMP's and AST's budgets are larger. The searches that fit are on a cheap fidelity,
  confirmed on the expensive one.
- **Diversity must be designed in.** CE and AST rediscover the same failure; the fixes are a
  bandit over buckets [D6], an archive over named features [D18, D24], or reward augmentation
  [D15].
- **Nondeterminism is under-addressed.** ARCH-COMP assumes determinism, AST seed replay. Only
  [D5] measured a stack's run-to-run spread, and recommends preferring low-variance tests.
- **Searches exploit the generator.** Pedestrian-at-fault collisions [D14], invalid roads
  [D24], unrealistic frontiers [D19], discrete-time artefacts (ARCH-COMP 2024). Validity and
  blame belong in the oracle.

**How it fits ours.**

- K11's search is VerifAI's CE over one cell, with what VerifAI lacks: a fresh stage for the
  rate and a defensive mixture. It returns one mode; the coverage report has no failure
  clusters yet (section 8).
- The gap campaign ([gap-campaign.md](gap-campaign.md)) already designed the diversity tools for
  its own target (SSv2 against CARLA verdicts): an Exp3 seed bandit, a MAP-Elites archive,
  confirmation by three re-runs, bisection of the boundary. They are not in the sampler.
- The batch executor and **replay fidelity** (`scensim runs fidelity`, sample identity across
  targets, [ml-training-interface.md](ml-training-interface.md) C2 and C3) are the
  multi-fidelity substrate: [D27] and [D28]'s "screen, then confirm" needs exactly a record that
  replays on seats. The policy (what to screen, how many confirmations) is not designed.
- **Run-to-run spread on seats** is measurable today: a replay of the same record is the
  measurement [D5] made by hand. It is not yet used to set how many confirmations a
  counterexample needs.

## 5. Area E: feedback from the scene to the autopilot

| Family | Dense per step? | Guarantee | Main risk |
|---|---|---|---|
| **STL robustness as reward** (Aksaray et al. [E2]; Li, Vasile and Belta [E3]; Balakrishnan and Deshmukh [E4]; smooth robustness, Pant et al. [E5]) | with windows on the partial trace [E4] or smoothing [E5]; whole-trace robustness is one number per episode | none for learning; [E2] bounds its approximation; Aksaray's mechanism (history state, log-sum-exp) is UNVERIFIED | trivial satisfaction (never moving keeps every distance); a min over predicates in different units; non-Markov; smoothing loses sign soundness |
| **Criticality metrics** (Westhofen et al. [E6], a catalogue with a suitability analysis; Mahmud et al. [E7]) | TTC, DRAC, BTN yes; PET only per event | none | TTC undefined when not closing and ill-defined for crossing and curved paths; blind to braking ability and to severity (delta-v) |
| **RSS** (Shalev-Shwartz et al. [E8]; assumptions, IEEE 2846 [E9]; in STL, Hekmatnejad et al. [E10]) | yes: the margin to the RSS distance | "not at fault" if every agent's assumptions hold | conservative; parameter-dependent; blame is not harm avoided; says nothing about perception, our likely failure source |
| **Adversarial and curriculum training** (RARL [E11]; PAIRED [E12]; prioritized level replay [E13]; ACCEL [E14]; AV: Wachi [E15], Learning to Collide [E16], AdvSim [E17], KING [E18]; survey [E19]) | generates scenes, not reward | none | unrealistic or unavoidable crashes unless constrained (regret with an antagonist [E12], credit only to the NPCs that caused it [E15], plausibility [E17]); thousands of rollouts; KING uses a differentiable proxy of CARLA's dynamics |
| **Module attribution**: planner-centric perception metrics (PKL [E20]; [E21]; perception zones [E22]; task-aware risk [E23]); ground-truth substitution (DVCA [E24]); interventional causal analysis on Autoware (IRCA [E25]); log-based (ACAV [E26]); co-mutation (ROCAS [E27]) | no, after the run | none | substitution costs a re-run per candidate; cascading faults; PKL assumes a learned planner stands in for the real one |
| **Driving scores as reports** (CARLA Leaderboard [E28, F]; nuPlan [E29]) | no, per episode | none | the aggregate hides the cause; one collision dominates a multiplicative penalty; route completion rewards aggression; not calibrated to harm |

**What these say.** Two properties pull apart. A dense signal for learning wants a margin every
step; a report wants interpretable lines per requirement and a cause. STL robustness gives both
a margin and its requirement, which is why falsification and reward shaping share it. Ground
truth makes attribution cheap in simulation: DVCA [E24] replaces a component with a
ground-truth substitute and re-runs, reporting 100 % component-level attribution on Apollo [A];
IRCA [E25] does it by intervention on Autoware's fusion pipeline (F1 above 0.95 on real faults,
[F]). For control against friction no paper was found; the usual practice is the friction
utilisation √(aₓ² + a_y²)/(μg) from truth: planned demand above μg is the planner's fault,
large tracking error below it the controller's.

**How it fits ours.**

- The reward is the learner's (ml-training-interface.md D9): scensim streams events and truth,
  not rewards. Area E's signals are therefore **what the truth stream and the judges must make
  computable**, not what scensim computes.
- The judges planned in survey-risk-categories.md section 6 are E's report side: collision and
  delta-v, the minimum margin (TTC, distance), and the reference driver (R157's models and a
  NIEON-like one, both).
- K11's score (the closest gap, box to box, from `scensim.truth closest`) is a robustness of
  "always gap > 0" with one predicate. The cooperative study's S0 risk ρ is the negated
  robustness of a four-predicate STL formula ([cooperative-driving.md](https://github.com/NEWSLabNTU/2026-coop-czp/blob/main/docs/design/cooperative-driving.md), in NEWSLabNTU/2026-coop-czp (private) since #130).
  There is no common form for a requirement's margin across the two.
- Attribution: the truth stream gives what DVCA and PKL need (perception output against truth
  per object per frame); a ground-truth substitute for Autoware's perception is not designed.

## 6. Gaps against ours

1. **No stopping rule.** Batches are fixed-n, and nothing stops a study from looking at the
   report and adding runs, which voids its 95 %. Neither an SPRT nor an anytime-valid e-process
   or confidence sequence exists in the sampler or the report.
2. **No joint claim over cells, and no allocation.** "P(fail) ≤ p in every cell" needs a
   family-wise level (α/m), and the runs should go where a cell is undecided (a thresholding
   bandit). The report gives per-cell intervals at their own α and an exposure-weighted overall
   rate.
3. **The unweighted bound is approximate.** The report's unweighted cells use a Wilson
   interval, whose coverage can fall below nominal with a few failures; a claim wants the exact
   one-sided Clopper-Pearson bound (3/n at zero failures, guaranteed at any n fixed in advance),
   which K11's `upper_exact` already uses on the weighted path.
4. **Run-to-run spread is measured but not used.** Replay fidelity pairs runs of one record;
   neither the search (how many confirmations a counterexample needs) nor a claim (whether runs
   of one seed are i.i.d.) reads it.
5. **One mode per search.** K11's CE converges to one failure; there is no archive over named
   features, no bandit over cells, and no failure clusters in the report. The gap campaign's
   designs for these are not in the sampler.
6. **No fidelity policy.** The batch path and replay exist; screening on the batch, confirming
   on seats, and estimating how far the batch's verdicts agree with seats' are not designed.
7. **Coverage counts one hit.** t-wise coverage marks a tuple covered at one run; no minimum
   count (ASAM's bins, k-projection), no weights on tuples, no coverage of continuous
   parameters inside a cell.
8. **No common margin form.** Judges, K11's score and S0's ρ each define their own; nothing
   makes a requirement's signed margin a first-class output usable as search score, dense
   reward and report line at once.
9. **No attribution on seats.** Truth is streamed, but no ground-truth substitute for a module
   exists, so a failure is not assigned to perception, planning or control.
10. **The claim's scope is implicit.** A rate is under the fitted base (a public dataset's
    region). The report says `estimand`, but no claim states what it is not about (real roads,
    another region), as NADE and CBI do.

## 7. Candidate principles

1. **Every number names its reference.** A rate, a bound or a coverage figure states the
   distribution it is under (base and proposal), the estimator, n, and the stopping rule. A
   claim about the road is a separate argument from a claim about the base (NADE's "unbiased
   with respect to the NDE", CBI's priors).
2. **Claims are sequential, anytime-valid and joint.** Each cell carries an e-process against
   its threshold, rejected at m/α for a joint claim; runs may then go wherever a cell is still
   undecided and stop when each is decided, without voiding the level. Search runs never count
   toward a claim; only fresh draws do (K11 already separates its fresh stage).
3. **Coverage is declared, weighted and counted, and is not safety.** A study declares its
   cells and the minimum runs per cell (or per t-tuple), weighted by exposure; the report gives
   coverage beside the rate, never instead of it.
4. **The cheap fidelity proposes, seats confirm.** Search and screening run on the batch; a
   counterexample counts when it reproduces on seats a stated number of times, the number set
   from measured run-to-run spread; the agreement between fidelities is a measured, reported
   quantity.
5. **One signed margin per requirement, from truth.** A requirement compiles to a signed
   robustness computed from the truth stream; the same value is the search score, the dense
   signal a learner may take, and the report's line; a failure is attributed by replacing a
   module with its ground-truth substitute and re-running.

## 8. References

Marks: [F] full text read, [A] abstract or listing, [S] seen in search results; UNVERIFIED as
stated.

**Area A**

- A1 J. A. Hanley, A. Lippman-Hand, "If nothing goes wrong, is everything all right?", JAMA
  249(13):1743-1745, 1983. <https://doi.org/10.1001/jama.1983.03330370053031> [S]
- A2 C. J. Clopper, E. S. Pearson, "The use of confidence or fiducial limits illustrated in the
  case of the binomial", Biometrika 26(4):404-413, 1934.
  <https://doi.org/10.1093/biomet/26.4.404> [S]
- A3 L. D. Brown, T. T. Cai, A. DasGupta, "Interval estimation for a binomial proportion",
  Statistical Science 16(2):101-133, 2001. <https://doi.org/10.1214/ss/1009213286> [A]
- A4 X. Zhao, V. Robu, D. Flynn, K. Salako, L. Strigini, "Assessing the safety and reliability
  of autonomous vehicles from road testing", ISSRE 2019. <https://arxiv.org/abs/1908.06540> [A]
- A5 X. Zhao et al., "Assessing safety-critical systems from operational testing: a study on
  autonomous vehicles", Information and Software Technology. <https://arxiv.org/abs/2008.09510>
  [A]
- A6 D. Zhao, H. Lam, H. Peng, S. Bao, D. J. LeBlanc, K. Nobukawa, C. S. Pan, "Accelerated
  evaluation of automated vehicles safety in lane-change scenarios based on importance sampling
  techniques", IEEE T-ITS 18(3):595-607, 2017. <https://arxiv.org/abs/1605.04965> [A]
- A7 D. Zhao, X. Huang, H. Peng, H. Lam, D. J. LeBlanc, "Accelerated evaluation of automated
  vehicles in car-following maneuvers", <https://arxiv.org/abs/1607.02687> [A]; journal volume
  UNVERIFIED
- A8 M. Arief et al., "Test against high-dimensional uncertainties: accelerated evaluation of
  autonomous vehicles with deep importance sampling", <https://arxiv.org/abs/2204.02351> [A]
- A9 S. Feng, X. Yan, H. Sun, Y. Feng, H. X. Liu, "Intelligent driving intelligence test for
  autonomous vehicles with naturalistic and adversarial environment", Nature Communications
  12:748, 2021. <https://doi.org/10.1038/s41467-021-21007-8> [F]
- A10 S. Feng, H. Sun, X. Yan, H. Zhu, Z. Zou, S. Shen, H. X. Liu, "Dense reinforcement
  learning for safety validation of autonomous vehicles", Nature 615:620-627, 2023.
  <https://doi.org/10.1038/s41586-023-05732-2> [F]
- A11 S. K. Au, J. L. Beck, "Estimation of small failure probabilities in high dimensions by
  subset simulation", Probabilistic Engineering Mechanics 16(4):263-277, 2001.
  <https://resolver.caltech.edu/CaltechAUTHORS:20120809-162908584> [A]; its error formula is
  UNVERIFIED (not re-read)
- A12 F. Cérou, A. Guyader, "Adaptive multilevel splitting for rare event analysis", Stochastic
  Analysis and Applications 25:417-443, 2007 [S]; DOI UNVERIFIED
- A13 F. Cérou, A. Guyader, "Fluctuation analysis of adaptive multilevel splitting", Annals of
  Applied Probability 26(6):3319-3380, 2016. <https://arxiv.org/abs/1408.6366> [A]
- A14 M. O'Kelly, A. Sinha, H. Namkoong, R. Tedrake, J. Duchi, "Scalable end-to-end autonomous
  vehicle testing via rare-event simulation", NeurIPS 2018. <https://arxiv.org/abs/1811.00145>
  [F]
- A15 J. Norden, M. O'Kelly, A. Sinha, "Efficient black-box assessment of autonomous vehicle
  safety", <https://arxiv.org/abs/1912.03618> [F]. (A14 and A15 are separate papers; the
  study's brief had merged them.)
- A16 N. Kalra, S. M. Paddock, "Driving to safety", Transportation Research Part A 94:182-193,
  2016. <https://doi.org/10.1016/j.tra.2016.09.010>; RAND RR-1478,
  <https://www.rand.org/pubs/research_reports/RR1478.html> [F]

**Area B**

- B1 A. Wald, "Sequential tests of statistical hypotheses", Annals of Mathematical Statistics
  16(2):117-186, 1945. <https://doi.org/10.1214/aoms/1177731118> [A]
- B2 A. Wald, J. Wolfowitz, "Optimum character of the sequential probability ratio test", Annals
  of Mathematical Statistics 19(3):326-339, 1948. <https://doi.org/10.1214/aoms/1177730197> [A]
- B3 H. L. S. Younes, R. G. Simmons, "Probabilistic verification of discrete event systems
  using acceptance sampling", CAV 2002. <https://doi.org/10.1007/3-540-45657-0_17> [A]; the
  2006 journal version's DOI UNVERIFIED
- B4 A. Legay, B. Delahaye, S. Bensalem, "Statistical model checking: an overview", RV 2010.
  <https://arxiv.org/abs/1005.1327> [A]
- B5 G. Shafer, A. Shen, N. Vereshchagin, V. Vovk, "Test martingales, Bayes factors and
  p-values", Statistical Science 26(1):84-101, 2011. <https://arxiv.org/abs/0912.4269> [A]
- B6 P. Grünwald, R. de Heide, W. Koolen, "Safe testing", JRSS-B 86(5):1091-1128, 2024.
  <https://arxiv.org/abs/1906.07801> [A]
- B7 A. Ramdas, P. Grünwald, V. Vovk, G. Shafer, "Game-theoretic statistics and safe
  anytime-valid inference", Statistical Science 38(4):576-601, 2023.
  <https://arxiv.org/abs/2210.01948> [A]
- B8 S. R. Howard, A. Ramdas, J. McAuliffe, J. Sekhon, "Time-uniform, nonparametric,
  nonasymptotic confidence sequences", Annals of Statistics 49(2):1055-1080, 2021.
  <https://arxiv.org/abs/1810.08240> [A]
- B9 S. R. Howard, A. Ramdas, J. McAuliffe, J. Sekhon, "Time-uniform Chernoff bounds via
  nonnegative supermartingales", Probability Surveys 17:257-317, 2020.
  <https://arxiv.org/abs/1808.03204> [A]
- B10 I. Waudby-Smith, A. Ramdas, "Estimating means of bounded random variables by betting",
  JRSS-B 86(1):1-27, 2024. <https://arxiv.org/abs/2010.09686> [A]
- B11 "Anytime validity is free: inducing sequential tests", <https://arxiv.org/abs/2501.03982>
  [S]; authors UNVERIFIED, not read
- B12 R. Wang, A. Ramdas, "False discovery rate control with e-values", JRSS-B 84(3):822-852,
  2022. <https://arxiv.org/abs/2009.02824> [A]
- B13 A. Locatelli, M. Gutzeit, A. Carpentier, "An optimal algorithm for the thresholding bandit
  problem", ICML 2016. <https://proceedings.mlr.press/v48/locatelli16.html> [A]
- B14 E. Kaufmann, O. Cappé, A. Garivier, "On the complexity of best-arm identification in
  multi-armed bandit models", JMLR 17, 2016. <https://www.jmlr.org/papers/v17/kaufman16a.html>
  [A]
- B15 A. Garivier, E. Kaufmann, "Optimal best arm identification with fixed confidence", COLT
  2016. <https://proceedings.mlr.press/v49/garivier16a.html> [A]
- B16 K. Jamieson, M. Malloy, R. Nowak, S. Bubeck, "lil' UCB", COLT 2014.
  <https://proceedings.mlr.press/v35/jamieson14.html> [A]
- B17 C.-H. Chen, J. Lin, E. Yücesan, S. E. Chick, "Simulation budget allocation for further
  enhancing the efficiency of ordinal optimization", Discrete Event Dynamic Systems
  10(3):251-270, 2000. <https://doi.org/10.1023/A:1008349927281> [A]
- B18 R. Szechtman, E. Yücesan, "A new perspective on feasibility determination", Winter
  Simulation Conference 2008. <https://faculty.nps.edu/rszechtm/feasdetection12.pdf> [A]
- B19 J. Neyman, "On the two different aspects of the representative method", JRSS
  97(4):558-625, 1934. <https://doi.org/10.2307/2342192> [S]
- B20 X. Zhao, R. Aghazadeh-Chakherlou, C.-H. Cheng, P. Popov, L. Strigini, "On the need for a
  statistical foundation in scenario-based testing of autonomous vehicles", ITSC 2025.
  <https://arxiv.org/abs/2505.02274> [A]
- B21 B. Barbot, B. Bérard, Y. Duplouy, S. Haddad, "Statistical model-checking for autonomous
  vehicle safety validation", <https://hal.archives-ouvertes.fr/hal-01491064> [A]; venue
  UNVERIFIED
- B22 J. Quilbeuf et al., "Statistical model checking applied on perception and
  decision-making systems for autonomous driving", PPNIV 2018.
  <https://project.inria.fr/ppniv18/files/2018/10/paper16.pdf> [F]
- B23 S. M. Katz, A. L. Corso, E. Yel, M. J. Kochenderfer, "Efficient determination of safety
  requirements for perception systems", <https://arxiv.org/abs/2307.01371> [A]; venue
  UNVERIFIED

**Area C**

- C1 ISO 34503:2023, Test scenarios for automated driving systems: specification for operational
  design domain. <https://www.iso.org/standard/78952.html> [A]
- C2 BSI PAS 1883:2020, ODD taxonomy for an automated driving system.
  <https://www.bsigroup.com/en-GB/CAV/pas-1883> [A]
- C3 ASAM OpenODD concept paper.
  <https://www.asam.net/fileadmin/Standards/OpenODD/ASAM_OpenODD__Concept_Paper_2.html> [F];
  standard <https://www.asam.net/standards/detail/openodd/> [A]
- C4 T. Menzel, G. Bagschik, M. Maurer, "Scenarios for development, test and validation of
  automated vehicles", IEEE IV 2018. <https://arxiv.org/abs/1801.08598> [F]
- C5 M. Scholtes et al., "6-layer model for a structured description and categorization of
  urban traffic and environment", IEEE Access 9:59131-59147, 2021.
  <https://arxiv.org/abs/2012.06319> [A]
- C6 ISO 21448:2022, Safety of the intended functionality.
  <https://www.iso.org/standard/77490.html> [A]
- C7 L. Putze, L. Westhofen, T. Koopmann, E. Böde, C. Neurohr, "On quantification for SOTIF
  validation of automated driving systems", <https://arxiv.org/abs/2304.10170> [A]
- C8 E. de Gelder, M. Buermann, O. Op den Camp, "Coverage metrics for a scenario database for
  the scenario-based assessment of automated driving systems", IEEE IAVVC 2024.
  <https://arxiv.org/abs/2409.01139> [A]
- C9 D. R. Kuhn, D. R. Wallace, A. M. Gallo, "Software fault interactions and implications for
  software testing", IEEE TSE 30(6):418-421, 2004. <https://doi.org/10.1109/TSE.2004.24> [S]
- C10 D. R. Kuhn, R. N. Kacker, Y. Lei, "Practical combinatorial testing", NIST SP 800-142, 2010.
  <https://nvlpubs.nist.gov/nistpubs/legacy/sp/nistspecialpublication800-142.pdf> [F]
- C11 C.-H. Cheng, C.-H. Huang, H. Yasuoka, "Quantitative projection coverage for testing
  ML-enabled autonomous systems", ATVA 2018. <https://arxiv.org/abs/1805.04333> [F]
- C12 R. Alexander, H. Hawkins, A. J. Rae, "Situation coverage: a coverage criterion for testing
  autonomous robots", University of York YCS-2015-496, 2015.
  <https://eprints.whiterose.ac.uk/88736/> [F]
- C13 Z. Hu, S. Guo, Z. Zhong, K. Li, "Coverage-based scene fuzzing for virtual autonomous
  driving testing", <https://arxiv.org/abs/2106.00873> [A]
- C14 R. Majumdar et al., "Paracosm", <https://arxiv.org/abs/1902.01084> [S]
- C15 K. Pei, Y. Cao, J. Yang, S. Jana, "DeepXplore", SOSP 2017.
  <https://arxiv.org/abs/1705.06640> [S]
- C16 F. Harel-Canada, L. Wang, M. A. Gulzar, Q. Gu, M. Kim, "Is neuron coverage a meaningful
  measure for testing deep neural networks?", ESEC/FSE 2020.
  <https://doi.org/10.1145/3368089.3409754> [S]
- C17 Z. Li, X. Ma, C. Xu, C. Cao, "Structural coverage criteria for neural networks could be
  misleading", ICSE 2019 NIER [S]
- C18 H. Hawkins, R. Alexander, "Situation coverage testing for a simulated autonomous car: an
  initial case study", <https://arxiv.org/abs/1911.06501> [F]
- C19 Z. Tahir, R. Alexander, "Intersection focused situation coverage-based verification and
  validation framework for autonomous vehicles implemented in CARLA", MESAS 2021.
  <https://arxiv.org/abs/2112.14706> [F]
- C20 F. Klück, Y. Li, J. Tao, F. Wotawa, "An empirical comparison of combinatorial testing and
  search-based testing in the context of automated and autonomous driving systems", IST
  160:107225, 2023.
  <https://www.sciencedirect.com/science/article/pii/S0950584923000794> [S]
- C21 C. E. Tuncali, G. Fainekos, H. Ito, J. Kapinski, "Simulation-based adversarial test
  generation for autonomous vehicles with machine learning components", IEEE IV 2018.
  <https://doi.org/10.1109/IVS.2018.8500421> [S]

**Area D**

- D1 D. J. Fremont et al., "Scenic: a language for scenario specification and scene
  generation", PLDI 2019. <https://arxiv.org/abs/1809.09310> [A]
- D2 D. J. Fremont et al., "Scenic: a language for scenario specification and data generation",
  Machine Learning 112:3805-3849. <https://arxiv.org/abs/2010.06580> [A]
- D3 E. Vin et al., "3D environment modeling for falsification and beyond with Scenic 3.0", CAV
  2023. <https://arxiv.org/abs/2307.03325> [A]
- D4 T. Dreossi et al., "VerifAI: a toolkit for the formal design and analysis of artificial
  intelligence-based systems", CAV 2019. <https://arxiv.org/abs/1902.04245> [A]
- D5 D. J. Fremont et al., "Formal scenario-based testing of autonomous vehicles: from
  simulation to the real world", ITSC 2020. <https://arxiv.org/abs/2003.07739> [F]
- D6 K. Viswanadha, E. Kim, F. Indaheng, D. J. Fremont, S. A. Seshia, "Parallel and
  multi-objective falsification with Scenic and VerifAI", RV 2021.
  <https://arxiv.org/abs/2107.04164> [F]
- D7 G. E. Fainekos, G. J. Pappas, "Robustness of temporal logic specifications for
  continuous-time signals", Theoretical Computer Science 410, 2009.
  <https://doi.org/10.1016/j.tcs.2009.06.021> [S]
- D8 Y. Annapureddy, C. Liu, G. Fainekos, S. Sankaranarayanan, "S-TaLiRo: a tool for temporal
  logic falsification for hybrid systems", TACAS 2011.
  <https://doi.org/10.1007/978-3-642-19835-9_21> [S]
- D9 A. Donzé, "Breach, a toolbox for verification and parameter synthesis of hybrid systems",
  CAV 2010. <https://doi.org/10.1007/978-3-642-14295-6_17> [S]
- D10 G. Ernst et al., "ARCH-COMP 2021 category report: falsification with validation of
  results", EPiC 80. <https://easychair.org/publications/paper/F4kf> [A]
- D11 T. Khandait et al., "ARCH-COMP 2024 category report: falsification", EPiC 103.
  <https://easychair.org/publications/paper/fKVR> [F]
- D12 R. Lee, M. J. Kochenderfer, O. J. Mengshoel, G. P. Brat, M. P. Owen, "Adaptive stress
  testing of airborne collision avoidance systems", DASC 2015.
  <https://ntrs.nasa.gov/citations/20160005033> [A]
- D13 R. Lee et al., "Adaptive stress testing: finding likely failure events with reinforcement
  learning", JAIR 69:1165-1201, 2020. <https://arxiv.org/abs/1811.02188> [F]
- D14 M. Koren, S. Alsaif, R. Lee, M. J. Kochenderfer, "Adaptive stress testing for autonomous
  vehicles", IEEE IV 2018. <https://arxiv.org/abs/1902.01909> [F]
- D15 A. Corso, P. Du, K. Driggs-Campbell, M. J. Kochenderfer, "Adaptive stress testing with
  reward augmentation for autonomous vehicle validation", ITSC 2019.
  <https://arxiv.org/abs/1908.01046> [A]
- D16 M. R. Schlichting, N. V. Boord, A. L. Corso, M. J. Kochenderfer, "SAVME: efficient safety
  validation for autonomous systems using meta-learning", ITSC 2023.
  <https://arxiv.org/abs/2309.12474> [A]
- D17 J.-B. Mouret, J. Clune, "Illuminating search spaces by mapping elites", 2015.
  <https://arxiv.org/abs/1504.04909> [A]
- D18 T. Zohdinasab, V. Riccio, A. Gambi, P. Tonella, "DeepHyperion", ISSTA 2021.
  <https://arxiv.org/abs/2107.06997> [F]
- D19 V. Riccio, P. Tonella, "Model-based exploration of the frontier of behaviours for deep
  learning system testing", ESEC/FSE 2020. <https://arxiv.org/abs/2007.02787> [A]
- D20 A. Corso, R. J. Moss, M. Koren, R. Lee, M. J. Kochenderfer, "A survey of algorithms for
  black-box safety validation of cyber-physical systems", JAIR 72:377-428, 2021.
  <https://arxiv.org/abs/2005.02979> [A]
- D21 M. Fontaine, S. Nikolaidis, "A quality diversity approach to automatically generating
  human-robot interaction scenarios in shared autonomy", RSS 2021.
  <https://arxiv.org/abs/2012.04283> [A]
- D22 D. Humeniuk, F. Khomh, G. Antoniol, "AmbieGen", Science of Computer Programming 230, 2023.
  <https://arxiv.org/abs/2301.01234> [A]
- D23 S. Panichella, A. Gambi, F. Zampetti, V. Riccio, "SBST tool competition 2021", SBST 2021.
  <https://doi.org/10.1109/SBST52555.2021.00011> [S]
- D24 M. Biagiola, S. Klikovits, J. Peltomäki, V. Riccio, "SBFT tool competition 2023:
  cyber-physical systems track", SBFT 2023. <https://doi.org/10.1109/SBFT59156.2023.00010> [F]
- D25 Z. Shahrooei, M. J. Kochenderfer, A. Baheri, "Falsification of learning-based controllers
  through multi-fidelity Bayesian optimization", ECC 2023. <https://arxiv.org/abs/2212.14118>
  [A]
- D26 Z. Shahrooei, M. J. Kochenderfer, A. Baheri, "Optimizing falsification for learning-based
  control systems: a multi-fidelity Bayesian approach", <https://arxiv.org/abs/2409.08097> [A]
- D27 M. Koren, A. Nassar, M. J. Kochenderfer, "Finding failures in high-fidelity simulation
  using adaptive stress testing and the backward algorithm", IROS 2021.
  <https://arxiv.org/abs/2107.12940> [F]
- D28 C. Menghi, S. Nejati, L. Briand, Y. I. Parache, "Approximation-refinement testing of
  compute-intensive cyber-physical models" (ARIsTEO), ICSE 2020.
  <https://arxiv.org/abs/1910.02837> [A]

**Area E**

- E1 A. Donzé, O. Maler, "Robust satisfaction of temporal logic over real-valued signals",
  FORMATS 2010. <https://doi.org/10.1007/978-3-642-15297-9_9> [A]
- E2 D. Aksaray, A. Jones, Z. Kong, M. Schwager, C. Belta, "Q-learning for robust satisfaction
  of signal temporal logic specifications", CDC 2016. <https://arxiv.org/abs/1609.07409> [A]
- E3 X. Li, C.-I. Vasile, C. Belta, "Reinforcement learning with temporal logic rewards", IROS
  2017. <https://arxiv.org/abs/1612.03471> [A]
- E4 A. Balakrishnan, J. V. Deshmukh, "Structured reward shaping using signal temporal logic
  specifications", IROS 2019. <https://doi.org/10.1109/IROS40897.2019.8968254> [A]
- E5 Y. V. Pant, H. Abbas, R. Mangharam, "Smooth operator: control using the smooth robustness
  of temporal logic", CCTA 2017. <https://doi.org/10.1109/CCTA.2017.8062628> [A]
- E6 L. Westhofen et al., "Criticality metrics for automated driving: a review and suitability
  analysis of the state of the art", Archives of Computational Methods in Engineering.
  <https://doi.org/10.1007/s11831-022-09788-7> [A]
- E7 Mahmud, Ferreira, Hoque, Tavassoli, "Application of proximal surrogate
  indicators for safety evaluation", IATSS Research 41(4):153-163, 2017.
  <https://doi.org/10.1016/j.iatssr.2017.02.001> [A]
- E8 S. Shalev-Shwartz, S. Shammah, A. Shashua, "On a formal model of safe and scalable
  self-driving cars", 2017. <https://arxiv.org/abs/1708.06374> [A]
- E9 IEEE Std 2846-2022, Assumptions in safety-related models for automated driving systems.
  <https://standards.ieee.org/ieee/2846/10831/> [A]
- E10 M. Hekmatnejad et al., "Encoding and monitoring responsibility sensitive safety rules for
  automated vehicles in signal temporal logic", MEMOCODE 2019.
  <https://par.nsf.gov/biblio/10207144> [A]
- E11 L. Pinto, J. Davidson, R. Sukthankar, A. Gupta, "Robust adversarial reinforcement
  learning", ICML 2017. <https://arxiv.org/abs/1703.02702> [A]
- E12 M. Dennis et al., "Emergent complexity and zero-shot transfer via unsupervised environment
  design" (PAIRED), NeurIPS 2020. <https://arxiv.org/abs/2012.02096> [A]
- E13 M. Jiang, E. Grefenstette, T. Rocktäschel, "Prioritized level replay", ICML 2021.
  <https://arxiv.org/abs/2010.03934> [A]
- E14 J. Parker-Holder et al., "Evolving curricula with regret-based environment design"
  (ACCEL), ICML 2022. <https://arxiv.org/abs/2203.01302> [A]
- E15 A. Wachi, "Failure-scenario maker for rule-based agent using multi-agent adversarial
  reinforcement learning and its application to autonomous driving", IJCAI 2019.
  <https://arxiv.org/abs/1903.10654> [A]
- E16 W. Ding, B. Chen, M. Xu, D. Zhao, "Learning to collide: an adaptive safety-critical
  scenarios generating method", IROS 2020. <https://arxiv.org/abs/2003.01197> [A]
- E17 Wang et al., "AdvSim: generating safety-critical scenarios for self-driving vehicles",
  CVPR 2021. <https://arxiv.org/abs/2101.06549> [A]
- E18 N. Hanselmann, K. Renz, K. Chitta, A. Bhattacharyya, A. Geiger, "KING: generating
  safety-critical driving scenarios for robust imitation via kinematics gradients", ECCV 2022.
  <https://arxiv.org/abs/2204.13683> [A]
- E19 Ding et al., "A survey on safety-critical driving scenario generation: a
  methodological perspective", <https://arxiv.org/abs/2202.02215> [A]; journal venue
  UNVERIFIED
- E20 J. Philion, A. Kar, S. Fidler, "Learning to evaluate perception models using
  planner-centric metrics", CVPR 2020. <https://arxiv.org/abs/2004.08745> [A]
- E21 B. Ivanovic, M. Pavone, "Injecting planning-awareness into prediction and detection
  evaluation", IEEE IV 2022. <https://arxiv.org/abs/2110.03270> [A]
- E22 Topan et al., "Interaction-dynamics-aware perception zones for obstacle detection
  safety evaluation", IEEE IV 2022. <https://arxiv.org/abs/2206.12471> [A]
- E23 Antonante et al., "Task-aware risk estimation of perception failures for autonomous
  vehicles", RSS 2023. <https://arxiv.org/abs/2305.01870> [A]
- E24 Z. Wan, Y. Huai, Y. Chen, J. Garcia, Q. A. Chen, "Towards automated driving violation cause
  analysis in scenario-based testing for autonomous driving systems",
  <https://arxiv.org/abs/2401.10443> [A]
- E25 Wang et al., "Interventional root cause analysis of failures in multi-sensor fusion
  perception systems", NDSS 2025. <https://doi.org/10.14722/ndss.2025.240036> [F]
- E26 Sun et al., "ACAV: a framework for automatic causality analysis in autonomous vehicle
  accident recordings", ICSE 2024. <https://arxiv.org/abs/2401.07063> [A]
- E27 Feng et al., "ROCAS: root cause analysis of autonomous driving accidents via
  cyber-physical co-mutation", ASE 2024. <https://arxiv.org/abs/2409.07774> [A]
- E28 CARLA Leaderboard 2.1, evaluation and metrics.
  <https://leaderboard.carla.org/evaluation_v2_1/> [F]
- E29 H. Caesar et al., "nuPlan: a closed-loop ML-based planning benchmark for autonomous
  vehicles", <https://arxiv.org/abs/2106.11810> [A]; metrics
  <https://nuplan-devkit.readthedocs.io/en/latest/metrics_description.html> [F]
