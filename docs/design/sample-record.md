# The sample record (specification, version 1)

A sample record says what one drawn scenario is. It holds enough to run the sample again on any
executor that accepts it, and, across many records, enough to audit a rate computed from them.
It is the record of [ml-training-interface.md](ml-training-interface.md)'s C2 and of CS1 in
[scenario-description.md](scenario-description.md). scensim's sampler (`scensim_sampler`,
`scensim-sample draw`) writes it; another tool may write or read it from this page alone.

- **The schema** (JSON Schema, draft 2020-12) is
  [sample-record-1.json](../../src/scensim_sampler/scensim_sampler/schema/sample-record-1.json). Validating against
  it with the `jsonschema` package needs jsonschema 4 or later, for draft 2020-12; Ubuntu
  22.04's `python3-jsonschema` is 3.2, so the schema's own tests skip there, saying so. The
  checker does not need it.
- **The checker** is `scensim-sample check` (`scensim_sampler.check`). It applies the schema's
  rules and the ones a schema cannot state (section 3), and names every problem.

## 1. The record

One record is a JSON object. A file holds one per line (`.jsonl`), or YAML documents.

```yaml
record: 1
id: 3f0c...                       # section 2
scenario: {path: walker_dartout.xosc, sha256: 13bc...}
distribution: {path: walker_dartout_dist.xosc, sha256: 6a1e...}   # or null
category: R2.walker_crossing.dart_out
cell: {illumination: day, surface: dry, occluder: van}
values: {ego_speed: 9.1, van_offset: 1.6, walker_type: child, walk_speed: 1.9,
         ttc_entry: 1.8, behaviour: run, trigger_distance: 16.38}
derived: [trigger_distance]
seeds: {scenario: 1610840759, world: 2840832722,
        pilots: {ego: 3667288858, van: 1759773357, walker: 3492716762}}
base: {id: models/walker_dartout.yaml, sha256: f6ea...}            # or null
proposal: {id: near_ttc_short, sha256: 8ea6...}                    # or null
weight: 0.037
log_weight: -3.297
normaliser: null                  # 1 only when the weights are exact (section 5)
search: null
world: {name: town_street, hash: "stage:sha256:..."}               # optional until bound
car: {name: tesla_model3, spec_hash: 9c1d...}                      # optional until bound
sampler: {name: scensim_sampler, version: 0.1.0, plugins: [importance], run_seed: 41,
          index: 12, env: {python: 3.10.12, numpy: 1.21.5, platform: Linux-x86_64}}
```

| Field | Type | Meaning |
|---|---|---|
| `record` | `1` | the format's version |
| `id` | 64 hex | the record's identity (section 2) |
| `scenario` | `{path, sha256}` | the scenario file the values are for. `sha256` is over the file's bytes; `path` is where it was, for a reader, and is not part of the identity |
| `distribution` | `{path, sha256}` or null | the ParameterValueDistribution file it was drawn from; null when there was none (a scenario with a model file) |
| `category` | string | `R<family>.<category>.<subtype>`, from the scenario's `FileHeader` property `scensim.category`. The family is R1 to R8 of [survey-vehicle-risk-taxonomy.md](survey-vehicle-risk-taxonomy.md), or `X`, which is **not a risk family**: acceptance routes and fixtures (e.g. `X.acceptance.ego_alone`), left out of every coverage table and named apart; category and subtype are lowercase words (`[a-z0-9_]`) |
| `cell` | `{attribute: value}` | the condition cell. Its keys are exactly the scenario's `scensim.cell_attributes`; each value is drawn, mapped by the model's `cell`, or fixed by the scenario's `scensim.cell.<attribute>` |
| `values` | `{parameter: value}` | the concrete values, each a parameter the scenario declares, in its declared type (double: number; integer types: integer; boolean: true or false; string and dateTime: string). A parameter not listed keeps the scenario's default |
| `derived` | list of names | the values computed from others rather than drawn (CS1's trigger distance, `ego_speed × ttc_entry`) |
| `latent` | `{name: value}`, optional | the model's latent variables (`latent: true`, [scenario-description.md](scenario-description.md) section 2a, gap 2): drawn and recorded, read by derived values and constraints, never scenario parameters, so never passed to the scenario. A name may not also be in `values` or be a parameter the scenario declares. Absent when the model has none |
| `anchors` | `{anchor: {attribute: number}}`, optional | the world's anchor attributes the derived values read (`anchor.<name>.<attribute>`, [scenario-description.md](scenario-description.md) section 2a, gap 7), as `testbench.yaml`'s `world.anchors` declared them, so a replay recomputes the same cell; present only when a derived value reads one |
| `anchor_source` | `[{map, map_sha256, file_sha256[, dataset, commit]}]`, optional | each map's resolved anchors file the derived values read (`anchors.resolved.json`, roadmap 092 K9a): which geometry, by digest, and (092 K9d) the dataset and commit the project's lock fetched it from when the lock holds that file, so a replay can tell it read the same. A resolved lane's `heading(s)` is a function of the file, not a value of its own, so a sample that reads it lists the file here and no value under `anchors` |
| `seeds` | `{scenario, world, pilots: {entity: seed}}` | integers in [0, 2^32). The scenario's seed is for the scenario engine; the world's for the world server (spawn jitter, weather noise); each pilot's for that entity's pilot or behaviour model |
| `base` | `{id, sha256}` or null | the fitted model the sample's realism rests on (its file's header names dataset, version and licence). Null: the distribution file's standard distributions, or a deterministic set, are the base |
| `proposal` | `{id, sha256}` or null | the distribution it was drawn from instead of the base (purpose A, a rate) |
| `weight` | number ≥ 0 | base density / proposal density at `values`; 1 without a proposal |
| `log_weight` | number | its natural logarithm, which does not underflow; 0 without a proposal |
| `normaliser` | `1` or null, optional | 1 when the sampler drew from a closed-form proposal on the base's support, so `weight` is the exact density ratio and the plain estimate applies (section 5); null elsewhere. Absent (a record drawn before it): null. Version 1 refuses 1 without a proposal and on a search's record. It is part of the identity (section 2), so the same files and seed drawn after 2026-12-01 give other ids than before: compare such records by `values` and `seeds`, not by `id` |
| `cell_mass` | number in (0, 1] or null, optional | the base's exact probability of the record's cell, written by the sampler on a draw with `normaliser` 1 when it has a closed form (section 5); null elsewhere, absent on other draws. Not part of the identity (section 2): it follows from the base and the scenario's cell bindings, which the id covers |
| `search` | `{id, generation, stage, normaliser}`, and `explore: {id, cell}` when an explore drew it, or null | the search that drew it (purpose B, section 10): its id, the generation, the stage (`cross_entropy`, or `fresh` for the draws the rate is estimated from), and `normaliser`, Z_q / Z_b, the constraints' acceptance under the proposal over that under the base (1 without constraints), so `weight` times it is the exact density ratio. Null from a plain draw |
| `world` | `{name, hash}` | the world it ran in. Written by the executor that binds it (the field is optional in a drawn record, required by `check --bound`) |
| `car` | `{name, spec_hash}` | the car spec it ran with, by `sim_vehicle_spec`'s `spec_hash`; bound as `world` is |
| `sampler` | `{name, version, plugins, run_seed, index, env}` | what drew it: the plug-ins in order, the run's seed, the sample's index in the run, and `env` `{python, numpy, platform[, blas]}`, the host's versions, to trace a record that does not redraw the same (numpy's streams may change between versions; libm may differ in the last bit); `blas` (issue 168, absent from older records) is the BLAS fingerprint: the library, OpenBLAS's kernel and threads, numpy and the CPU with its vector flags, which decide the last bit of a BLAS-backed sum |

## 2. Identity

`id` is the SHA-256 (lowercase hex) of the record's canonical form, taken without `id`, without
`scenario.path` and `distribution.path`, and without `sampler.env`. Where a file was is not what
it was (its `sha256` is), and the host that drew a sample is not what was drawn. Nothing else is
left out: a parameter named `path` is a value like any other. The canonical form is JSON with keys sorted, no spaces (`,` and `:` as separators), ASCII
only, and no NaN or infinity. In Python:

```python
json.dumps(body, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False)
```

Two identical draws therefore share an id, and binding `world` and `car` makes a new one. A
record that was edited after it was drawn no longer matches its id, and the checker says so.

## 3. Rules a schema cannot state

The checker enforces these as well as the schema:

- `id` is the hash of section 2.
- `weight` = exp(`log_weight`) (relative 1e-9). A weight that has underflowed to 0 with a
  very negative `log_weight` is valid.
- Without a proposal, `weight` is 1 and `log_weight` is 0. With one, `base` is not null.
- Every name in `derived` is in `values`.

With `--scenario` (the scenario file), it also checks:

- `scenario.sha256` is the file's hash, and `category` is its `scensim.category`.
- The `cell` keys are its `scensim.cell_attributes`.
- Every `values` key is a declared parameter, in its declared type.
- Every `seeds.pilots` key is one of its entities.

## 4. Seeds

A run has one seed, S. Sample i takes numpy's `SeedSequence(S, spawn_key=(i,))` and spawns four
streams from it: the draw, the scenario's seed, the world's seed and the pilots' seeds (one
value per entity, in the scenario's order). A sample therefore does not depend on how many
others were drawn, and `sampler.run_seed` with `sampler.index` redraws it. Another sampler need
not use this scheme: a record's seeds are what an executor uses, however they were made. A
deterministic file's run seed defaults to 0.

scensim_sampler gives the same records, bit for bit, under numpy 1.x and 2.x. The test suite
checks a digest of 50 draws in both Pythons the workspace has.

## 5. Weights and rates

A proposal's weights are density ratios that are not normalised. A rate is estimated
**self-normalised**:

  p̂ = Σ w_i f_i / Σ w_i

where f_i is 1 for a failure and 0 otherwise, per cell. Three reasons:

- **Constraints.** They truncate both the base and the proposal, and their normalising constants
  are not computed. Under self-normalisation, the constant ratio between them cancels.
- **Rejected draws.** They are not recorded, and they cancel the same way.
- **Log weights.** Sum them in log space (log-sum-exp); a product of small densities underflows.

A draw where the base's density is 0 (outside its range, say) is rejected, not recorded with
weight 0. That truncates the proposal to the base's support, which is a constant factor and
cancels as above. **Do not use the weights unnormalised** unless the record says they are
exact. A plain mean of w_i f_i, for a rare-event probability say, is biased by these constants.

### The plain estimate, when the weights are exact (roadmap 092 K7)

When the record carries `normaliser` (section 8), its weights are the exact density ratio of
two normalised densities, and the rate is the plain mean:

  p̂ = Σ w_i f_i / n,   with the interval p̂ ± 1.96 s / sqrt(n), s the sample deviation of w_i f_i

clipped to [0, 1]. For a cell, the sum runs over the cell's runs and n is the batch's draws from
the proposal across all its cells (a batch is one scenario's, so one category's: two categories
drawn from the same proposal file are two batches), the terms outside the cell counting 0:
p̂(c) = (1 / n) Σ_i w_i f_i 1[cell_i = c] estimates P(failure and c). Dividing by the cell's own
draws would estimate P(failure and c) / q(c), q(c) the proposal's mass of the cell: the joint only
for a one-cell batch, and neither the joint nor the conditional when the proposal moves a cell
variable (issue 232; K7 did so from b023399f until its fix). The cells' estimates sum to the
batch's. The interval is clipped to [0, 1]: for a rare event its lower end can fall below 0, and
`interval_method` then names the clipped bound.

It has none of the self-normalised estimate's skew (it does not divide by the sample's own
Σ w), and covered its nominal 95 % within 0.94 to 0.95 on section 8's three heaviest rows. The
rules:

- **The sampler writes `normaliser`, never the study.** It is 1 only when the sampler itself drew
  from a closed-form proposal whose support is the base's: no constraint, no rejected draw, no
  truncation, and no variable whose base is a lookup (an anchor-bound `street`, or a derived
  value whose inputs include a lookup: a knob or an anchor). A derived value that is a pure
  function of drawn values does not enter the density and does not disqualify. Anywhere else it
  is null, and the rate is self-normalised as above. The sampler decides from the files, before
  drawing, and conservatively (`scensim_sampler.plain`); `scensim-sample draw` names the first
  rule that failed and its variable:
  - the proposal's importance plugin alone; no constraint in the base; no `scensim.anchor`
    binding and no knob profile in the scenario;
  - each variable the proposal replaces is a plain variable (not `given`, not a mixture group)
    with constant parameters, of the same family as the base's: continuous on continuous
    (normal, lognormal, uniform, histogram; a histogram is a density, uniform within its bins),
    the proposal's own support (its `range` as written) equal to the base's, decided up front;
    a discrete proposal (Poisson, categorical) on exactly the base's values. Not wider: a draw
    the base gives 0 is rejected, a truncation not computed. Not narrower: base mass the
    proposal never reaches drops out of Σ w f / n unseen (243's review: uniform [2, 5] on
    N(0, 1) gave 0.0225 for a true 0.0668). Under a defensive mixture the base's own share
    covers the base, so there the proposal's support need only be inside the base's. A base histogram
    with a gap between its bins gives null: that its proposal avoids the gap is not checked. A
    constant qualifies only as the same constant on both sides (w = 1); a constant proposal on
    a continuous base is refused, as any proposal that changes a variable's kind is, not null;
  - a batch that rejects a draw anyway is null as a whole (the backstop).
- **A search's records** keep `normaliser` null in version 1, conservatively: their own
  `search.normaliser` applies, and the one-proposal rule below already keeps a search's stages
  apart. The defensive mixture is the search's proposal when the plain path is wanted later.
- **n counts every draw.** A run with an error (or set apart: an NPC pilot's seed not applied,
  section 8) has no f, and leaving it out biases p̂ when errors depend on the outcome or the weight.
  n is every draw, and a run without an outcome is filled in at its own cell's failure share, r = Σ
  w f / Σ w over the cell's judged runs (its cell is known, so the error is not spread over the
  other cells; 139's review in issue 232): p̂ = (Σ_judged w f + Σ_errors w r) / n. Beside it, the
  bracket over the same n (errors as passes, errors as failures), which p̂ lies within by
  construction; with no such run in the cell, p̂ is Σ w f / n and needs no bracket; with no judged
  run, only the bracket is given. The interval puts those runs at w r and treats r as known, so it
  understates the spread somewhat when they carry a large share of the cell's weight; the bracket is
  the honest bound there. The bracket's width says how much the errors could matter. A sampled
  record the report is given no outcome for (never run, or its result lost) is not in its rows, so
  not in n; an errored run is (it has an outcome, error: true). A lost run can bias p̂ as an error
  can, and the report cannot see it, so a study checks its run count against the batch's size.
- **One proposal.** The plain path needs every run of a cell drawn from one proposal (one
  proposal hash), each with `normaliser` 1. Two proposals, each normalised, still need their own
  combination (a balance heuristic); pooled, the cell is mixed and gets no rate, as now.
- **The estimand.** Over a cell's runs, with n the batch's draws, p̂ estimates P(failure and the
  cell) under the base, and the report says so (`estimand`). The conditional, P(failure | cell) = p̂ / P(cell), needs
  P(cell) exact under the base: a cell defined by base variables whose mass has a closed form.
  The sampler records that mass as `cell_mass` (below), and the report then prints the
  conditional beside the joint (`conditional`: the joint, its interval and its bracket over the
  exact mass, clipped at 1 and named), labelled P(failure | cell); where a cell's records lack an
  exact mass it says so instead (`conditional_note`), and records of one cell with different
  masses are refused, naming the cell. A proposal drawn within the cell against the base
  conditioned on it needs that conditional base's own normaliser recorded.
- **The exact P(cell), `cell_mass`** (`scensim_sampler.cellmass`; 139's review, 2026-12-02). On a
  draw with `normaliser` 1 the sampler writes the base's probability of the record's cell, or
  null naming the first rule that failed and the attribute. A cell attribute's value comes,
  through the scenario's bindings, from a fixed value (mass 1), a drawn parameter (a
  categorical, Poisson or constant variable; one factor per variable however many attributes
  read it), or a derived value: one of no drawn variable (the same in every draw: mass 1, or
  none), one over categorical variables only, or an interval chain on one continuous variable (`"a" if x < t1 else ("b" if x < t2 else
  "c")`, `<` or `<=`, numeric thresholds increasing, string labels), whose mass is its CDF
  (normal, lognormal, uniform, histogram) within the variable's own range, the thresholds clipped
  to it. The attributes' joint is summed over every combination of the categorical variables
  they depend on (a given's parent, a parameter expression's names, a derived value's), so two
  attributes sharing an ancestor are not multiplied as if independent; more than 10^5
  combinations is null. Null also for a constraint in the base, an anchor binding, a derived
  value reading a lookup, a mixture group, a parameter reading a continuous variable, any other
  expression form, two attributes on one continuous variable, and a cell the base gives no mass.
  Values compare as numbers when both read as numbers (a drawn 1.0 and a cell "1").
  It is not part of the record's identity: it follows from what the id already covers.
- **Every row says what it estimates** (`estimand`). The plain row: P(failure and cell), with its
  `conditional` where the mass is exact. The unweighted row (k / n over draws from the base) and
  the self-normalised row (Σ_c w f / Σ_c w): P(failure | cell) under the base, the base as its
  constraints leave it. The label names the estimand, not unbiasedness: the self-normalised
  ratio is consistent but biased at small n (section 8). A refused row, a cell with no judged
  run, and a search's fresh stage (section 9) carry none.
- **Small n.** Below 100 judged runs the plain normal interval can under-cover (0.91 to 0.94 at
  n = 50, section 8); the cell says so (`small_n`).
- **No failures.** p̂ is 0 and so is s; the interval falls back to the Wilson bound on Kish's
  effective count of the cell's weights, (Σ w)² / Σ w², conservative, as the self-normalised
  path does. `interval_method` names it.
- **A defensive mixture** α·base + (1 − α)·q keeps the weights below 1/α and exactly normalised.
  It repairs the self-normalised interval too (section 8), and it is the proposal a search
  should use when the plain path is wanted.

## 6. The model file and the proposal file

These are the formats of `scensim.sampler:joint` (a fitted base) and `scensim.sampler:importance`
(a proposal). The annotated example is
[walker_dartout.yaml](../../src/scensim_sampler/examples/walker_dartout/models/walker_dartout.yaml).
Its numbers are invented for illustration, not fitted from data.

```yaml
model: 1
header: {name: ..., dataset: ..., version: ..., licence: ...}   # all four required
knobs: {speed_limit: 13.9}            # world knobs' defaults
variables:                            # drawn in order; later ones may read earlier ones
  - {name: walker_type, categorical: {adult: 0.6, child: 0.25, runner: 0.15}}
  - name: walk_speed
    given: walker_type                # a discrete earlier variable
    cases: {adult: {normal: {mean: 1.4, sd: 0.2}, range: [0.6, 2.4]}, ...}
  - names: [ego_speed, van_offset]    # drawn together
    mixture: [{weight: 0.7, mean: [8.3, 2.0], cov: [[1.6, 0.2], [0.2, 0.5]]}, ...]
  - {name: ttc_entry, lognormal: {mean: "2.6 if walker_type == 'adult' else 2.0", sd: 0.8}}
derived: {trigger_distance: "ego_speed * ttc_entry"}
constraints: ["ego_speed <= 1.2 * speed_limit"]
cell: {illumination: {parameter: illumination}, occluder: van, light: {expr: "..."}}
```

**Distributions.** Exactly one of these keys, and `range: [low, high]` where it applies:

| Key | Arguments | `range` |
|---|---|---|
| `normal` | `{mean, sd}` | yes |
| `lognormal` | `{mean, sd}`, of the distribution itself | yes |
| `uniform` | `{low, high}` | no |
| `poisson` | `{mean}` | yes |
| `categorical` | `{value: weight}` | no |
| `histogram` | `[[low, high, weight], ...]` | no |
| `constant` | a value | no |

A range truncates the distribution, and its density is renormalised. Any numeric argument may
be an expression of earlier values.

**Expressions** are parsed and walked, never passed to `eval`. They allow:

- arithmetic and comparisons (chained included);
- `and`, `or`, `not`;
- `a if c else b`;
- `in` over a literal list;
- `abs min max round sqrt exp log floor ceil sin cos tan atan2 int float str`;
- the constants `pi` and `g`;
- names: the values drawn so far, the derived values, and the world knobs.

An integer power with an exponent above 1000, or a string repeated past 10,000 characters, is
refused, so a typo cannot hang the sampler; a float power that overflows is an error.

**A variable a scenario does not declare** may be one of its cell attributes, which the record
puts under `cell`. A derived value that is neither a parameter nor a cell attribute is an
intermediate: it is used, and not recorded. Any other undeclared name is refused.

**A proposal file** replaces some of its base's variables. Each replacement has the same name
(or the same group of names) and the same discreteness; the others are drawn as the base draws
them. The base's derived values, constraints and cell apply.

```yaml
proposal: 1
name: near_ttc_short
base: ../models/walker_dartout.yaml   # relative to this file
variables:
  - {name: ttc_entry, lognormal: {mean: 1.2, sd: 0.5}, range: [0.3, 8.0]}
```

`independent: 1` instead of `model: 1` is the `independent` plug-in's file. It needs no header,
and has no `given` and no mixture.

## 7. Plug-ins

A `UserDefinedDistribution type="scensim.sampler:<name>"` names a plug-in, found in the Python
entry point group `scensim.sampler`. The element's text is the plug-in's content, usually a file
path relative to the distribution file. One model may be named under several of the parameters
it draws; it is loaded once. Two distributions giving one parameter are refused.

The factory is called as `factory(content, base_dir=..., parameter=..., scenario=...)` and
returns a `scensim_sampler.plugins.Plugin`:

| Member | Meaning |
|---|---|
| `names` | the parameters (or cell attributes) it assigns |
| `draw(rng, index, values)` | one draw; `values` holds what earlier plug-ins drew, plus the knobs |
| `deterministic`, `rows()` | a set to enumerate: Deterministic takes every row, Stochastic row `index mod len` |
| `base`, `proposal` | `{id, sha256}` of its files, for the record |
| `log_weight(values)` | log(base / proposal); `-inf` rejects the draw |
| `violations`, `derived`, `cell`, `knobs` | constraints failed, derived values, cell values, knob defaults |

Deterministic plug-ins (t-wise rows) go first, so later ones may condition on their factors.

## 8. Coverage

`scensim-sample coverage <runs | outcomes.jsonl> [--catalogue c.yaml] [--failure
verdict|contact|either] [-t N] [--min-runs N] [--json coverage.json]` reports what a set of sampled runs
covers. `scensim runs coverage` runs the same over a testbench's runs. It reads sample records
with their outcomes:

- **scensim's runs:** `sample.json` and `result.json`;
- **any other runs:** a JSONL of `{record, outcome: {failed, contact, error,
  seeds_not_applied}}`.

It needs no simulator. Its layers are those of
[survey-vehicle-risk-taxonomy.md](survey-vehicle-risk-taxonomy.md), section 4.

1. **Categories.** Each catalogue category is covered or not, with its runs, and the uncovered
   ones are named. It also lists categories that are run but not in the catalogue, and the
   families R1 to R8 that have no category at all.
2. **Conditions.** Per category: the t-wise coverage of its cell attributes' levels (covered
   t-tuples of all), each tuple's judged runs, each tuple not covered, and each run whose cell
   lies outside the declared levels. Without a catalogue, the levels are the ones observed, and
   the report says so. A t-tuple, like a cell, is **covered at 3 judged runs** (`--min-runs`;
   errors are not judged), not at one (testing-framework.md section 2.8).
3. **Criticality.** Per category and cell: runs, errors, judged runs, whether it is covered,
   its base mass (the sampler's exact P(cell) when every record carries one, section 5),
   failures, and the failure rate with a 95 % interval.
   - **Unweighted:** a Wilson interval. With no failures, its upper end is the bound, close to
     the rule of three.
   - **Drawn from a proposal:** the self-normalised estimate from the log weights (section 5),
     with the delta-method interval `p ± 1.96 sqrt(Σ w²(f − p)²) / Σw`, marked approximate.
     **It under-covers, more as the weights get heavier.** The coverage of its nominal 95 %,
     measured on a normal tail (the base N(0, 1), failure beyond a threshold) drawn from normal
     proposals, at n = 200 and 1000, 2000 repetitions each:

     | Truth p | Proposal | n_eff / n | Coverage |
     |---|---|---|---|
     | 0.0228 | N(0, 1), the base itself | 1.0 | 0.94, 0.93 |
     | 0.0228 | N(1.5, 1) | 0.18, 0.14 | 0.93, 0.94 |
     | 0.0228 | N(2, 1) | 0.09, 0.05 | 0.89, 0.90 |
     | 0.0228 | N(2.5, 1) | 0.05, 0.02 | 0.82, 0.83 |
     | 0.0013 | N(3, 1) | 0.04, 0.01 | 0.77, 0.74 |
     | 0.0228 | N(2, 0.7), narrower than the base | 0.07, 0.03 | 0.65, 0.61 |

     There are two reasons. The self-normalised estimate is biased by O(1/n), and its standard
     error comes out low when a few weights dominate. The worst case is a proposal narrower than
     the base, whose weights have no finite variance; avoid one.

     The report therefore prints the interval as approximate, with the range measured here
     ("0.61-0.94 measured at nominal 95 %, lower with heavier weights"), never as a plain 95 %
     interval. Each weighted cell shows its `n_eff / n`. Below 0.1, where every case measured
     covered 0.90 or less, the cell says "heavy weights: likely under-covers". The test suite
     repeats the N(2, 1) case, so a change that worsens it fails.

     The delta interval is still the estimator's real spread. A Wilson interval on Kish's
     effective count `(Σw)² / Σw²` was about 8 times wider and always covered: that count
     assumes the weights are unrelated to failure, and a proposal aimed at failures makes them
     strongly related. With no failures the delta variance is 0, and the interval falls back to
     a Wilson bound on the effective count, which is conservative. The report names the method
     it used (`interval_method`). The alternatives were measured too; see "The weighted
     interval under heavy weights" at the end of this section.
   - **Mixed:** a cell that mixes weighted and unweighted runs, or several proposals or bases,
     gets no rate, and says why. They are not blended.

Some runs are counted apart and listed, never pooled into the rates:

- **Errors.**
- **Replays:** each is the same sample again.

**Runs with seeds not applied** (`result.json`'s `sample.unbound`, a "pilot <entity>:" note):
each cell lists them (`seeds_not_applied`) and counts them (`seeds_not_applied_n`).

- **The ego's only** (the pilot under test did not take the record's seed): the run enters the
  rates and the coverage, as it enters claims, marked. The pilot's own randomness is part of the
  system under test (testing-framework.md sections 2.4 and 2.8, decision 2).
- **Any other pilot's** (an NPC's stack pilot ran on a fixed seed): the run is not the record's
  sample. It is counted apart and listed (`seeds_not_applied_apart`), not judged, and on the
  plain path filled in as an error is. A claim's error classing (testing-framework.md section
  2.4) makes such a run a harness error; this report does not class errors.

**The catalogue** is the study's own declaration of what it means to cover:

```yaml
catalogue: 1
categories: [R2.walker_crossing.dart_out, R1.rear_end.lead_brakes]
cells: {R2.walker_crossing.dart_out: {illumination: [day, night], surface: [dry, wet]}}
t: 2
exposure: {R2.walker_crossing.dart_out: 0.12, R1.rear_end.lead_brakes: 0.29}   # optional
```

**`exposure`** gives each category's weight, from crash or exposure frequencies for the study's
region. Only when it is given does the report add an overall rate, `Σ e_c r_c / Σ e_c`, with an
approximate interval. The rate is refused when a weighted category has no rate. The weights are
the study's input, not scensim's. Whose statistics to use (a country's crash typology, say) is
the study's choice, and the report prints no overall number without one.

`coverage.json` has the schema `scensim.coverage/1`: the three layers, as printed, with every
missing tuple. Failure clusters, the reference driver's classes (avoidable or not) and the
sample density near a boundary are not here yet. Each needs a judge or a metric that the runs do
not record yet.

### The weighted interval under heavy weights (a study, 2026-11-29)

Roadmap 092 K7 left open whether another interval covers better under heavy weights. 241's
study (`scripts/k7_interval_study.py` at d28cd611, on a local branch; the script and its
outputs are on NAS `home/2026-11-29 092 K7 interval study (241)/`, SHA256SUMS) draws the
table above again: n = 200 and 1000, 2000 repetitions per row, every method on the same draws.
With no failure, every method falls back to the Wilson bound on n_eff, as the report does.

**The reproduction.** The delta interval covered 0.940 and 0.927 on the base, 0.932 and 0.938
on N(1.5, 1), 0.896 and 0.910 on N(2, 1), 0.823 and 0.828 on N(2.5, 1), 0.764 and 0.759 on
N(3, 1), and 0.657 and 0.636 on N(2, 0.7). n_eff / n agreed with the table. The 0.636 against
0.61 is 2.4 standard errors; that proposal's weights have no finite variance, so its coverage
depends on the seed.

**The methods.** Coverage of a nominal 95 % at n = 200 and 1000, and the mean width as a
multiple of the true rate, on the three heaviest rows:

| Method | N(2.5, 1) | N(3, 1) | N(2, 0.7) | Width / p |
|---|---|---|---|---|
| delta (the report's) | 0.82, 0.83 | 0.76, 0.76 | 0.66, 0.64 | 1.0 to 3.2 |
| delta on the logit scale | 0.75, 0.80 | 0.60, 0.69 | 0.55, 0.57 | 1.1 to 3.8 |
| bootstrap over records, percentile (B = 1000) | 0.73, 0.79 | 0.58, 0.66 | 0.52, 0.57 | 1.1 to 4.9 |
| bootstrap over records, BCa | 0.79, 0.83 | 0.66, 0.74 | 0.61, 0.65 | 1.0 to 3.8 |
| Clopper-Pearson on n* = p (1 - p) / var, k* = p n* | 0.87, 0.83 | 1.00, 1.00 | 0.70, 0.61 | 1.1 to 17 |
| Wilson on the same n*, k* | 0.80, 0.80 | 0.96, 0.97 | 0.62, 0.57 | 1.1 to 17 |
| Wilson on Kish's n_eff | 0.99, 1.00 | 1.00, 1.00 | 0.97, 0.99 | 9.9 to 310 |
| the plain estimate, its normaliser known | 0.94, 0.95 | 0.95, 0.95 | 0.95, 0.94 | 0.15 to 0.51 |

On N(2, 1), Clopper-Pearson on n* covered 0.98 and the bootstrap 0.86 to 0.90. The closed
forms took 0.13 to 0.18 ms per interval together. The bootstrap took 0.75 to 1.4 ms at n = 200
and 4 to 5.7 ms at n = 1000.

**The reading.** No interval around the self-normalised estimate repairs it, because the
defect is in the estimate itself. A proposal aimed at the failures rarely draws the base's
bulk, whose weights are large and whose runs pass; a sample that misses them puts the estimate
above the truth. The distribution is skewed and centred high. Under heavy weights the delta
interval missed above the truth 12 to 33 % of the time and below it 3 to 6 %. A bootstrap
resamples the same records and misses the same weights. The effective-count intervals fail on
the two hardest rows or grow too wide. Wilson on n_eff covers at many times the width.

The plain estimate, `Σ w_i f_i / n` with the weights' true normaliser, has no such skew: it
does not divide by the sample's own `Σ w`. It is valid only when the base and the proposal are
both normalised densities over the same support, with no constraint, no rejected draw and no
truncation, so that `w` is the exact density ratio and `n` counts every draw. Section 5's
reasons for self-normalising are exactly those cases. A search's fresh stage gets there
another way, its recorded `normaliser` making `w` the exact density ratio, and the report takes
the plain path for it already.

**The design** (it changes the record; K7 is 139's; 133 accepted the conditions, 2026-11-29;
built 2026-12-01, `scensim_sampler/test/test_plain.py`). Section 5 gives the rules: `normaliser` on a plain proposal draw, written by the
sampler; the plain estimate for a cell whose runs share one proposal with `normaliser` 1; the
bracket beside it when the cell has errors; the conditional only with an exact P(cell); and the
delta interval with its warning for every other weighted cell, unchanged except for one
refusal: a cell whose runs name one proposal id with more than one hash now gets no rate
("more than one proposal: X with N hashes"), on the delta path too, as section 8's mixed rule
already meant. The tests repeat
this study's N(2.5, 1) and N(2, 0.7) rows on the plain path, and the three below.

**Three more rows** (241, `scripts/k7_extra_rows.py` at fc8d22f6 on the same local branch,
2000 repetitions a row, seed 11; outputs on NAS `home/2026-11-29 092 K7 interval study (241)/`,
`k7_extra_2000.{json,txt}`). Coverage of a nominal 95 % at n = 200 and 1000:

| Row | Plain | Delta |
|---|---|---|
| defensive mixture, N(2, 0.7), α 0.1 (n_eff/n 0.15) | 0.953, 0.950 | 0.942, 0.949 |
| defensive mixture, N(2, 0.7), α 0.3 (0.39) | 0.942, 0.945 | 0.935, 0.955 |
| defensive mixture, N(3, 1), α 0.1 (0.13) | 0.940, 0.949 | 0.943, 0.946 |
| defensive mixture, N(3, 1), α 0.3 (0.35) | 0.943, 0.951 | 0.949, 0.960 |
| 5 % errors at random, N(2.5, 1), N(3, 1), N(2, 0.7) | 0.932 to 0.953 | 0.63 to 0.83 |
| 5 % errors at the largest x (failures, small weights), N(2.5, 1) | 0.935 (n 200), 0.838 (n 1000) | |
| the same, N(3, 1) | 0.931 (n 200), 0.878 (n 1000) | |
| the same, N(2, 0.7) | 0.957 (n 200), 0.937 (n 1000) | |
| n = 50: N(2.5, 1), N(3, 1), N(2, 0.7) | 0.932, 0.914, 0.940 | 0.873, 0.881, 0.765 |

- **The mixture** repairs the delta interval by itself (0.94 to 0.96, against 0.64 to 0.76
  without it); the plain interval is about half delta's width at α 0.1 and 0.7 of it at α 0.3.
- **Errors.** Plain on the judged runs holds while errors are unrelated to the outcome and the
  weight, and runs high, by about 1/0.95, when they sit with the failures: at n 1000 its interval
  is narrow enough to show it (0.838). The bracket covered 0.939 to 0.971 there, at 0.19 to 0.51
  times p wide; with errors at random it covered 0.99 to 1.00 but 3.5 to 75 times p wide, an
  error in the base's bulk carrying a large weight. Hence both, side by side.
- **Small n.** At n = 50 the plain normal interval covers 0.91 to 0.94, missing below (mean(w f)
  is right-skewed when n is small), still far better than delta, at a fifth to an eighth of its
  width. A skew-aware form (logit, or a bootstrap-t on the plain mean) is the candidate if runs
  under 100 matter; the report warns below n = 100 until one is measured.

Each plain and delta interval cost 0.01 to 0.03 ms.

## 9. What is not here yet

- **Binding `world` and `car`.** The executors do this (roadmap 092 K2, K3).
- **More than one fitted base per scenario.** A version 1 record names one, and the sampler
  refuses two.
- **An exact P(cell) for more forms** (roadmap 092 K7): mixture groups (a multivariate CDF),
  expressions over several continuous variables, and a declared `bins` form if a scenario needs
  one the interval-chain parser refuses.

## 10. The search (purpose B)

`scensim-sample search` (roadmap 092 K11) runs the cross-entropy method over one cell of a
scenario, against its fitted base, stepped from outside so any executor can run the draws:

```
scensim-sample search init spec.yaml -o dir         # g0.yaml (a proposal) and g0.jsonl
scensim-sample search next dir --outcomes out.jsonl # refit: g1, ..., then the fresh stage
scensim-sample search report dir [--json r.json]    # the rate and the failures found
```

The spec:

```yaml
search: 1
id: cs1_day_dry
scenario: walker_dartout.xosc      # a distribution file, or a scenario with model:
model: models/walker_dartout.yaml
variables: [ttc_entry, ego_speed]  # the base's variables the search moves
n: 1000                            # draws a generation, and in the fresh stage
seed: 7
threshold: 0                       # a run fails at a score at most this (default 0)
map: assets/maps/Town01              # optional: the map whose resolved anchors it binds
```

The outcomes are a JSONL of `{record, outcome: {score, error}}` for every record of the stage,
`record` the record or its id. The score is lower for more critical: the ego's closest gap, box
to box, in metres, as `python3 -m scensim.truth closest` gives it. A run with an error is left
out and counted.

**Driven by an explore** (testing framework step 8, `scensim-sample explore`): each cell's
search is a plain K11 directory whose spec carries `explore: {id, cell}`, the explore and its
cell's key, written by `explore init`; its records' `search` block carries the same, so a record
names the explore that drew it. The bandit over cells, the failure archive and their rates are
testing-framework.md section 2.5's and the step 8 plan's.

Each generation is a proposal file, drawn as the defensive mixture 0.9 g_t + 0.1 base, so every
weight is at most 10 times the normaliser. The rate comes only from the fresh stage, N new
draws from the last mixture, with the plain estimator mean(w f), its standard error and a normal
95 % interval; Kish's n_eff and the largest weight are reported beside it. Since issue 183 the
record also holds `upper_exact`, an exact one-sided 95 % upper bound at any failure count
through the weight cap (cap x the normaliser's bound x Clopper-Pearson for k of n); with no
failure the interval is [0, upper_exact], marked exact, not the normal [0, 0], and with
failures the normal interval is marked approximate and clipped at the bound. The generations' own
estimate is printed as a diagnostic: they chose their densities from their own draws, and it is
biased. A searched variable is a normal, log-normal, uniform (searched as a normal within its
range) or categorical with constant parameters; a latent, grouped, conditional or other
variable is refused by name. The parameters are fixed: rho 0.1, alpha 0.7, beta 0.1, at most 20
generations, a categorical floor of 0.01.

**What the rate estimates** (issue 311, 2026-12-13). `search.normaliser` is Z_q / Z_b, Z_b the
acceptance of the full base under the spec's knobs and constraints, never conditioned on the cell,
so the weight times it is the exact ratio base / q. The fresh stage's plain mean(w f) therefore
estimates the joint, P(failure and cell) under the base, and the fallback's k / n of base draws
estimates the same. The search report says so (`estimand`, with `estimand_note`), and so does
coverage's fresh-stage row. The two estimands differ only for a cell of base mass below 1. A cell
whose attributes are fixed (a value, or a knob on a parameter no variable draws) has mass 1, and
there the joint is also P(failure | cell). A cell a drawn variable sets is refused as more than
one cell in a generation (`test_search_estimand.py`: a categorical cell variable with P(wet) =
0.3, searched or not) unless every draw happens to land in it, and the joint is still what is
estimated then. The label is for reporting only: search never counts toward a claim
(testing-framework.md), and the claim path reads no search or coverage output.
