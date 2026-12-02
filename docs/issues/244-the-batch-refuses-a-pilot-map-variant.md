# 244: the batch refuses a pilot map variant

**Status:** fixed 2026-12-02 (243, assigned by 133): diagnosed (below); 133 chose option B
the same day, with conditions: explicit (set only by agreement_run --ego-from-truth, every
binding listed in the row), a policy compile unchanged, the premise (no batch model or NPC
reads the binding) a test, and the prediction first (NAS 092-replay-survey/243/prediction-244.md,
sha256 e64def3d...). The works layout is issue 245. **Severity:** low. 092's replay survey (R1): `agreement_run --ego-from-truth` refuses
both k9_cs3 scenarios, cs3_layout (18 runs) and cs3_stale_map (10), at compile.
**Found:** 2026-12-02, 092's replay survey.

## What happened

The batch's compiler refuses `scensim.pilot_map` (scensim_sampler.subset.check): "the pilot's map
variant (bound to param:pm) ...: a pilot's map variant is loaded by a seats pilot; no batched
policy takes a map yet".

## What the variant is on seats

A world declares the maps a pilot may load on each of its maps (scensim.pilot_maps, 092 K9,
CS3); k9_cs3's Town01 has `current` (Town01 itself) and `works` (Town01_west_street_closed: the
lane closed to vehicles). The scenario binds one by `scensim.pilot_map`. The world, SSv2, its
default vehicles and the storyboard all run on the scenario's map; only the pilot's stack loads
the variant, so the variant changes what the ego believes, never what the world does. cs3's
point is the stale case: the world closed west_street (barriers), the pilot's map shows it open.

## What the batch can do with it

- **A batched policy** (training): its map input is the compiled world's; no policy takes a
  second map as an observation. Ignoring the variant would give two records that differ on
  seats the same slot, so the refusal stands there.
- **The ego played back from the seats truth** (`--ego-from-truth`, the agreement): the ego's
  motion is the recording's, which the variant already shaped; nothing else in the batch reads
  a pilot's map. The variant does not change what the batch simulates.

## Behind it, two more refusals (an experiment, the scenario copies without the property)

On the four runs (each scenario at `pm` current and works), with `scensim.pilot_map` stripped
from a copy of the scenario, the compiler refuses next:

- **illumination** (both scenarios; `scensim.knob.illumination`, conditional on "a slot camera
  (illumination), and its render time"): what light changes is what a camera sees, the pilot's
  input again. No batch behaviour model and no SSv2 default vehicle reads it (none in
  scensim_batch or scensim.behaviour names it).
- **works** (cs3_layout only; `scensim.knob.works`, a prop layout, conditional on "the world
  supports this knob per slot"): the barriers are world objects other entities meet. This one
  is the world's, and the batch has no per-slot layout yet.

## Options

- **A. Refuse by design** (as issue 238's no-ego): R1 out of scope; both scenarios stay
  unmeasured.
- **B. An ego-from-truth compile (chosen).** `subset.check(..., ego="truth")`, used only by
  `agreement_run --ego-from-truth`: bindings that reach only the ego's inputs (the pilot map
  variant, the illumination knob and TimeOfDay, `pilot.*` parameters) become notes, recorded in
  the row as played back; a policy compile refuses them as today. cs3_stale_map's 10 runs
  should then compile (to be shown); cs3_layout's 18 stay refused by the works layout, a world
  feature listed apart (a knob layout's props per slot), not built here.
- **C. A batched policy with its own map input.** No such policy exists; out of scope.

## The fix

`scensim_sampler.subset.check(path, ego="truth")`, which `compile_scenario(..., ego="truth")`
passes through and only `agreement_run --ego-from-truth` sets, checks as `policy` except that the
bindings in `subset.EGO_INPUTS` (the pilot's map variant, the illumination knob, TimeOfDay,
`pilot.*` parameters) are played back: listed in the verdict's `played_back` with where and
why, and in the agreement row as `played_back`. A policy or seats compile is unchanged. The
premise is a test: `scensim_batch/test/test_ego_truth_inputs.py` finds no reader of any of them
in scensim_batch or scensim.behaviour, so a model that starts reading one fails it.

Tests: src/scensim_sampler/test/test_subset_ego_truth.py (the four played back by name; a
policy and a seats compile unchanged; a world knob stays the world's; world.illumination too;
the mode named) and src/scensim_batch/test/test_ego_truth_inputs.py (the premise; the mode
passed by compile_scenario and set by agreement_run's from_truth), red first.

## The prediction's score (2026-12-02, code at 88d60806)

Scored as written, all three hit (NAS 092-replay-survey/243/score-244.json, rows-244/,
SHA256SUMS-244; the stripped-property experiment in exp244/):

1. **10 of 10** cs3_stale_map jobs compile and reach a row, each listing `scensim.pilot_map`
   and the illumination knob as played back.
2. **8 of 8** jobs judged on seats (passed or failed) agree on the outcome.
3. Both seats-error jobs (the illumination profile's read-back) disagree, as predicted.

Not predicted, reported: every entity within 0.5 m of its seats pose in all 10, every trigger
offset 0. cs3_layout stays out (issue 245).
