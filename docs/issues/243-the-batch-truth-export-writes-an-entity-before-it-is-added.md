# 243: the batch's truth export writes an entity before it is added

**Status:** fixed 2026-12-02 (243, assigned by 133). **Severity:** medium. The batch's truth
export (`scensim_batch.truth.TruthRecorder`, 092 K11b: `agreement_run --truth-out`, the search's
outcomes) of a scenario whose story adds an entity cannot be read: the gap-trace reader refuses
it. **Found:** 2026-12-02, scoring issue 239's prediction (i6 09-17-27 run).

## What happened

TruthRecorder writes every compiled entity into every frame. An entity the story adds later
(i6's cyclist, an AddEntityAction; K8 gap 3's optional entities) has no pose before its add, so
its frames carry NaN, and `gap_trace.load_trace` stops at the first: "truth.jsonl line 4:
entities.i6_cyclist.ssv2[0]: not finite: nan". On seats, an entity not yet spawned is simply not
in the frame. The export only ran with `--truth-out` before issue 239, which records it on every
agreement run, so nothing had exported such a scenario.

## The fix

Each recorded row keeps the slot's presence (`core.BatchRun.present`, after the step), and a
frame names an entity only while it is present; the ego always. An absent entity makes no
contact, and its first frame is a spawn (no yaw rate from the
NaN before its add). A run without `present` (a stand-in) writes every entity, as before.

Tests: src/scensim_batch/test/test_truth_present.py (an entity added at step 2 is absent from
the frames before it and reads back after; a run without presence unchanged), red first.
