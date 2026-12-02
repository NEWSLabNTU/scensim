# 238: agreement_run crashes on a scenario without an ego

**Status:** fixed 2026-12-02 (243; 133 chose option A: refuse by name, out of scope by
design). **Severity:** low. Four of the 16 scenarios in 092's
replay survey cannot be compared with seats: all of bench/ (town01_npc_10, _20, _50) and gap/'s
town01_npc_shoulder. **Found:** 2026-12-02, 092's replay survey (roadmap 092, "Replay fidelity
beyond i6").

## What happened

`agreement_run.py --ego-from-truth` on 118's k24-rows seats runs of these four scenarios
(Isaac, 2026-12-01) ends with `IndexError: list index out of range` at agreement_run.py:106,
`ego_name = c.entities[c.of_role("ego")[0]].name`. The scenarios have no ego: npc_10 is ten
SSv2 default vehicles (npc_00 to npc_09) and nothing else, a frame-budget benchmark of the
bridge (bench/'s testbench.yaml); seats runs them with SSv2 alone.

## The cause

Two layers, and only the first is a bug:

1. agreement_run reads the ego's name before anything checks there is one, so the scenario
   gets a traceback instead of a reason.
2. The batch refuses such a scenario on purpose: `BatchRun` raises `ValueError("<scenario>: 0
   egos, a batch has one policy")` (scensim_batch/core.py:136-138). A batch slot is a policy's
   episode; the ego is in its observation, its physics backend and its control component, in
   the storyboard's route goal and in what SSv2's default vehicles see (column 0 of their view;
   core.py, storyboard.py, truth.py and the behaviour models all read `run.ego`).

## Options

- **A. Refuse with the batch's reason (chosen).** agreement_run checks the compiled
  scenario's egos first and exits naming the scenario and the batch's rule (one ego, one
  policy), as it already does for issue 175's Init speed. The four scenarios stay out of
  measure 2, which is about training slots: a scenario with no ego has no policy to train or
  replay. A few lines and a red test; the survey's R3 becomes a stated refusal.
- **B. A batch with no ego.** BatchRun gains a no-policy mode: no control component or physics
  backend, observations without the ego's columns, default vehicles that see no ego, no route
  goal. It touches core, storyboard, truth and the models (every `run.ego`), for scenarios that
  no training batch uses; their agreement would then test SSv2's default vehicles alone, which
  the scenarios with an ego (town01_entity_bodies, the k23 pair) already exercise.
- **C. A parked ego.** The compiler adds a hidden ego far from the scene for agreement only.
  Not proposed: an entity seats never had, and a scenario that changes when measured.

## The fix

`scensim_batch.agreement.the_ego(compiled)` names the ego, or raises `NoAgreement` for a
scenario without exactly one: "<scenario>: 0 egos; the batch runs one ego, one policy
(core.BatchRun), so no agreement with seats (issue 238)". agreement_run takes the ego's name
through it on both paths (`--ego-from-truth`, and the engine runs, whose `next(...)` raised
StopIteration) and exits with that line. On 118's npc_10 run it now prints the line instead of
the IndexError.

Tests: src/scensim_batch/test/test_agreement_no_ego.py (one ego named; none and two refused;
`from_truth` on an ego-less compiled scenario exits with the reason), red first.
