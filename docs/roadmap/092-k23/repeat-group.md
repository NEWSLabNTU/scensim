# 092 K2.3: a repeated ManeuverGroup's maneuvers (issue 190, 2026-12-06, 243; plan approved by 133)

Roadmap 092's K2.3 item; its table row is in [092](../092-scenario-to-world-and-sampling.md).

What SSv2 does. ManeuverGroup::start (maneuver_group.cpp 53-60) transitions every maneuver
of the group to startTransition before the group runs any, on every execution. A maneuver has
one execution and no start() of its own, and an execution ends only when every maneuver, and
so every event, is complete. So execution 2 and later take each maneuver through
startTransition, runningState, endTransition and back to completeState in the group's one
evaluate, and rerun no event. StoryboardElementStateCondition latches: once its state has been
seen it stays true (storyboard_element_state_condition.cpp).

What changed. The batch refused a state condition on such a maneuver, and the checker named
it executor pending. Both refusals are gone. `Storyboard._start` now does what
ManeuverGroup::start does. Porting it found two more differences:

- the batch had started each maneuver as the group reached it, so a condition on a later
  sibling's startTransition fired a tick late, even in a group of one execution;
- the batch resolved a bare element name anywhere in the storyboard, where SSv2 resolves it
  only through the referring element's own scopes and needs `group::maneuver` for a sibling's
  (scope.cpp lookupFrame). The batch now resolves prefixed names. Its bare-name lookup was
  still wider than SSv2's (it accepted a file SSv2 refuses) until #194 ported SSv2's scope
  walk (`scensim_sampler.scope`, `Storyboard.resolve`).

The acceptance ran without a GPU. Scenario `scenarios/projects/k23_repeat_group` was run on
SSv2's own simple_sensor_simulator, CPU only, from the gate tree's install (fork f8f3a1a4),
with the interpreter's context recorded whole. The predictions were fixed on the NAS before
any run (092-replay-survey/243/issue190/expected-190.md).

The first three starts ran no story:

- r1: xmlschema was hidden by PYTHONNOUSERSITE;
- r2: the bare `m1` was refused;
- r3: the fork's `isEgo` ego waited for an Autoware.

Each fix was written to the NAS before the next start. Run r4 ran to success. Scored as
written (SCORE-190.md):

- P2b holds, the claims on SSv2's own side: no falling-edge watcher ever fires, the edge-none
  watchers start where the C++ says, and e2 starts with the group's first execution.
- P1 and P2 FAILED by my pairing rule: SSv2 stamps a snapshot with the time after its frame,
  so the rule paired every state one frame apart.
- P3 and P4 FAILED in part: rep counts 3 and e1 and e3 count 1, but SSv2 publishes no count for
  a maneuver or an action.

Paired one frame later, every element and every event's first frame agree, except `time_up`,
whose `SimulationTimeCondition > 4` sits exactly on a frame boundary and starts a frame
earlier on SSv2. That is a time-accumulation difference: #195.

v1's failures were mine, in the pairing rule and in counts SSv2 does not publish, and a
match found after the fact is no acceptance. So predictions v2 were fixed on the NAS before a
fresh run (expected-190-v2.md and its amendment):

- the pairing fixed in advance (SSv2's snapshot at t pairs the batch's tick at t - 0.05);
- `time_up` named as the expected #195 mismatch;
- only the counts SSv2 publishes.

The amendment came before the run: the gate requires a shipped ego from the catalog, so the
ego became the catalog's tesla_model3, still held at rest. Run r5 (CPU, same fork) scored v2
as written: P1 to P5 all PASS (SCORE-190-v2.md). v1's result on r4 stands beside it.
