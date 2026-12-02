# 239: agreement compares the seats verdict with the batch's storyboard

**Status:** fixed 2026-12-02 (243, assigned by 133; the fix approved by 133 before any code,
the prediction on the NAS before any run): like with like (a448a3c9/7a0d8e50), an unreadable
seats storyboard unknown (2aad89f4/980ae77e), the frame offset on the batch's numbering
(9ed622ea/de45cfcc). **Severity:** medium. 26 of the 29 usable k11c runs
in 092's replay survey "disagree" on the outcome while their poses (0.0 m), triggers and walker
decisions agree. **Found:** 2026-12-02, 092's replay survey (O1).

## What happened

`agreement.compare` puts the seats run's verdict (result.json) beside the batch's storyboard
outcome. They are not the same thing. The seats verdict is SSv2's JUnit and the judges: the
built-in box_gap (issue 206, run when an entity is commanded), physical_verdict's contact
(its `carla_contact` testcase, added to the JUnit) and the project's judges. The batch's is its
storyboard alone. On k11c's seats replays the JUnit's scenario testcase passed and box_gap
failed (s76: the ego's box meets walker, gap -0.6309 m at frame 117), so the seats verdict is
failed and the batch's passed: a disagreement of the measure, not of the replay.

## The fix (approved by 133)

Compare like with like, component by component:

- `outcome.storyboard`: the seats JUnit without the judges' testcases (`carla_contact`), read
  as scensim.results.verdict_from reads it (an error before a failure before a pass), against
  the batch's storyboard outcome; without the seats JUnit (a bundle that kept only result.json)
  the component's agreement is unknown (None), not a disagreement.
- `outcome.box_gap`, when the seats run was judged by it (`judges/box_gap.json`): the same
  function, `scensim.judges.box_gap_of`, on the batch's truth (the played-back run's own export,
  scensim_batch.truth), against the seats record: the verdict (gap <= 0), with both gaps, the
  entity and the frame offset.
- `outcome.seats_only`: the judges that need the simulator (physical_verdict's contact, the
  project's), named with their seats verdicts, not compared.
- `outcome.agree`: every compared component agrees. The seats verdict stays in the row as
  `outcome.seats_verdict`.

The prediction, on the NAS before the run (092-replay-survey/243/prediction-239.md, sha256
68794b41...): all 29 usable k11c runs agree on both components, and the 9 runs that agreed in
the survey still agree.

## The prediction's score (2026-12-02, code at 9736c0f4, before issue 243 and the unknown storyboard)

Scored as written; claim 2 stays a miss (133). Rows and score on the NAS,
092-replay-survey/243/score-239.json and rows-239/ (SHA256SUMS-239).

1. **Hit.** All 29 usable k11c runs agree on the storyboard and on box_gap: on s76 both sides'
   box_gap fails on the walker.
2. **Miss: 5 of 9.** The i6 09-17-27 run ended in a TraceError reading the batch's truth export,
   NaN poses of the cyclist before its add (issue 243, found here). The three k23 runs' NAS
   bundles hold result.json but no junit.xml, so their seats storyboard could not be read and
   counted as a disagreement; it is now unknown (None), which still is not an agreement.

A rerun after these fixes is a new observation, with its own prediction first.

Closed 2026-12-03 (243, 133 asking): nothing is owed. Claim 2's two causes are fixed (issue
243's export, the unknown storyboard), and 118's issue 245 replay ran the 18 cs3_layout jobs
under this rule: agreement 16 of 16 where seats passed or failed. A rerun of the 9 with a
prediction of its own would be a new observation, not part of this issue.
