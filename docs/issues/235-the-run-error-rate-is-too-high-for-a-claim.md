# 235: the run error rate is too high for a claim

**Status:** open (243, assigned by 133, 2026-12-02): the counts are below; root-causing the
largest reasons from the logs comes next, CPU only, with no fixes yet. **Severity:** high. A
claim counts a pilot error as a failure and voids on harness errors over its cap (2 % by
default; testing-framework.md section 2.4), so at today's rates no Autoware-on-Isaac claim can
pass. **Found:** 2026-12-02, testing-framework.md section 3.

## The numbers

57 of 208 runs errored (27 %) on 241's log root (`~/swb-logs`, every `result.json`, 2026-11-15
to 2026-12-02), bring-up projects included. On the Autoware-on-Isaac suites, 9 of 71 runs
errored: 6 pilot errors (8.5 %) and 3 harness errors (4.2 %). The harness share is over the 2 %
cap, so a claim run under these conditions would be void. A never-failing pilot passes a 1 %
zero-failure claim (299 runs) with probability (1 - e)^299, about 3 x 10^-12 at e = 8.5 %; a 1 %
claim needs a pilot error rate near 0.1 %.

The 57 runs are 241's file (NAS: home/"2026-12-02 testing-framework error reasons (241)"/
errors-57.jsonl, sha256 c92e4caf...). They are classed as scensim's reason table classes
them (scensim.error_classes, testing framework step 3).

| Class | Reason | Runs | Projects | Dates (run ids) |
|---|---|---|---|---|
| pilot | engage timeout: Autoware's state did not reach WAITING_FOR_ROUTE in time | 19 | t3_isaac 9, my_first_drive 3, multi_pilot_g55 2, autoware, isaac_demo, isaac_road_physics, multi_pilot, shots_road 1 each | 2026-11-16 to 11-18 |
| pilot | ADAPI `change_to_stop` failed 30 times | 6 | t3_isaac 4, isaac_demo 1, multi_pilot_g55 1 | 2026-11-16 to 11-17 |
| pilot | `pose_instability_detector` exited during the run | 4 | isaac_basic 2, i195_draws 1, isaac_road_physics 1 | 2026-11-27 to 12-01 |
| pilot | the ego's reset failed: localization stayed INITIALIZING | 1 | i195_tw | 2026-11-27 |
| pilot | ADAPI `change_to_stop` not ready ("the ego's Autoware is not reachable") | 1 | isaac_none | 2026-11-16 |
| harness | a failed frame reported by the simulator | 6 | t3_isaac 5, isaac_first_drive 1 | 2026-11-15 to 11-16 |
| harness | an NPC pilot not coming up | 4 | multi_pilot | 2026-11-16 |
| harness | SSv2 refused a spawn: an NPC | 3 | t3_isaac 2, issue166-run 1 | 2026-11-16 to 11-25 |
| harness | the preprocessor refused the scenario | 3 | k13_platoon | 2026-11-25 |
| harness | the lockstep check (command lag) | 3 | k13_platoon | 2026-11-25 |
| harness | SSv2 refused a spawn: the ego | 2 | isaac_autoware, isaac_basic | 2026-11-16 |
| harness | no response from the simulator over ZMQ | 2 | t3_isaac | 2026-11-16 |
| unattributed | "the simulation has timed out", no cause given | 3 | k13_platoon | 2026-11-25 |

31 pilot, 23 harness, 3 unattributed. By project: t3_isaac 22, k13_platoon 9, multi_pilot 5, the
rest 3 or fewer each.

## What the dates already say

Every engage timeout (19) and every `change_to_stop` failure (6) is from 2026-11-16 to 11-18;
none is later. Every failed frame and ZMQ timeout (8) is from 11-15 and 11-16. So the two
largest pilot reasons, and the simulator's, may already be fixed by work that landed since;
the rate per period (errors over all runs of the period, which the file does not hold) decides
it. The errors after 11-18 are the pose_instability_detector exits (4), one reset failure, and
k13_platoon's bring-up (9, on 11-25).

## To do

1. The runs per period and project (the denominators), to tell a fixed reason from a rare one.
2. For each reason, largest first: the cause from the runs' logs, with log lines and run ids,
   and a fix candidate. CPU only; no fix and no stack run before 133 has the ranked list.
