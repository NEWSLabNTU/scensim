# 235: the run error rate is too high for a claim

**Status:** fixed 2026-12-02 (243, assigned by 133; landed in 965bc563). Both causes are
recorded below, CPU only, from 241's logs. Cause 1, the live one: Autoware is refused without
its fix overlay (cef3a6a2; `autoware_overlay:=false` runs stock on purpose), and a run records
which it ran (issue 236, 1fb5211a). Cause 2, the 2026-11-16 bursts: gone without a code change
(0 of 43 first runs since; first aligns 14-39 s). **Severity:** high. A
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

## Rates by week and by commit

241's per-run list (`runs.csv`, 210 runs, every result.json of the window, with each run's
commit) gives the denominators. Error rates by ISO week:

| Week | Autoware on Isaac: runs, pilot, harness | All runs: runs, error rate |
|---|---|---|
| 2026-W46 | 3, 0, 1 | 3, 33.3 % |
| 2026-W47 | 60, 30.0 %, 18.3 % | 121, 33.9 % |
| 2026-W48 | 1, 0, 0 | 47, 25.5 % (k13_platoon's bring-up: 2 pilot, 7 harness, 3 unattributed) |
| 2026-W49 | 34, 8.8 % (the 3 pose_instability_detector exits), 0 | 39, 7.7 % |

No reason stopped at a commit: for each that ended, the next comparable runs were on the same
commit as its last error. The errors came in bursts on fresh stacks (below).

## Cause 1: pose_instability_detector, stock Autoware (4 runs, the live pilot reason)

All 4 runs (i195_draws 2026-11-27T10-21-12; isaac_basic 2026-12-01T14-24-44 and 14-26-19;
isaac_road_physics 2026-12-01T14-30-32) end in the node's err with issue 027's crash:

    terminate called after throwing an instance of 'std::runtime_error'
      what():  cannot store a negative time point in rclcpp::Time

and both stacks' pilot consoles (isaac_basic 2026-12-01T14-22-13_seat0, i195_draws
2026-11-27T10-20-34_seat0) say "WARNING: Autoware overlay not built; running stock Autoware":
the workspaces those stacks ran (241's scensim-t1, scensim-i195) had no overlay, which carries
issue 027's fix (scensim-i195's was built 48 min after its crash, without a stamp). The runs are
correctly pilot errors: the system under test ran without its carried fix. The provenance did
not say so (issue 236).

**Fix (decided by 133's user, 2026-12-02):** an Autoware ego or pilot is refused when the
overlay is not built or has no stamp, naming `just build-autoware-overlay`; stock Autoware
runs only with `autoware_overlay:=false`. Built and tested; gated after the testing framework.

## Cause 2: the 2026-11-16 bursts, a fresh Isaac stack's first run (about 35 of the 57)

Three windows hold most errors: 27887107 (11-16 17:23-18:52, 11 of 15 runs errored), b844a24b
(22:05-23:09, 12 of 17), 45b8e0fd (23:30 to 01:48, 5 of 15), mostly t3_isaac. Each stack's
`events.jsonl` with its runs in order (241's copy, verified against its manifest): the first run
on a fresh stack hit the engage timeout (Autoware INITIALIZING past SSv2's wait, about 140 s),
the next often failed `change_to_stop`, and later runs passed.

The localization logs of a failing stack (t3_isaac 2026-11-16T22-25-36_seat0) show why.
Autoware was fully loaded (its last composable at 22:25:56) before the world (22:27:45) and the
run (22:27:46). The pose initializer's first NDT align ran from 22:28:17 to 22:29:54 (97 s);
EKF was activated and at once deactivated, and a second align followed (106 s, to 22:31:40):
the agent rejecting the align's heading and retrying (issue 195's 0.2 rad acceptance). SSv2's
engage wait ended first. Later aligns on the same stack took 22-24 s.

The condition is gone today. The first align of a fresh Isaac stack in W49 (isaac_basic
2026-12-01T20-41-08_seat0 and 2026-12-02T00-53-05_seat0, both starts of each) took 14.1 and
39.2 s, later ones 1.6 to 10.0 s; and 0 of 43 first runs on the 49 Isaac stacks of 2026-11-27
to 12-02 hit the engage timeout (an upper 95 % bound of 3/43, 7 %; 3.7 % over the 81 comparable
runs after the last one). The ego still reports ready before the world (by up to 130 s), so the
ordering was not the cause; what made the first align slow on 11-16 (a cold world's first lidar
scans, most likely) is not in these logs. Issue 195's yaw prior (2026-11-28) makes the retries
rarer still. No fix is made for it; if a first align nears the engage wait again, the fix is a
stack that is ready only once the ego's localization is initialized after the world.

The failed frames, ZMQ timeouts and spawn refusals of these windows sit on the same stacks,
after a stuck run; they are not examined further here.

## Counted apart

k13_platoon (9) and multi_pilot (5, of which 4 NPC pilots down) are bring-up projects, not claim
targets: their errors are counted apart, with no fix.

## For the testing framework

A burst like 11-16's never reaches the exchangeability gate: errored runs are left out of its
scalar, so the harness cap is what voids such a window (testing-framework.md section 2.4).

## Left for a claim that needs it

The harness reasons of the 11-16 windows (failed frame, ZMQ, spawn), if a claim's harness rate
needs them, from the same logs.
