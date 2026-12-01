# 228: lane_height_check's n2 test flakes on the wall clock

**Status:** fixed 2026-12-02: n2 counts frames behind, not seconds (autoware_sim_vehicle
c0cb0d70, red 4fcebb20; pins scensim eceda389; 118, number from 133, 2026-12-01). **Severity:** low. A gate can
fail on a component nobody changed. That cost one gate of K7 (roadmap 092) on 2026-12-01.
**Found:** 2026-12-01, in the full gate of 94524aa0 (092 K7, which does not touch
autoware_sim_vehicle).

## What happens

`src/autoware_sim_vehicle/test/test_lane_height_check.py::test_n2_a_slow_frame_neither_backs_up_the_clouds_nor_starves_the_poses`
(autoware_sim_vehicle 14ee0f85) asserts that the node's output is less than 0.15 s old at the
median. The test came with issue 180 (asv 80e99f9, "lane_height_check keeps up live", 2026-11-29).
It publishes clouds and poses at 20 Hz, slows each frame to 70 ms "as live", and measures each
output's age on the wall clock: the ROS clock's now less the output's header stamp.

The median sits close to the limit, so the test fails on ordinary load. Seen on host 118:

| run | load average | median lag (s) | outputs | result |
|---|---|---|---|---|
| gate of 94524aa0 (`just test`, after the full build) | | 0.166 | | failed |
| alone, first series, run 1 of 6 | 2.1 | 0.164 | | failed (the other 5 passed, not measured) |
| alone, second series, run 1 | 2.0 | 0.151 | 17 | failed |
| run 2 | | 0.107 | 31 | passed |
| run 3 | | 0.130 | 15 | passed |
| run 4 | | 0.145 | 17 | passed |
| run 5 | | 0.113 | 33 | passed |
| run 6 | | 0.105 | 31 | passed |

The second series' median lag runs from 0.105 to 0.151 s (median of the six 0.121, spread 0.047).
Two of twelve runs alone failed (1 in 6 each time), and the gate failed once. The higher medians
(0.130 to 0.151) go with fewer outputs in the window (15 to 17, against 31 to 33 at 0.105 to
0.113). That fits frames that ran late, leaving fewer and older outputs, rather than a node
that falls behind. The pose check in the same
test (`pose_age`, median 0) passed every time.

The gate's line (`gate-123/keep/gate-94524aa0-fail.log` on host 118):

```
E           AssertionError: output 0.166 s old
E           assert 0.1656941225 < 0.15
```

Each solo run used the gate tree at 94524aa0 with Autoware 1.5.0 and the tree's install sourced,
under `env -i`. The second series logged every `np.median` the test took, through a pytest
plug-in that wrapped `numpy.median`.

## What the age was made of (2026-12-02)

A probe copy of n2 wrapped the node's step and logged, for each output, the wait (its cloud's
publish to the step's start), the step and the delivery:

| condition | publish period | median age | wait | step | delivery | frames behind, median / max |
|---|---|---|---|---|---|---|
| load 7 | 0.053-0.054 s | 0.101-0.114 s | 0.031-0.041 s | 0.071 s | < 1 ms | 1-2 / 3-4 |
| 48-96 busy loops, load 16-44 | 0.060-0.070 s | 0.107-0.124 s | 0.035-0.052 s | 0.071 s | < 1 ms | 1 / 2 |
| 192 busy loops, load 67-133 | 0.078-0.098 s | 0.136-0.154 s | | 0.071 s | < 1 ms | 1 / 2 |
| a backed-up queue (depth 10, reliable), load 60 | | 0.53-0.57 s | | | | 8-9 / 11 |

The node's step and delivery do not change with load; the whole test process slows (its
publish loop and the node's executor alike), so the age in seconds grows while the outputs stay
as few frames behind. A slower publish loop alone does not reproduce it: with the loop slower
than the 70 ms frame the node is idle when each cloud comes, and the age stays about 71 ms.
(The 15-17-output runs in the table above lost outputs on the way to the test's peer; the node
had published them.)

## The fix

`assert_keeps_up` bounds the frames behind, the clouds the test published after an output's
cloud and before receiving it: median 2 or fewer, 6 at most. Its docstring gives the basis: the
cloud waits less than one publish period (the node takes the newest, depth 1) and its frame
takes 70 ms, under 1.4 periods at 20 Hz; jitter was seen up to 4. A backed-up queue gives 8 to
9 at the median. The seconds limit is gone; the output count and pose_age checks stay.

- **n2b** (red before the fix: "output 0.180 s old" to "0.205 s old"): n2 with the publish
  period and the frame both stretched by 2, as a loaded host stretches the whole process. The
  node keeps up, so the check passes.
- **n2c**: the backed-up queue must fail the check. Its frame is 150 ms: at load 127 the test's
  loop once slowed past the 70 ms frame and no backlog formed.

Checked: n2, n2b and n2c 7 of 7 at load 11-20 and 4 of 4 under 192 busy loops (load 140), and
the gate of eceda389.

The load probe, for a manual check (not in `just test`: it loads the whole host). It starts N
busy loops in its own process group for S seconds; stop it early with `kill -TERM -<pid>`:

```bash
#!/bin/bash
# N busy loops in this process group, for $2 seconds
for i in $(seq $1); do (end=$((SECONDS+$2)); while [ $SECONDS -lt $end ]; do :; done) & done; wait
```

```bash
setsid ./hog.sh 192 60 & H=$!
python3 -m pytest -q src/autoware_sim_vehicle/test/test_lane_height_check.py -k n2   # Autoware sourced
kill -TERM -$H
```

## What the fix might have been (before 2026-12-02)


- **The limit.** The docstring says "at most about two frames old": two frames at 20 Hz is
  0.10 s, plus a 70 ms frame is 0.17 s. Against that, 0.15 is tight, and the measured medians
  reach 0.166.
- **The measurement.** The age is wall clock less stamp, and it includes the test process's
  own scheduling. Counting how many frames behind the output is, rather than seconds, would not
  depend on load.

Either belongs to autoware_sim_vehicle's owner. Until then, a gate that fails on this test alone
is re-run unchanged and recorded.
