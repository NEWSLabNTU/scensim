# 228: lane_height_check's n2 test flakes on the wall clock

**Status:** open. The fix, a wider limit or a different measurement, is for
autoware_sim_vehicle's owner (118, number from 133, 2026-12-01). **Severity:** low. A gate can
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

## What the fix might be (left open)

- **The limit.** The docstring says "at most about two frames old": two frames at 20 Hz is
  0.10 s, plus a 70 ms frame is 0.17 s. Against that, 0.15 is tight, and the measured medians
  reach 0.166.
- **The measurement.** The age is wall clock less stamp, and it includes the test process's
  own scheduling. Counting how many frames behind the output is, rather than seconds, would not
  depend on load.

Either belongs to autoware_sim_vehicle's owner. Until then, a gate that fails on this test alone
is re-run unchanged and recorded.
