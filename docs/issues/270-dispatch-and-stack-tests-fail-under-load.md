# 270: A dispatch test and a stack test fail under load

**Status:** open; diagnosis by 118 (owner of issue 237, whose class these look like). Not
quarantined: quarantine only if either fails again before a fix.
**Severity:** low. A gate fails with no code at fault; a second gate costs an hour.
**Found:** 2026-12-03, by 241, in the gate of 3c3bda3b (issue 269's branch) on
newslab-server-241.

## What happened

`just test`'s scensim suite ended `2 failed, 1290 passed, 5 skipped` in 592 s, with the
host's load average about 26 (32 cores):

- `src/scensim/test/test_dispatch.py`::
  `test_a_seat_that_never_becomes_ready_is_retired_and_the_others_run`
  failed at line 324: `"dispatch seat 1: retired: its stack did not become ready"` was not in
  the dispatcher's output. The output had seat 0 starting and ready, and seat 1's worker up.
- `src/scensim/test/test_stack.py::test_a_pilot_stuck_on_a_lost_load_reply_is_restarted`
  failed: `stack.keep(p.stack_dir, poll=0.05, once=True, pilot_command=cmd,
  respawn_delay=0.1, once_timeout=30)` returned 3, not 0.

In the same gate tree, under `env -i` at rest (load about 16), both passed 3 times out of 3,
in 1.3 s each, with `CUDA_VISIBLE_DEVICES=-1` and without it. Both passed in the day's
earlier gates on 241 (6b925983, dbc90117).

## Likely class

Issue 237's: a wall-clock bound in a test that a loaded host stretches. Here a 30 s
`once_timeout` and a race between the "did not become ready" retirement and the other seats.
Not confirmed; 118 diagnoses.

## Records

- `~/gate-records-241/gate-3c3bda3b.gate.log` (the full log; the failures from line 1823)
- `~/gate-records-241/gate-3c3bda3b.gate.txt` (the gate's FAILED line)
- `~/gate-records-241/gate-run-3c3bda3b.log`

all on newslab-server-241.
