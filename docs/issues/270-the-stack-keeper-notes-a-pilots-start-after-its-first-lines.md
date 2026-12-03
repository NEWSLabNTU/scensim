# 270: The stack keeper notes a pilot's start after its first lines; a dispatch test races a late seat

**Status:** fixed (118, 2026-12-03; the queue rebases, so by title: "issue 270: red, a late seat ..." and "issue 270: a pilot's start time is noted before its spawn ..."). **Severity:**
medium. On a loaded host a stack whose pilot lost a load reply was never restarted and sat in its
ready timeout; the dispatch half was a test race. **Found:** 2026-12-03, by 241, in the gate of
3c3bda3b (issue 269's branch) on newslab-server-241. Two tests failed that passed at rest; it
first looked like issue 237's class (a wall-clock bound a loaded host stretches). One of them was
a product bug.

## What happened

`just test`'s scensim suite ended `2 failed, 1290 passed, 5 skipped` in 592 s, with the
host's load average about 26 (32 cores):

- `src/scensim/test/test_dispatch.py`::
  `test_a_seat_that_never_becomes_ready_is_retired_and_the_others_run`
  failed at line 324: `"dispatch seat 1: retired: its stack did not become ready"` was not in
  the dispatcher's output. The output had seat 0 starting and ready, and seat 1's worker up.
- `src/scensim/test/test_stack.py::test_a_pilot_stuck_on_a_lost_load_reply_is_restarted`
  failed: `stack.keep(p.stack_dir, poll=0.05, once=True, pilot_command=cmd,
  respawn_delay=0.1, once_timeout=30)` returned 3, not 0. Its stderr: two pilots restarted for
  the lost reply, the third (`lead`) still "loading composables: 0 of 1 loads answered" at the
  30 s timeout, never restarted.

In the same gate tree, under `env -i` at rest (load about 16), both passed 3 times out of 3,
in 1.3 s each.

## Cause

**The stack keeper (a product bug).** `Pilots._start` noted a pilot's start time,
`self.started[entity]`, after `start_process` returned. That time is the `since` with which
`timeline.stalled_loads` tells this launch's console lines from a previous launch's: a line
stamped before it is ignored. The pilot stamps its lines from its first moment, so a keeper
descheduled after the fork, on a loaded host, noted a time later than the pilot's first lines.
`stalled_loads` then dropped the container's `Instantiate class` and its `failed to send response
to .../_container/load_node` (issue 088) as a previous launch's, found nothing stalled, and never
restarted the pilot: the stack sat in its ready timeout. That is what `lead` did in the gate, and
what a real stack would do on a loaded host for its whole `ready_timeout`.

**The dispatch test (a race in the test).** Seat 1's worker, which retires at once, came up late
on the loaded host. Seat 0 ran all four runs in the meantime; the dispatcher, with nothing left
in the queue and no seat busy, stopped every worker and wrote its summary before it read seat 1's
`retired` event. The dispatcher was right to: the runs were done.

## Fix

- `Pilots._start` notes the time before the spawn. The console's offset at the start still
  separates one instance's lines from the last.
- The dispatch test makes seat 0 hold its first run until seat 1 has reported (the fake worker's
  `up-<seat>` file, which a retiring worker now writes after its event too), so the dispatcher
  reads the retirement whatever the load. The test is about the retirement; there is no time
  bound in it.

Both were made red first without loading the host, with issue 237 round 3's `LOAD_SLACK` (2 s,
what a loaded host adds to a short call) where the load landed: seat 1's worker comes up
`LOAD_SLACK` late, and `start_process` returns `LOAD_SLACK` late. Each failed as in the gate (the
line missing; `keep` returned 3 with `lead` never restarted) and passes with the fix, the slack
kept.

## Records

- `~/gate-records-241/gate-3c3bda3b.gate.log` (the full log; the failures from line 1823)
- `~/gate-records-241/gate-3c3bda3b.gate.txt` (the gate's FAILED line)
- `~/gate-records-241/gate-run-3c3bda3b.log`

all on newslab-server-241; the first two also on the NAS, `home/2026-12-03 issue 270 gate log
(241)/`.
