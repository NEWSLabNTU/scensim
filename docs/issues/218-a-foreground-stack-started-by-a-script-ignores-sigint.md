# 218: a foreground stack started by a script ignores SIGINT, and its launch can outlive it

**Status:** in progress (243, number from 133, 2026-11-30). The foreground path is fixed (below);
the keeper's own stop latency is the next step. **Severity:** medium. A script that starts
`scensim stack --foreground` with `&` and stops it with SIGINT gets no stop at all, and a later
SIGKILL leaves the stack's launch running with nothing to stop it. **Found:** 2026-11-30, by 139
in issue 216's live test.

## What happened

139's runner started the stack from a background bash script, `setsid bash -c "... exec scensim
stack . --foreground ..." &`, and on its memory stop sent the group SIGINT, then SIGTERM 30 s
later, then SIGKILL 15 s after that if it was still up (NAS, autoveh/logs/216-live/139/run/
t216_run.sh). The stack's `stack.stopping` came 71 s after the SIGINT, and its play_launch group
(its own process group, not the runner's) was still up after `stack.stop`, until 139 stopped it
by hand. The runner saw exit status 130, not the 137 of a SIGKILL, and did not log which of its
later signals it sent; which one ended the foreground process is not known.

## The cause

A command started with `&` in a non-interactive shell has SIGINT ignored, and an ignored signal
stays ignored across exec and into every child (measured on 243: `SigIgn` with bit 2 set, and
Python reports `Handlers.SIG_IGN`, so it installs no KeyboardInterrupt). Three consequences in
`stack_cli.run_foreground`:

1. Its stop path ran on SIGTERM only: the runner's SIGINT did nothing.
2. The launch it starts inherited SIGINT ignored, so the SIGINT it sends the launch group first
   reaches only the nodes that set their own handler (the keeper's `stack.py` already resets its
   own children's signals for this reason, roadmap 079 step 3; this path did not).
3. The launch runs in a session of its own and had no death signal: a SIGKILL of the foreground
   process during its stop sequence leaves the launch running.

## The fix (foreground path)

`run_foreground` sets its SIGINT and SIGTERM handlers whatever it inherited, and starts the
launch with `stack._child_with_death_signal` (SIGINT, SIGTERM and SIGQUIT at their defaults, and
SIGTERM when the foreground process dies). Tests (`test_foreground_stop.py`, real processes, CPU
only), each failing before: SIGINT stops a foreground stack started with SIGINT ignored (exit
130, the launch gone); the launch starts with SIGINT at its default; the launch ends when the
foreground process is killed.

## Still open

The keeper checks its stop flag between steps of its loop, and a step can block: a pilot's
readiness check runs for up to 60 s. That bounds how late `stack.stopping` can come after the
signal reaches the keeper. It is the next step, with its own test.
