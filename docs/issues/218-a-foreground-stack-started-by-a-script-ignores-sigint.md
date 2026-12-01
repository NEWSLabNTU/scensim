# 218: a foreground stack started by a script ignores SIGINT, and its launch can outlive it

**Status:** fixed (243, number from 133, 2026-11-30): the foreground path (part 1) and the keeper's
readiness check (part 2), below. **Severity:** medium. A script that starts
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

## Part 2: the keeper's stop does not wait for a readiness check

The keeper checks its stop flag between the steps of its loop, and a pilot's readiness check
ran as one blocking call of up to 60 s: a stop that came during it waited. On a CPU-only stack
with two pilots whose checks run 30 s, `keep()` returned 28.7 s after its SIGINT (the test below,
before the fix); 139's `stack.stopping` came 41 s after the signal reached the keeper.

`check_ready` now takes a `stop` callable, which the keeper passes (`stop["now"]`). It runs the
check in a session of its own and looks at the stop every 0.1 s; once it is true it ends the
check's group (SIGINT, then SIGTERM, then SIGKILL, 2 s apart), reaps it, and returns not ready
with the reason "its check was stopped (the stack is stopping)". The timeout ends the check the
same way, where it used to leave the process to `subprocess.run`. Tests, each failing before:
a 30 s check returns within 2 s of the stop and its process is gone and reaped (no zombie);
the keeper with two such pilots logs `stack.stopping` and returns within 5 s of its SIGINT.

**The loop's other blocking calls, and their bounds** (243's audit, 2026-12-01). None of them
was changed; each is bounded, and the long ones are themselves stopping or starting work:

| call | when | bound |
|---|---|---|
| `bridge_serving`, the SSv2 port | until the world server serves | 0.5 s (a connect) |
| `simulator.probe`, an external CARLA's RPC | until it answers | 3 s |
| `set_weather` | once, when the project names weather and the simulator is ready | 20 s |
| `Pilots.restart` | a pilot that did not load its composables (issues 064, 088) | its stop, up to 35 s (SIGINT 20 s, SIGTERM 10 s, SIGKILL 5 s) |
| `switch_map` | a map switch request | the pilots' stop, up to 35 s, then their start |
| the console scans (`timeline`) | every check pass | a file read |

`Pilots.restart` and `switch_map` are left as they are although they can take 35 s: each is a
pilot stop, SIGINT then SIGTERM then SIGKILL to the pilot's group. Cutting one short on the
keeper's stop would leave a pilot half stopped, its group signalled once and not waited for, and
the keeper's own stop path stops every pilot the same way, with the same grace, right after: the
stop would take as long, with a pilot in an unknown state in between. The readiness check is
different: it is a probe, and ending it changes nothing but its answer.
