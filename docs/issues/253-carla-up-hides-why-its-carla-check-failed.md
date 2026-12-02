# 253: carla_up.sh hides why its CARLA check failed

**Status:** fixed 2026-12-02 (243, assigned by 133; found and written up by 241): the
check's line is kept, only "no answer" starts CARLA, and the check runs with the server's
client. **Severity:** medium. On a host whose
system python3 has no `carla` module, `carla_up.sh` takes a running CARLA for a missing one: it
says it is starting CARLA, and the user waits up to `CARLA_READY_TIMEOUT` (300 s) for a reason
the check knew at once. **Found:** 2026-12-02, by rtss laptop, in the RTSS demo's first
two-host attempt (scensim v0.2.1 72939722), reported through NXP 175.

## What is seen

The demo's first attempt stopped in `carla_up.sh`'s `carla_ok`. rtss laptop found the cause by
hand: `carla_health.py` needs `import carla` in the system python3, and the laptop had none. It
installed the CARLA 0.9.16 cp310 wheel with `pip install --user`.

## Cause

`scripts/carla_up.sh` (main cd5c4d59, lines 35 to 53):

```bash
carla_ok() { "$here/src/autoware_carla_bridge/scripts/carla_health.py" \
    --port "$carla_port" > /dev/null 2>&1; }
```

`carla_health.py` (acb 253b8f7) runs under its shebang, `/usr/bin/env python3`, and says why
it fails: `[carla-health] cannot import the carla module: ...` when the client is missing, `no
answer from host:port` when CARLA is down. `carla_ok` discards both and keeps only the exit
status, so the two read the same. On a failure `carla_up.sh` checks the `carla-run-<port>` unit
and, when it is not active, runs `just carla-start`, then polls `carla_ok` until the timeout.
With a CARLA already serving the port but no client, that is a second CARLA start on a held port
(CLAUDE.md: "a new instance on a held port crashes"), and then a 300 s wait that ends in "CARLA
did not serve RPC".

scensim's own stack has the client problem solved (`simulator.python_client`, roadmap 083: the
server's own client unpacked and put first on `PYTHONPATH` as `SCENSIM_CARLA_PYTHON`); the
developer path's `carla_up.sh` does not use it.

## Fix (proposed, for 133)

1. Tests first: with a stub `carla_health.py` that prints the import message and exits 1,
   `carla_up.sh` must stop at once with that line, start nothing (a stub `just` records its
   calls), and not wait.
2. `carla_ok` keeps the check's last line. An import failure is refused with it and the fix
   (install the server's wheel, or `SCENSIM_CARLA_PYTHON`); only "no answer" leads to starting
   CARLA.
3. The check runs with the server's client when one is known (the same lookup as
   `simulator.python_client`), so a host needs no `carla` in its system python3.

## Fix (243, 2026-12-02)

As proposed, in that order. `scripts/test_carla_up.py` runs the real `carla_up.sh` in a scratch
tree whose `carla_health.py`, `stack_up.bash`, `just`, `systemctl` and `python3` are stubs that
record their calls, no CARLA: on main 5 of its 6 tests failed (the script started CARLA and
waited out the timeout, the check's line discarded), and all pass with the fix.

- `carla_check` keeps the check's last line and tells three verdicts apart: healthy, "no
  answer" (CARLA is not up: the only case that starts it), and anything else, refused at once
  with the line: a missing `carla` module, with the fix (the server's wheel, or
  `SCENSIM_CARLA_PYTHON`), and a CARLA that answers but is unfit, with "restart it" (a second
  start on its port would crash). After a start, an import failure is refused at once too, and
  the timeout's message names the last line.
- The check runs with the server's own client: `SCENSIM_CARLA_PYTHON` when set, else
  `python3 -m scensim.simulator client --root $CARLA_DIR` (new: `client_for_root`, the same
  lookup as `simulator.python_client`, the version read from the package), first on its
  `PYTHONPATH`; nothing when this python3's client is that release.
