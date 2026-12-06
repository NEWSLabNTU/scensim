"""scensim.fault: a sensor fault from a scenario (scensim #198, docs/design/sensor-faults.md).

SSv2 runs a CustomCommandAction whose type is not one of its own as a command, its content
split on whitespace for arguments, and waits for it (`fork_exec`):

    <CustomCommandAction type="scensim.fault">
      sensor_dropout entity=ego sensor=top duration=1.5
    </CustomCommandAction>

This is that command. It sends `sensor_fault` for the entity through the agent relay, as a
commander, and exits when the vehicle side has answered: in lockstep the world does not step
meanwhile, so the fault starts at the same frame on every repeat. 0: applied; 1: refused (the
reason on stderr); 2: a line it cannot read or no run around it. Whatever happens, the relay
keeps the fault in its ledger and the run reads it (`scensim run`'s `faults`); SSv2 itself
ignores the exit status.

A run gives SSv2 `SCENSIM_RELAY` (the stack's relay) and `SCENSIM_RUN_ID` (`ssv2_env`); a
fault's id is the run's id and a suffix of its own.
"""
import json
import math
import os
import sys
import uuid

KINDS = ("sensor_dropout",)
KEYS = ("entity", "sensor", "duration")
TIMEOUT = 5.0   # s, all of it: SSv2's step waits on this command


class FaultError(ValueError):
    pass


def parse(argv) -> dict:
    """``{kind, entity, sensor, duration_s}`` from the action's words."""
    if not argv:
        raise FaultError("a fault kind first (sensor_dropout), then entity=, sensor=, "
                         "duration=")
    kind, words = argv[0], argv[1:]
    if kind not in KINDS:
        raise FaultError(f"fault kind {kind!r}: scensim.fault has {', '.join(KINDS)}")
    got = {}
    for w in words:
        key, eq, value = w.partition("=")
        if not eq or not key or not value:
            raise FaultError(f"{w!r}: each argument is key=value, with no spaces in it")
        if key not in KEYS:
            raise FaultError(f"{key!r}: not an argument of {kind} ({', '.join(KEYS)})")
        got[key] = value
    for key in KEYS:
        if key not in got:
            raise FaultError(f"{kind} needs {key}=")
    try:
        duration = float(got["duration"])
    except ValueError:
        raise FaultError(f"duration={got['duration']!r}: seconds of sim time") from None
    if not (math.isfinite(duration) and duration > 0):
        raise FaultError(f"duration={got['duration']}: a positive number of seconds")
    return {"kind": kind, "entity": got["entity"], "sensor": got["sensor"],
            "duration_s": duration}


ATTEMPTS = "scensim_fault.jsonl"   # in the run directory: every scensim.fault call


def ssv2_env(rec: dict, run_id: str, run_dir=None) -> dict:
    """What a run adds to SSv2's environment for this command (no relay: no SCENSIM_RELAY,
    and scensim.fault says what is missing)."""
    relay = (rec.get("ports") or {}).get("relay")
    return {**({"SCENSIM_RELAY": f"tcp://localhost:{relay}"} if relay else {}),
            "SCENSIM_RUN_ID": str(run_id),
            **({"SCENSIM_RUN_DIR": str(run_dir)} if run_dir is not None else {})}


def _attempt(env, record):
    d = env.get("SCENSIM_RUN_DIR")
    if not d:
        return
    try:
        with open(os.path.join(d, ATTEMPTS), "a") as out:
            out.write(json.dumps(record) + "\n")
    except OSError as e:
        print(f"scensim.fault: {d}/{ATTEMPTS}: {e}", file=sys.stderr)


def attempts(run_dir) -> list:
    """The run's scensim.fault calls, in order."""
    try:
        text = open(os.path.join(str(run_dir), ATTEMPTS)).read()
    except OSError:
        return []
    return [json.loads(line) for line in text.splitlines() if line.strip()]


def ledger(rec: dict, entities, run_id: str) -> list:
    """The relay's ledger of this run's faults (ids `<run_id>-...`), for `entities`."""
    try:
        from scensim_agent.commander import Commander, CommanderError   # noqa: PLC0415
    except ImportError:
        return []
    out = []
    try:
        with Commander(f"tcp://localhost:{rec['ports']['relay']}", "scensim-run",
                       timeout=3.0) as c:
            for e in sorted(set(entities)):
                reply = c.query(e)
                for f in (reply or {}).get("sensor_faults") or []:
                    if str(f.get("id", "")).startswith(f"{run_id}-"):
                        out.append({**f, "entity": e})
    except (CommanderError, OSError, KeyError):
        return out
    return out


def check(tried, kept) -> tuple:
    """``(result.json's faults, why the run is an error run or None)``: each of the run's
    scensim.fault calls (`tried`) as the relay kept it (`kept`); a refused one, or one the
    relay never saw, is a ``fault_refused`` error run: the scenario did not happen as written."""
    if not tried:
        return None, None
    from scensim import results   # noqa: PLC0415
    by_id = {f["id"]: f for f in kept}
    block, bad = [], []
    for t in tried:
        f = by_id.get(t["id"])
        if f is None:
            f = {k: t[k] for k in ("id", "kind", "sensor", "duration_s")}
            f.update(status="refused", reason="it never reached the relay: "
                     + (t.get("message") or f"scensim.fault exited {t.get('exit')}"))
            bad.append(f"{t['id']} on {t['entity']}'s {t['sensor']}: never reached the relay "
                       f"({t.get('message') or 'no message'})")
        elif f.get("status") != "applied":
            bad.append(f"{t['id']} on {t['entity']}'s {t['sensor']}: {f.get('reason')}")
        block.append({**f, "entity": t["entity"]})
    if not bad:
        return block, None
    return block, results.Infra("fault_refused", f"{len(bad)} of the scenario's "
                                f"{len(tried)} sensor fault(s) did not happen: "
                                + "; ".join(bad))


def _commander(relay, name, timeout):
    from scensim_agent.commander import Commander   # noqa: PLC0415 (ROS-free, but a dep)
    return Commander(relay, name, timeout=timeout)


def main(argv=None, env=None, commander=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    env = os.environ if env is None else env
    try:
        f = parse(argv)
    except FaultError as e:
        print(f"scensim.fault: {e}", file=sys.stderr)
        return 2
    relay, run_id = env.get("SCENSIM_RELAY"), env.get("SCENSIM_RUN_ID")
    if not relay or not run_id:
        print("scensim.fault: no SCENSIM_RELAY or SCENSIM_RUN_ID: scensim.fault runs from a "
              "scenario under `scensim run`, which sets them", file=sys.stderr)
        return 2
    fault_id = f"{run_id}-{uuid.uuid4().hex[:8]}"
    record = {"id": fault_id, **f}
    try:
        with (commander or _commander)(relay, "scensim.fault", TIMEOUT) as c:
            reply = c.command(f["entity"], "sensor_fault", timeout=TIMEOUT - 1.0, id=fault_id,
                              kind=f["kind"], sensor=f["sensor"], duration_s=f["duration_s"])
    except Exception as e:   # noqa: BLE001 - whatever it is, SSv2 must go on; the run sees it
        why = f"the relay at {relay}: {e}"
        print(f"scensim.fault: {fault_id}: {why}", file=sys.stderr)
        _attempt(env, {**record, "exit": 1, "message": why})
        return 1
    if reply.get("status") != "OK":
        print(f"scensim.fault: {fault_id} refused: {reply.get('message', '')}", file=sys.stderr)
        _attempt(env, {**record, "exit": 1, "message": reply.get("message", "")})
        return 1
    _attempt(env, {**record, "exit": 0, "message": reply.get("message", "")})
    print(f"scensim.fault: {fault_id} {f['kind']} on {f['entity']}'s {f['sensor']} for "
          f"{f['duration_s']} s: {reply.get('message', '')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
