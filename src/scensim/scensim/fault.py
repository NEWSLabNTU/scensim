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


def ssv2_env(rec: dict, run_id: str) -> dict:
    """What a run adds to SSv2's environment for this command (no relay: the run id only,
    and scensim.fault says what is missing)."""
    relay = (rec.get("ports") or {}).get("relay")
    return {**({"SCENSIM_RELAY": f"tcp://localhost:{relay}"} if relay else {}),
            "SCENSIM_RUN_ID": str(run_id)}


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
    try:
        with (commander or _commander)(relay, "scensim.fault", TIMEOUT) as c:
            reply = c.command(f["entity"], "sensor_fault", timeout=TIMEOUT - 1.0, id=fault_id,
                              kind=f["kind"], sensor=f["sensor"], duration_s=f["duration_s"])
    except Exception as e:   # noqa: BLE001 - whatever it is, SSv2 must go on; the run sees it
        print(f"scensim.fault: {fault_id}: the relay at {relay}: {e}", file=sys.stderr)
        return 1
    if reply.get("status") != "OK":
        print(f"scensim.fault: {fault_id} refused: {reply.get('message', '')}", file=sys.stderr)
        return 1
    print(f"scensim.fault: {fault_id} {f['kind']} on {f['entity']}'s {f['sensor']} for "
          f"{f['duration_s']} s: {reply.get('message', '')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
