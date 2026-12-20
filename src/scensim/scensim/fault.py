"""scensim.fault: a sensor or actuator fault from a scenario (scensim #198,
docs/design/sensor-faults.md; scensim #196, docs/design/actuator-faults.md).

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

An actuator fault (#196) goes the same way: the command keeps the protocol's name, its
`sensor` is the fault's target and its `value` the kind's parameter (the line's, or the kind's
default), NaN for a kind without one, which the protocol writes as null.

A run gives SSv2 `SCENSIM_RELAY` (the stack's relay) and `SCENSIM_RUN_ID` (`ssv2_env`); a
fault's id is the run's id and a suffix of its own.
"""
import json
import math
import os
import sys
import uuid

# the line's grammar is scensim_sampler's, shared with the batch (scensim_batch's storyboard)
from scensim_sampler.fault_line import KEYS, KINDS, FaultError, parse, substitute  # noqa: F401

TIMEOUT = 5.0   # s, all of it: SSv2's step waits on this command


ATTEMPTS = "scensim_fault.jsonl"   # in the run directory: every scensim.fault call


def ssv2_env(rec: dict, run_id: str, run_dir=None, params=None) -> dict:
    """What a run adds to SSv2's environment for this command (no relay: no SCENSIM_RELAY,
    and scensim.fault says what is missing); `params`, the run's parameter values
    (`run_parameters`), as SCENSIM_FAULT_PARAMS (#253), absent when None."""
    relay = (rec.get("ports") or {}).get("relay")
    return {**({"SCENSIM_RELAY": f"tcp://localhost:{relay}"} if relay else {}),
            "SCENSIM_RUN_ID": str(run_id),
            **({"SCENSIM_RUN_DIR": str(run_dir)} if run_dir is not None else {}),
            **({"SCENSIM_FAULT_PARAMS": json.dumps(params)} if params is not None else {})}


def run_parameters(scenario, overrides=None, distribution=False):
    """The run's parameter values for a fault line's `key=$name` words (#253): the scenario's
    ParameterDeclarations, with the run's overrides (`--param`, a suite's) applied, as strings;
    None for a distribution, whose values SSv2 picks, or a scenario that cannot be read."""
    if distribution:
        return None
    import xml.etree.ElementTree as ET   # noqa: PLC0415
    try:
        root = ET.parse(str(scenario)).getroot()
    except (OSError, ET.ParseError):
        return None
    out = {d.get("name"): d.get("value", "") for d in root.iter("ParameterDeclaration")
           if d.get("name")}
    out.update({k: str(v) for k, v in (overrides or {}).items()})
    return out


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


def _words(argv) -> dict:
    """What a refused line's words say, as far as they say it (#251): its kind, entity, sensor
    or target and duration, "" (None for the duration: JSON has no NaN) where they say nothing
    usable."""
    kv = dict(w.split("=", 1) for w in argv[1:] if "=" in w)
    try:
        duration = float(kv["duration"])
    except (KeyError, ValueError):
        duration = None
    if duration is not None and not math.isfinite(duration):
        duration = None
    return {"kind": argv[0] if argv else "", "entity": kv.get("entity", ""),
            "sensor": kv.get("target", kv.get("sensor", "")), "duration_s": duration,
            "value": None}


def ledger_entities(tried) -> list:
    """The entities to ask the relay's ledger about: those of the calls that reached it, not
    those of a line the parser refused (#251), which may name no entity, or one with no agent."""
    return [t["entity"] for t in tried if t.get("exit") != 2 and t.get("entity")]


def _value(v):
    """A record's value: a finite number, else None (JSON has no NaN)."""
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return None
    return v


def check(tried, kept) -> tuple:
    """``(result.json's faults, why the run is an error run or None)``: each of the run's
    scensim.fault calls (`tried`) as the relay kept it (`kept`); a refused one, or one the
    relay never saw, is a ``fault_refused`` error run: the scenario did not happen as written.

    Every entry has `value` and `approximation` (scensim #196): an actuator fault's value as
    the vehicle side ran it (its done record's, which the relay keeps) or as it was asked, and
    the simulator's approximation where the vehicle side names one (acb); null otherwise, a
    sensor fault's both, and a value that is not a finite number."""
    if not tried:
        return None, None
    from scensim import results   # noqa: PLC0415
    by_id = {f["id"]: f for f in kept}
    block, bad = [], []
    for t in tried:
        f = by_id.get(t["id"])
        if f is None and t.get("exit") == 2:   # #251: its line was refused
            f = {k: t[k] for k in ("id", "kind", "sensor", "duration_s")}
            f.update(status="refused", reason=f"its line was refused: {t.get('message')}")
            bad.append(f"{t['id']} ({t['kind'] or 'no kind'} on {t['entity'] or 'no entity'}'s "
                       f"{t['sensor'] or 'nothing'}): its line was refused: {t.get('message')}")
        elif f is None:
            f = {k: t[k] for k in ("id", "kind", "sensor", "duration_s")}
            f.update(status="refused", reason="it never reached the relay: "
                     + (t.get("message") or f"scensim.fault exited {t.get('exit')}"))
            bad.append(f"{t['id']} on {t['entity']}'s {t['sensor']}: never reached the relay "
                       f"({t.get('message') or 'no message'})")
        elif f.get("status") != "applied":
            bad.append(f"{t['id']} on {t['entity']}'s {t['sensor']}: {f.get('reason')}")
        f = dict(f)
        f["value"] = _value(f["value"] if "value" in f else t.get("value"))
        a = f.get("approximation")
        f["approximation"] = a if isinstance(a, str) else None
        block.append({**f, "entity": t["entity"]})
    if not bad:
        return block, None
    return block, results.Infra("fault_refused", f"{len(bad)} of the scenario's "
                                f"{len(tried)} fault(s) did not happen: "
                                + "; ".join(bad))


def _commander(relay, name, timeout):
    from scensim_agent.commander import Commander   # noqa: PLC0415 (ROS-free, but a dep)
    return Commander(relay, name, timeout=timeout)


def main(argv=None, env=None, commander=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    env = os.environ if env is None else env
    words = argv
    try:
        raw = env.get("SCENSIM_FAULT_PARAMS")
        words = substitute(argv, json.loads(raw) if raw else None)
        f = parse(words)
    except (FaultError, ValueError) as e:
        print(f"scensim.fault: {e}", file=sys.stderr)
        # #251: the run must see it, or it goes on as if the fault had happened. #362: in the
        # words the line resolved to, or as written when its parameters did not resolve
        _attempt(env, {**_words(words), "id": f"{env.get('SCENSIM_RUN_ID', '')}-"
                       f"{uuid.uuid4().hex[:8]}", "exit": 2, "message": str(e)})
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
                              kind=f["kind"], sensor=f["sensor"], duration_s=f["duration_s"],
                              value=math.nan if f["value"] is None else f["value"])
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
