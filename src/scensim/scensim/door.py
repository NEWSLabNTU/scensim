"""scensim.door: open or close a car's door from a scenario (scensim #387).

SSv2 runs a CustomCommandAction whose type is not one of its own as a command, its content
split on whitespace for arguments, and waits for it (`fork_exec`):

    <CustomCommandAction type="scensim.door">parked FL open</CustomCommandAction>

This is that command: `<entity> <door> <open|close>`, the door FL, FR, RL, RR or ALL. It calls
the bridge's `~/set_door` (scensim_interfaces/srv/SetDoor), which sends the world protocol's
SetDoor for the entity, and exits when the world server has answered. SSv2 waits for it, so the
door moves from the next tick, on the same frame on every repeat. 0: applied; 1: not applied
(the result and why on stderr); 2: a line it cannot read or no bridge to ask.

SSv2 ignores the exit status. So every call is appended to the run directory's
`scensim_door.jsonl` (`SCENSIM_RUN_DIR`, which `scensim run` gives SSv2), and the run reads them
(`check`): its result.json's `doors`, one entry per call with the simulation time, the entity,
the door and the result, and a call that was not applied makes it a `door_refused` error run,
since the scenario did not happen as written.

An open door is a collision body and lidar sees it, but the car's bounding box does not grow:
a car's collision sensor reports hitting it, SSv2's collision condition does not.
"""
import json
import os
import sys
import time

SERVICE = "/scenario_world_bridge/set_door"
ATTEMPTS = "scensim_door.jsonl"   # in the run directory: every scensim.door call
DOORS = ("FL", "FR", "RL", "RR", "ALL")
ACTIONS = {"open": True, "close": False}
APPLIED = "APPLIED"
WAIT = 5.0      # s for the bridge's service to appear
TIMEOUT = 10.0  # s for its answer (SSv2's step waits on this command)


class DoorError(ValueError):
    pass


def parse(words) -> dict:
    """``{entity, door, open}`` from the line's words, or DoorError naming what is wrong."""
    words = list(words)
    if len(words) != 3:
        raise DoorError(f"want '<entity> <{'|'.join(DOORS)}> <open|close>', got {words!r}")
    entity, door, action = words
    if door.upper() not in DOORS:
        raise DoorError(f"no door named {door!r}: {', '.join(DOORS)}")
    if action.lower() not in ACTIONS:
        raise DoorError(f"{action!r} is neither open nor close")
    return {"entity": entity, "door": door.upper(), "open": ACTIONS[action.lower()]}


def _attempt(env, record):
    d = env.get("SCENSIM_RUN_DIR")
    if not d:
        return
    try:
        with open(os.path.join(d, ATTEMPTS), "a") as out:
            out.write(json.dumps(record) + "\n")
    except OSError as e:
        print(f"scensim.door: {d}/{ATTEMPTS}: {e}", file=sys.stderr)


def attempts(run_dir) -> list:
    """The run's scensim.door calls, in order."""
    try:
        text = open(os.path.join(str(run_dir), ATTEMPTS)).read()
    except OSError:
        return []
    return [json.loads(line) for line in text.splitlines() if line.strip()]


def check(tried) -> tuple:
    """``(result.json's doors, why the run is an error run or None)``: each call as it was
    answered; one that was not applied (refused, unsupported, its line unreadable or no bridge)
    is a ``door_refused`` error run."""
    if not tried:
        return None, None
    from scensim import results   # noqa: PLC0415
    block, bad = [], []
    for t in tried:
        entry = {k: t.get(k) for k in ("sim_time", "entity", "door", "open", "result", "detail")}
        block.append(entry)
        if t.get("result") != APPLIED:
            what = (f"{t.get('entity') or 'no entity'} {t.get('door') or 'no door'} "
                    f"{'open' if t.get('open') else 'close'}")
            bad.append(f"{what}: {t.get('result')} ({t.get('detail') or 'no detail'})")
    if not bad:
        return block, None
    return block, results.Infra("door_refused", f"{len(bad)} of the scenario's {len(tried)} "
                                "door command(s) did not happen: " + "; ".join(bad))


def call(entity: str, door: str, open_: bool, wait: float = WAIT, timeout: float = TIMEOUT):
    """``(result, detail, sim_time)``: the bridge's answer; ``("NO_BRIDGE", why, None)`` when
    it was not reached."""
    try:
        import rclpy   # noqa: PLC0415
        from scensim_interfaces.srv import SetDoor   # noqa: PLC0415
    except ImportError as e:
        return "NO_BRIDGE", f"cannot call {SERVICE}: {e} (ROS and scensim not sourced?)", None
    rclpy.init(args=None)
    node = rclpy.create_node("scensim_door")
    try:
        client = node.create_client(SetDoor, SERVICE)
        if not client.wait_for_service(timeout_sec=wait):
            return ("NO_BRIDGE", f"no {SERVICE} within {wait:.0f} s (the bridge is not up, or "
                    "not in this ROS domain)", None)
        future = client.call_async(SetDoor.Request(entity=entity, door=door, open=open_))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            return "NO_BRIDGE", f"{SERVICE} did not answer within {timeout:.0f} s", None
        r = future.result()
        return str(r.result), str(r.detail), float(r.sim_time)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None, env=None, caller=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    env = os.environ if env is None else env
    try:
        d = parse(argv)
    except DoorError as e:
        print(f"scensim.door: {e}", file=sys.stderr)
        _attempt(env, {"entity": argv[0] if argv else "", "door": "", "open": None,
                       "result": "UNREADABLE", "detail": str(e), "sim_time": None,
                       "t_wall": time.time(), "exit": 2})
        return 2
    result, detail, sim_time = (caller or call)(d["entity"], d["door"], d["open"])
    code = 0 if result == APPLIED else 2 if result == "NO_BRIDGE" else 1
    _attempt(env, {**d, "result": result, "detail": detail, "sim_time": sim_time,
                   "t_wall": time.time(), "exit": code})
    what = f"{d['entity']} {d['door']} {'open' if d['open'] else 'close'}"
    if code:
        print(f"scensim.door: {what}: {result}: {detail}", file=sys.stderr)
    else:
        print(f"scensim.door: {what}: applied at {sim_time:.3f} s")
    return code


if __name__ == "__main__":
    sys.exit(main())
