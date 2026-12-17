"""The agent protocol (I3): newline-delimited JSON over plain TCP.

Spec: docs/design/user-workflow.md, "The agent protocol (I3)" and "Protocol v2". This
module is the executable form of those sections and depends on nothing but the standard
library. The relay and every scensim_agent agent import it from here.

Every message is one JSON object on one line, UTF-8, terminated by "\\n", and carries
"v" and "type". Versions 1 and 2 are understood; v2 is v1 plus the `reset`, `episode_end`,
`restart` and `story_start` commands. A connection speaks the version of its `register` message, and a
receiver answers a version it does not know, or a v2 message on a v1 connection, with an
"error" naming the reason and closes.
"""

import json
import math
import sys

VERSION = 2
VERSIONS = (1, 2)  # understood; a connection speaks the version its register carried

# -- message types -------------------------------------------------------------------
REGISTER = "register"  # agent -> relay, first message on a connection
REGISTERED = "registered"  # relay -> agent, answer to register
ERROR = "error"  # either way; the sender closes the connection after it
COMMAND = "command"  # relay -> agent
REPLY = "reply"  # agent -> relay, answer to a command (same id)
STATE = "state"  # agent -> relay, on change and periodically
HEARTBEAT = "heartbeat"  # either way, when nothing else was sent for HEARTBEAT_PERIOD
# Commanders (a simulator adapter driving an "agent"-controlled entity): register with
# role "commander", then ask the relay to command an entity's agent or report its state.
COMMAND_FOR = "command_for"  # commander -> relay; answered with reply (+ state)
QUERY = "query"  # commander -> relay; answered with reply (+ state)

MESSAGE_TYPES = (REGISTER, REGISTERED, ERROR, COMMAND, REPLY, STATE, HEARTBEAT,
                 COMMAND_FOR, QUERY)

# -- roles (register.role) -------------------------------------------------------------
ROLE_AGENT = "agent"  # the default: drives the vehicle registered as `entity`
ROLE_COMMANDER = "commander"  # commands agents by entity name; no entity of its own
# v2: restarts an entity's autopilot for the relay (`scensim-agent supervise`); registers with
# the entity's name, answers `restart`, heartbeats like an agent, and sends no state.
ROLE_SUPERVISOR = "supervisor"
ROLES = (ROLE_AGENT, ROLE_COMMANDER, ROLE_SUPERVISOR)

# Each side sends something at least this often, and treats a peer that sent nothing for
# PEER_TIMEOUT as gone.
HEARTBEAT_PERIOD = 1.0
PEER_TIMEOUT = 3.0

def speed_limit(mps):
    """A speed limit as an agent takes it: m/s, or None for no limit.

    SSv2 sends DBL_MAX for "no limit" (a controller without maxSpeed, scensim #323), and
    passing that on as a number made it a limit nothing ever reaches. DBL_MAX and a
    non-finite value are no limit."""
    if mps is None:
        return None
    mps = float(mps)
    return mps if math.isfinite(mps) and mps < sys.float_info.max else None


# -- commands (relay -> agent) -------------------------------------------------------
SET_GOAL = "set_goal"
CLEAR_GOAL = "clear_goal"
SET_SPEED_LIMIT = "set_speed_limit"
STOP = "stop"
TELEPORTED = "teleported"
COOPERATE = "cooperate"  # optional (RTC)
COOPERATE_AUTO = "cooperate_auto"  # optional (RTC)
# v2 (roadmap 030)
RESET = "reset"  # capability: a scenario boundary, instead of stop + clear_goal + teleported
EPISODE_END = "episode_end"  # an event: the scenario's verdict
RESTART = "restart"  # capability: restart the autopilot in place, then re-register
# scensim #198: a sensor fault for the entity's vehicle side (capability; reply OK with its
# window as JSON, FAILED with the reason); an ended one rides in the state, sensor_faults_done.
# scensim #196: an actuator fault too, its target in `sensor` and its parameter in `value` (a
# finite number, or null or absent for none); its done record may add `value` and
# `approximation`
SENSOR_FAULT = "sensor_fault"
# scensim #201 item 3: the frame on which SSv2 started its storyboard, from the bridge (an
# event, like episode_end). A lockstep pilot holds a goal it took before it until that frame
# plus `frames`, so the goal takes effect on a frame named from the story's start, not on
# whichever frame its message reached. Sent only to an agent that offers it.
STORY_START = "story_start"
# A capability, not a command: the agent applies relay commands on named frames (lockstep).
# A lockstep agent (register's `lockstep`) must offer it and story_start, or is refused.
AT_FRAME = "at_frame"

REQUIRED_COMMANDS = (SET_GOAL, CLEAR_GOAL, SET_SPEED_LIMIT, STOP, TELEPORTED)
OPTIONAL_COMMANDS = (COOPERATE, COOPERATE_AUTO, SENSOR_FAULT)
V2_COMMANDS = (RESET, EPISODE_END, RESTART, STORY_START)
COMMANDS = REQUIRED_COMMANDS + OPTIONAL_COMMANDS + V2_COMMANDS

# -- reply status ---------------------------------------------------------------------
OK = "OK"
FAILED = "FAILED"
UNSUPPORTED = "UNSUPPORTED"
REPLY_STATUSES = (OK, FAILED, UNSUPPORTED)

# -- state ----------------------------------------------------------------------------
UNAVAILABLE = "UNAVAILABLE"
INITIALIZING = "INITIALIZING"
IDLE = "IDLE"
PLANNING = "PLANNING"
READY = "READY"
DRIVING = "DRIVING"
ARRIVED = "ARRIVED"
STOPPED = "STOPPED"
PHASES = (UNAVAILABLE, INITIALIZING, IDLE, PLANNING, READY, DRIVING, ARRIVED, STOPPED)

FAULT_NONE = "NONE"
MINIMAL_RISK_MANEUVER = "MINIMAL_RISK_MANEUVER"
EMERGENCY = "EMERGENCY"
FAULTS = (FAULT_NONE, MINIMAL_RISK_MANEUVER, EMERGENCY)

# How far a minimal-risk maneuver has got. Optional; OPERATING when absent.
OPERATING = "OPERATING"
SUCCEEDED = "SUCCEEDED"
FAULT_PROGRESSES = (OPERATING, SUCCEEDED, FAILED)

INDICATORS_NONE = "NONE"
LEFT = "LEFT"
RIGHT = "RIGHT"
HAZARD = "HAZARD"
TURN_INDICATORS = (INDICATORS_NONE, LEFT, RIGHT, HAZARD)

POSE_KEYS = ("x", "y", "z", "qx", "qy", "qz", "qw")


class ProtocolError(ValueError):
    """A message that does not follow the schema."""


def _finite_or_none(value):
    """JSON has no NaN or infinity: encode a non-finite number as null."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _finite_or_none(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_or_none(v) for v in value]
    return value


def encode(message: dict, version: int = VERSION) -> bytes:
    """One message as one line, in `version` (the connection's). Adds "v"."""
    if message.get("type") not in MESSAGE_TYPES:
        raise ProtocolError(f"unknown message type {message.get('type')!r}")
    if version not in VERSIONS:
        raise ProtocolError(f"protocol version {version!r} not in {VERSIONS}")
    if version < 2 and message.get("command") in V2_COMMANDS:
        raise ProtocolError(f"{message['command']} needs protocol version 2")
    if version < 2 and message.get("role") == ROLE_SUPERVISOR:
        raise ProtocolError("the supervisor role needs protocol version 2")
    body = dict(message)
    body["v"] = version
    return (json.dumps(_finite_or_none(body), allow_nan=False, separators=(",", ":"))
            + "\n").encode("utf-8")


def decode(line) -> dict:
    """One line to a validated message. Raises ProtocolError."""
    if isinstance(line, bytes):
        try:
            line = line.decode("utf-8")
        except UnicodeDecodeError as e:
            raise ProtocolError(f"not UTF-8: {e}") from e
    try:
        message = json.loads(line)
    except json.JSONDecodeError as e:
        raise ProtocolError(f"not JSON: {e}") from e
    if not isinstance(message, dict):
        raise ProtocolError("a message is a JSON object")
    if message.get("v") not in VERSIONS:
        raise ProtocolError(f"protocol version {message.get('v')!r}, expected one of "
                            f"{VERSIONS}")
    validate(message)
    if message["v"] < 2 and message.get("command") in V2_COMMANDS:
        raise ProtocolError(f"{message['command']} needs protocol version 2")
    return message


def _require(message, key, types):
    if key not in message:
        raise ProtocolError(f"{message.get('type')}: missing {key!r}")
    if not isinstance(message[key], types):
        raise ProtocolError(f"{message.get('type')}: {key!r} has the wrong type")
    return message[key]


def _one_of(message, key, allowed, optional=False):
    if optional and message.get(key) is None:
        return
    value = _require(message, key, str)
    if value not in allowed:
        raise ProtocolError(f"{message.get('type')}: {key}={value!r} not in {allowed}")


def validate_pose(pose, where="pose"):
    if not isinstance(pose, dict):
        raise ProtocolError(f"{where}: a pose is an object")
    for key in POSE_KEYS:
        if not isinstance(pose.get(key), (int, float)) or isinstance(pose.get(key), bool):
            raise ProtocolError(f"{where}: {key!r} must be a number")


def validate(message: dict) -> None:
    kind = message.get("type")
    if kind not in MESSAGE_TYPES:
        raise ProtocolError(f"unknown message type {kind!r}")
    if kind == REGISTER:
        role = message.get("role", ROLE_AGENT)
        if role not in ROLES:
            raise ProtocolError(f"register: role={role!r} not in {ROLES}")
        if role in (ROLE_AGENT, ROLE_SUPERVISOR) and not _require(message, "entity", str):
            raise ProtocolError("register: empty entity")
        caps = message.get("capabilities", [])
        if not isinstance(caps, list) or not all(isinstance(c, str) for c in caps):
            raise ProtocolError("register: capabilities is a list of command names")
        if not isinstance(message.get("spec_hash", ""), str):
            raise ProtocolError("register: spec_hash is a string")
        if not isinstance(message.get("lockstep", False), bool):
            raise ProtocolError("register: lockstep is a boolean")
    elif kind == REGISTERED:
        _require(message, "entity", str)
    elif kind == ERROR:
        _require(message, "reason", str)
    elif kind == COMMAND:
        _require(message, "id", int)
        _one_of(message, "command", COMMANDS)
        args = message.get("args", {})
        if not isinstance(args, dict):
            raise ProtocolError("command: args is an object")
        _validate_args(message["command"], args)
    elif kind == REPLY:
        _require(message, "id", int)
        _one_of(message, "status", REPLY_STATUSES)
        # Only in replies to a commander: whether an agent is registered under the
        # entity's name, and its latest state.
        if "registered" in message and not isinstance(message["registered"], bool):
            raise ProtocolError("reply: registered is a boolean")
        if "agent" in message and not isinstance(message["agent"], str):
            raise ProtocolError("reply: agent is a string")
        # v2, to commanders: how the entity's last reset went, whether it has a supervisor.
        if message.get("reset") is not None and not isinstance(message["reset"], dict):
            raise ProtocolError("reply: reset is an object")
        if message.get("supervised") is not None and not isinstance(message["supervised"],
                                                                     bool):
            raise ProtocolError("reply: supervised is a boolean")
        if message.get("state") is not None:
            if not isinstance(message["state"], dict):
                raise ProtocolError("reply: state is an object")
            validate({**message["state"], "type": STATE})
    elif kind == COMMAND_FOR:
        _require(message, "id", int)
        if not _require(message, "entity", str):
            raise ProtocolError("command_for: empty entity")
        _one_of(message, "command", COMMANDS)
        args = message.get("args", {})
        if not isinstance(args, dict):
            raise ProtocolError("command_for: args is an object")
        _validate_args(message["command"], args)
        timeout = message.get("timeout")
        if timeout is not None and (not isinstance(timeout, (int, float))
                                    or isinstance(timeout, bool) or timeout <= 0):
            raise ProtocolError("command_for: timeout is a positive number of seconds")
    elif kind == QUERY:
        _require(message, "id", int)
        if not _require(message, "entity", str):
            raise ProtocolError("query: empty entity")
    elif kind == STATE:
        _one_of(message, "phase", PHASES)
        _one_of(message, "fault", FAULTS, optional=True)
        _one_of(message, "fault_progress", FAULT_PROGRESSES, optional=True)
        _one_of(message, "turn_indicators", TURN_INDICATORS, optional=True)
        if message.get("pose") is not None:
            validate_pose(message["pose"], "state.pose")
        caps = message.get("capabilities", [])
        if not isinstance(caps, list):
            raise ProtocolError("state: capabilities is a list")
        rtc = message.get("rtc_status")
        if rtc is not None and not isinstance(rtc, list):
            raise ProtocolError("state: rtc_status is a list")
        done = message.get("sensor_faults_done")
        if done is not None:
            if not isinstance(done, list):
                raise ProtocolError("state: sensor_faults_done is a list")
            for d in done:
                if not (isinstance(d, dict) and isinstance(d.get("id"), str)
                        and isinstance(d.get("sensor"), str)
                        and isinstance(d.get("affected"), int)
                        and not isinstance(d.get("affected"), bool)):
                    raise ProtocolError("state: a sensor_faults_done entry is {id, sensor, "
                                        "affected}")
                if "value" in d and not _value_ok(d["value"]):
                    raise ProtocolError("state: a sensor_faults_done entry's value is a finite "
                                        "number or null")
                if d.get("approximation") is not None and \
                        not isinstance(d["approximation"], str):
                    raise ProtocolError("state: a sensor_faults_done entry's approximation is "
                                        "a string or null")


def _value_ok(v):
    """An actuator fault's value: null, or a finite number (scensim #196)."""
    return v is None or (isinstance(v, (int, float)) and not isinstance(v, bool)
                         and math.isfinite(v))


def _validate_args(command, args):
    if command == SENSOR_FAULT:
        for key in ("id", "kind", "sensor"):
            if not (isinstance(args.get(key), str) and args[key]):
                raise ProtocolError(f"sensor_fault: {key} is a non-empty string")
        d = args.get("duration_s")
        if not isinstance(d, (int, float)) or isinstance(d, bool) or not d > 0 \
                or not math.isfinite(d):
            raise ProtocolError("sensor_fault: duration_s is a positive number of seconds")
        if not _value_ok(args.get("value")):
            raise ProtocolError("sensor_fault: value is a finite number or null (none)")
    if command == SET_GOAL:
        validate_pose(args.get("goal"), "set_goal.goal")
        for i, waypoint in enumerate(args.get("waypoints", [])):
            validate_pose(waypoint, f"set_goal.waypoints[{i}]")
        segments = args.get("segments")
        if segments is not None:
            if not isinstance(segments, list):
                raise ProtocolError("set_goal: segments is a list")
            for segment in segments:
                if not isinstance(segment, dict) or not isinstance(segment.get("id"), int):
                    raise ProtocolError("set_goal: a segment has an integer id")
    elif command == SET_SPEED_LIMIT:
        mps = args.get("mps")
        if mps is not None and (not isinstance(mps, (int, float)) or isinstance(mps, bool)):
            raise ProtocolError("set_speed_limit: mps is a number or null (no limit)")
    elif command == TELEPORTED:
        validate_pose(args.get("pose"), "teleported.pose")
    elif command == RESET:
        validate_pose(args.get("pose"), "reset.pose")
        for key in ("episode", "scenario", "map"):
            if not isinstance(args.get(key, ""), str):
                raise ProtocolError(f"reset: {key!r} is a string")
        if not isinstance(args.get("parameters", {}), dict):
            raise ProtocolError("reset: parameters is an object")
    elif command == EPISODE_END:
        if not isinstance(args.get("episode", ""), str):
            raise ProtocolError("episode_end: 'episode' is a string")
        result = _require(args, "result", dict)
        if not isinstance(result.get("passed"), bool):
            raise ProtocolError("episode_end: result.passed is a boolean")
        failures = result.get("failures", [])
        if not isinstance(failures, list) or not all(isinstance(f, str) for f in failures):
            raise ProtocolError("episode_end: result.failures is a list of strings")
    elif command == STORY_START:
        for key in ("at_ns", "period_ns"):
            value = args.get(key)
            if not isinstance(value, int) or isinstance(value, bool):
                raise ProtocolError(f"story_start: {key} is an integer of nanoseconds")
        if args["period_ns"] <= 0:
            raise ProtocolError("story_start: period_ns is positive")
        frames = args.get("frames", 0)
        if not isinstance(frames, int) or isinstance(frames, bool) or frames < 0:
            raise ProtocolError("story_start: frames is a count of frames, 0 or more")
    elif command == COOPERATE:
        _require(args, "module", str)
        _one_of(args, "command", ("ACTIVATE", "DEACTIVATE"))
    elif command == COOPERATE_AUTO:
        _require(args, "module", str)
        _require(args, "enable", bool)


# -- constructors -----------------------------------------------------------------------

def register(entity, capabilities=(), agent="", spec_hash="", lockstep=False):
    """An agent's registration. `spec_hash`: the vehicle spec its autopilot's vehicle files
    were generated from (sim_vehicle_spec, roadmap 051); sent only when known, and read by
    the scenario bridge, which refuses an ego whose parts disagree. `lockstep`: the agent
    answers the world's frames one by one (scensim #201); sent only when true."""
    message = {"type": REGISTER, "entity": entity, "agent": agent,
               "capabilities": list(capabilities)}
    if spec_hash:
        message["spec_hash"] = spec_hash
    if lockstep:
        message["lockstep"] = True
    return message


def register_commander(agent=""):
    return {"type": REGISTER, "role": ROLE_COMMANDER, "agent": agent}


def register_supervisor(entity, agent=""):
    return {"type": REGISTER, "role": ROLE_SUPERVISOR, "entity": entity, "agent": agent,
            "capabilities": [RESTART]}


def command_for(request_id, entity, name, timeout=None, **args):
    message = {"type": COMMAND_FOR, "id": request_id, "entity": entity, "command": name,
               "args": args}
    if timeout is not None:
        message["timeout"] = timeout
    return message


def query(request_id, entity):
    return {"type": QUERY, "id": request_id, "entity": entity}


def registered(entity):
    return {"type": REGISTERED, "entity": entity}


def error(reason):
    return {"type": ERROR, "reason": reason}


def command(command_id, name, **args):
    return {"type": COMMAND, "id": command_id, "command": name, "args": args}


def reply(command_id, status=OK, message="", state=None, registered=None, reset=None,
          supervised=None, spec_hash=None, lost=None, lost_at=None, sensor_faults=None,
          agent=None):
    body = {"type": REPLY, "id": command_id, "status": status, "message": message}
    if sensor_faults:
        body["sensor_faults"] = sensor_faults   # a query's: the entity's ledger (scensim #198)
    if agent:
        body["agent"] = agent   # a query's: the registered agent's name (issue 202)
    if lost:
        body["lost"] = lost   # a query's: the entity's goal is gone for good (G32)
        if lost_at is not None:
            body["lost_at"] = lost_at   # when (wall time, s)
    if spec_hash:
        body["spec_hash"] = spec_hash
    if registered is not None:
        body["registered"] = registered
    if reset is not None:
        body["reset"] = reset
    if supervised is not None:
        body["supervised"] = supervised
    if state is not None:
        body["state"] = state
    return body


def heartbeat():
    return {"type": HEARTBEAT}


def state(phase, fault=FAULT_NONE, fault_behavior=None, fault_progress=None,
          turn_indicators=None, capabilities=(), detail="", pose=None, rtc_status=None):
    message = {"type": STATE, "phase": phase, "fault": fault,
               "capabilities": list(capabilities), "detail": detail}
    if fault_behavior is not None:
        message["fault_behavior"] = fault_behavior
    if fault_progress is not None:
        message["fault_progress"] = fault_progress
    if turn_indicators is not None:
        message["turn_indicators"] = turn_indicators
    if pose is not None:
        message["pose"] = pose
    if rtc_status is not None:
        message["rtc_status"] = rtc_status
    return message


class LineReader:
    """Splits a byte stream into lines; bounded so a peer cannot grow it forever."""

    MAX_LINE = 1 << 20

    def __init__(self):
        self._buffer = b""

    def feed(self, data: bytes):
        self._buffer += data
        lines = self._buffer.split(b"\n")
        self._buffer = lines.pop()
        if len(self._buffer) > self.MAX_LINE:
            raise ProtocolError("line longer than 1 MiB")
        return [line for line in lines if line.strip()]
