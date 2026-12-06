"""Attachments: processes tied to a run, which read the truth stream (roadmap 092 K4).

docs/design/ml-training-interface.md section 6.4. A testbench lists them in ``testbench.yaml``
(only there: the stack publishes the truth topic and runs the tick gate for them)::

    attachments:
      - name: netsim                       # attachments/netsim/ in each run directory
        run: [python3, -m, my_v2x.mobility]
        lockstep: false                    # true: it follows the world's ticks (CARLA's tick gate)
        required: false                    # true: its failure makes the run an error run
        stop_timeout: 10                   # s it has to end after SIGINT, before SIGTERM
        lifetime: run                      # the only lifetime for now

Each one starts for a run once its pilots are ready, before SSv2, so it sees the first frame,
and is stopped after SSv2 ends, before the judges: SIGINT, then SIGTERM, to its whole process
group. It runs in the project directory with the scenario domain's ROS environment and:

- ``SCENSIM_RUN_DIR``: the run directory; ``SCENSIM_ATTACHMENT_DIR``: its own directory in it,
  ``attachments/<name>/``, for what it writes (kept with the run's logs, ``standard`` and up);
- ``SCENSIM_RUN_SEED``: the run's seed, for the attachment's own randomness;
- ``SCENSIM_ROLES``: JSON, each entity of the scenario to its role (``ego``, or the pilot's kind,
  ``model`` for an entity an attachment commands, or ``scenario`` for an entity SSv2 drives);
- ``SCENSIM_TRUTH_TOPIC``: ``/scensim/truth`` (and ``/scensim/truth/entities``, latched);
- with ``lockstep: true``, ``SCENSIM_TICK_GATE``: the world server's tick gate (``host:port``),
  which it joins as a follower (``HELLO``, ``DONE <frame>`` after each frame, ``BYE``;
  docs/design/time-and-ticking.md). CARLA only: Isaac's world server has no gate yet.
- ``SCENSIM_SAMPLE`` (JSON), for a sampled run: its record (seeds, values), which the run's
  ``sample.json`` holds only once the run has ended;
- ``SCENSIM_SCENARIO`` and ``SCENSIM_PARAMETERS`` (JSON): the scenario file the run plays and
  the parameter values it was given; ``SCENSIM_MAP_DIR``: the map directory it runs on.

``commands: [<entity>, ...]`` (roadmap 092 K12): the attachment moves those entities. Each is a
pedestrian (K12) or a vehicle (K13) whose controller is ``model`` (its role is ``model`` in ``SCENSIM_ROLES``); the
world server integrates the commands the attachment sends with the gate's datagrams, ``DONE
<frame> [<entity> <speed> <heading> <accel_limit>]...`` in lockstep, ``CMD <frame> ...``
otherwise (``scensim.attachments.CommandGate``; it gets ``SCENSIM_TICK_GATE`` and
``SCENSIM_COMMANDS``, its entities as JSON, either way). A run refuses, before SSv2 starts, a
commanded entity no attachment claims, one claimed twice, a claim on an entity whose controller
is not ``model``, a commanded misc object or ego, more than ``MAX_COMMANDED`` commanded
entities, and a name longer than ``MAX_NAME`` bytes: a frame's commands fit one datagram.

What became of each is recorded in ``result.json`` under ``attachments``: when it started and
stopped, its exit code, and whether it ended before the run did. It never changes the run's
verdict, as a judge never does, unless ``required: true``: then an attachment that ends early,
or exits other than 0 or by the SIGINT it was sent, makes the run an error run, which rates
leave out (a V2X study whose network simulator died mid-run must not count that run).

An attachment does not outlive its run (#177). It dies with the scensim process that started it
(``PR_SET_PDEATHSIG``), and while it runs its process group is in the seat's ledger
(``<seat_locks>/seat-<i>.attachments.json``). A run first kills any group the ledger still names,
SIGTERM then SIGKILL, and lists each in ``result.json``'s ``leftovers`` (``[]``: checked, none).
Task 6 r3b ran with two such leftovers on its tick gate, commanding its walker.
"""
import ctypes
import fcntl
import json
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

KEYS = ("name", "run", "lockstep", "required", "stop_timeout", "lifetime", "commands")
# A commanded entity's controller (092 K12): the world server moves it on a model's commands.
MODEL_CONTROLLER = "model"
# One datagram per frame, unfragmented on Ethernet (1472 bytes): names at most 64 bytes and
# numbers at most 24 characters bound it to 10 entities (scensim_carla_world's tick gate).
MAX_COMMANDED = 10
MAX_NAME = 64
MAX_DATAGRAM = 1472
LIFETIMES = ("run",)
DEFAULT_STOP_TIMEOUT = 10.0
DIR = "attachments"
TRUTH_TOPIC = "/scensim/truth"


def problems(attachments, simulator=None) -> list:
    """Every way a testbench's ``attachments:`` list is wrong, as ``(where, message)``."""
    if attachments is None:
        return []
    if not isinstance(attachments, list):
        return [("attachments", "is not a list")]
    out, names = [], set()
    for i, a in enumerate(attachments):
        w = f"attachments[{i}]"
        if not isinstance(a, dict):
            out.append((w, "is not a mapping"))
            continue
        for k in a:
            if k not in KEYS:
                out.append((w, f"unknown key {k!r} (known: {', '.join(KEYS)})"))
        name = a.get("name")
        if not isinstance(name, str) or not name or "/" in name or name.startswith("."):
            out.append((w, "name: a plain name is required (it names attachments/<name>/)"))
        elif name in names:
            out.append((w, f"name {name!r} is given twice"))
        else:
            names.add(name)
        run = a.get("run")
        if not (isinstance(run, list) and run and all(isinstance(x, str) and x for x in run)):
            out.append((w, "run: a command as a list of strings is required"))
        for k in ("lockstep", "required"):
            if k in a and not isinstance(a[k], bool):
                out.append((w, f"{k}: {a[k]!r} is not true or false"))
        st = a.get("stop_timeout")
        if st is not None and (isinstance(st, bool) or not isinstance(st, (int, float)) or st <= 0):
            out.append((w, f"stop_timeout: {st!r} is not a positive number of seconds"))
        lt = a.get("lifetime", "run")
        if lt not in LIFETIMES:
            out.append((w, f"lifetime: {lt!r}: only 'run' is built (an attachment that lives for "
                           "a lab, as a network simulator would, is an open question: "
                           "ml-training-interface.md section 9, question 6)"))
        if a.get("lockstep") and simulator not in (None, "carla"):
            out.append((w, f"lockstep: the {simulator} world server has no tick gate yet "
                           "(CARLA's has); remove lockstep or run on CARLA"))
        cmds = a.get("commands")
        if cmds is not None:
            if not (isinstance(cmds, list) and cmds
                    and all(isinstance(x, str) and x for x in cmds)):
                out.append((w, "commands: a list of entity names is required"))
            elif len(set(cmds)) != len(cmds):
                out.append((w, "commands: an entity is named twice"))
            if simulator not in (None, "carla"):
                out.append((w, f"commands: the {simulator} world server cannot move an entity "
                               "on a model's commands yet (it has no tick gate and no "
                               "COMMANDS); run on CARLA"))
    return out


def commanded(entities) -> list:
    """The scenario's entities a behaviour model commands: controller ``model``."""
    return [e.name for e in entities if e.controller == MODEL_CONTROLLER]


# scensim issue 204: the simulators whose world server starts an entity at its Init speed
# (INITIAL_SPEED); on the others an entity starts at rest
INITIAL_SPEED_SIMULATORS = ("carla",)


def init_speeds(path: Path) -> dict:
    """Entity name to the value its Init SpeedAction's AbsoluteTargetSpeed names, as written (a
    number or a $parameter); entities without one are left out."""
    import xml.etree.ElementTree as ET   # noqa: PLC0415
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError):
        return {}
    out = {}
    for pr in root.findall("Storyboard/Init/Actions/Private"):
        t = pr.find("PrivateAction/LongitudinalAction/SpeedAction/SpeedActionTarget/"
                    "AbsoluteTargetSpeed")
        if t is not None and t.get("value") is not None:
            out[pr.get("entityRef")] = t.get("value")
    return out


def initial_speed_problems(path: Path, entities, simulator=None) -> list:
    """Issue 175: [message] for each model entity (controller ``model``) that the scenario's
    Init gives a SpeedAction, on a simulator whose world server starts it at rest (issue 204:
    on CARLA's it starts at that speed, and its model takes it from there)."""
    import xml.etree.ElementTree as ET   # noqa: PLC0415
    if simulator in INITIAL_SPEED_SIMULATORS:
        return []
    models = set(commanded(entities))
    if not models:
        return []
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError):
        return []
    on = f"on {simulator}" if simulator else "on this simulator"
    out = []
    for pr in root.findall("Storyboard/Init/Actions/Private"):
        ref = pr.get("entityRef")
        if ref in models and pr.find("PrivateAction/LongitudinalAction/SpeedAction") is not None:
            out.append(f"entity {ref}: an Init SpeedAction on a model entity starts it at "
                       f"that speed on {', '.join(INITIAL_SPEED_SIMULATORS)} only (issue 204); "
                       f"{on} it starts at rest and only its model moves it (issue 175)")
    return out


def claims(attachments) -> dict:
    """Entity name to the attachments that claim it (``commands:``), in order."""
    out = {}
    for a in attachments or []:
        if isinstance(a, dict) and isinstance(a.get("commands"), list):
            for e in a["commands"]:
                out.setdefault(e, []).append(a.get("name"))
    return out


def command_problems(attachments, entities) -> list:
    """Why a scenario's commanded entities and the attachments' claims cannot run (D1, D4)."""
    by_name = {e.name: e for e in entities}
    wanted, claimed = commanded(entities), claims(attachments)
    out = []
    for name in wanted:
        if name not in claimed:
            out.append(f"entity {name!r} has controller {MODEL_CONTROLLER!r} and no attachment "
                       f"claims it (attachments: commands: [{name}])")
    for name, who in claimed.items():
        if len(who) > 1:
            out.append(f"entity {name!r} is claimed by {len(who)} attachments ({', '.join(who)})")
        e = by_name.get(name)
        if e is None:
            out.append(f"attachment {who[0]!r} claims {name!r}, which the scenario does not have")
        elif e.controller != MODEL_CONTROLLER:
            out.append(f"attachment {who[0]!r} claims {name!r}, whose controller is "
                       f"{e.controller or 'the default'!r}, not {MODEL_CONTROLLER!r}")
    for name in wanted:
        kind = by_name[name].kind
        # a CatalogReference's kind is the catalog's (None here): the world server refuses
        # what it cannot command, by name, at the spawn
        if kind is not None and kind not in ("pedestrian", "vehicle"):
            out.append(f"entity {name!r} is a {kind.replace('_', ' ')} with controller "
                       f"{MODEL_CONTROLLER!r}: only pedestrians and vehicles are commanded")
        if len(name.encode()) > MAX_NAME:
            out.append(f"entity {name!r} has a name of {len(name.encode())} bytes: a commanded "
                       f"entity's is at most {MAX_NAME} (one datagram per frame)")
    if len(wanted) > MAX_COMMANDED:
        out.append(f"{len(wanted)} commanded entities: at most {MAX_COMMANDED} (one datagram "
                   "per frame)")
    return out


def lockstep(attachments) -> bool:
    """Whether any attachment follows the world's ticks."""
    return any(isinstance(a, dict) and a.get("lockstep") for a in attachments or [])


def gate_wanted(attachments) -> bool:
    """Whether the world server must run its tick gate: an attachment follows its ticks, or
    commands an entity (092 K12: the commands ride the gate's datagrams)."""
    return lockstep(attachments) or bool(claims(attachments))


def env_for(a: dict, base: dict, run_dir: Path, seed, roles: dict, tick_gate=None,
            scenario=None, parameters=None, map_dir=None, sample=None) -> dict:
    """The environment attachment `a` runs with: `base` (the scenario domain's ROS environment)
    plus scensim's variables."""
    env = dict(base)
    env.update({
        "SCENSIM_RUN_DIR": str(run_dir),
        "SCENSIM_ATTACHMENT_DIR": str(run_dir / DIR / a["name"]),
        "SCENSIM_RUN_SEED": "" if seed is None else str(seed),
        "SCENSIM_ROLES": json.dumps(roles, sort_keys=True),
        "SCENSIM_TRUTH_TOPIC": TRUTH_TOPIC,
        "SCENSIM_SCENARIO": "" if scenario is None else str(scenario),
        "SCENSIM_PARAMETERS": json.dumps(parameters or {}, sort_keys=True),
        "SCENSIM_MAP_DIR": "" if map_dir is None else str(map_dir),
    })
    if sample is not None:
        # a sampled run's record, now: its sample.json is written when the run ends (092 E1b)
        env["SCENSIM_SAMPLE"] = json.dumps(sample, sort_keys=True)
    if a.get("commands"):
        env["SCENSIM_COMMANDS"] = json.dumps(a["commands"])
        env["SCENSIM_LOCKSTEP"] = "1" if a.get("lockstep") else "0"
    if (a.get("lockstep") or a.get("commands")) and tick_gate:
        env["SCENSIM_TICK_GATE"] = tick_gate
    return env


class Running:
    """One attachment's process for one run."""

    def __init__(self, a: dict, proc, log: Path, started: float):
        self.a, self.proc, self.log, self.started = a, proc, log, started
        self.stopped = None
        self.code = None
        self.early = False     # it had ended before scensim stopped it
        self.error = ""

    @property
    def name(self):
        return self.a["name"]

    def failed(self) -> str:
        """Why a required attachment fails the run, or ''."""
        if self.error:
            return self.error
        if self.early:
            return f"ended before the run did (exit {self.code}; see {self.log})"
        if self.code not in (0, -signal.SIGINT, 128 + signal.SIGINT, 130):
            return f"exited {self.code} when stopped (see {self.log})"
        return ""

    def record(self) -> dict:
        return {"started": self.started, "stopped": self.stopped, "exit": self.code,
                "ended_early": self.early, "required": bool(self.a.get("required")),
                **({"error": self.error} if self.error else {})}


def start(a: dict, env: dict, run_dir: Path, project: Path, ledger=None) -> Running:
    """Start attachment `a` for a run, in its own process group; its console goes to
    ``attachments/<name>/console.log``. With `ledger` (the seat's), its group is recorded there
    until it is stopped (#177)."""
    d = run_dir / DIR / a["name"]
    d.mkdir(parents=True, exist_ok=True)
    log = d / "console.log"
    t = time.time()
    try:
        with open(log, "ab") as f:
            proc = subprocess.Popen(a["run"], cwd=str(project), env=env, stdout=f,
                                    stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                    start_new_session=True, preexec_fn=_die_with_parent)
    except OSError as e:
        r = Running(a, None, log, t)
        r.error = f"did not start: {e}"
        r.stopped = t
        return r
    if ledger is not None:
        ledger_add(ledger, a["name"], proc.pid, run_dir)
    return Running(a, proc, log, t)


def stop(r: Running, ledger=None) -> Running:
    """Stop `r` (SIGINT, then SIGTERM to its process group after its stop timeout, then
    SIGKILL), recording whether it had already ended; its group leaves `ledger` once none of it
    is left."""
    if r.proc is None:
        return r
    try:
        return _stop(r)
    finally:
        if ledger is not None and not _group_alive(r.proc.pid):
            ledger_remove(ledger, r.proc.pid)


def _stop(r: Running) -> Running:
    code = r.proc.poll()
    if code is not None:
        r.early, r.code, r.stopped = True, code, time.time()
        try:   # what it left in its group goes too
            os.killpg(r.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        return r
    grace = float(r.a.get("stop_timeout") or DEFAULT_STOP_TIMEOUT)
    # the attachment alone first (SIGINT, or SIGTERM when it ignores SIGINT: a script's `cmd &`),
    # then what is left of its group, SIGTERM, then SIGKILL (scensim.launcher.stop, #180); an
    # attachment may be a launch with respawned children
    from scensim import launcher
    launcher.stop([r.proc], grace=grace, term_wait=5.0, kill_wait=5.0)
    r.code, r.stopped = r.proc.poll(), time.time()
    return r


# --- the seat's ledger (#177) --------------------------------------------------------------

_PR_SET_PDEATHSIG = 1


def _die_with_parent():
    """In the child, before exec: SIGKILL when the process that started it dies (Linux)."""
    try:
        ctypes.CDLL(None, use_errno=True).prctl(_PR_SET_PDEATHSIG, int(signal.SIGKILL), 0, 0, 0)
    except (OSError, AttributeError):
        pass


def ledger_path(lock_dir, seat: int) -> Path:
    """The seat's ledger of running attachments, beside its lock."""
    return Path(lock_dir).expanduser() / f"seat-{seat}.attachments.json"


def _edit(ledger: Path, change):
    ledger = Path(ledger)
    ledger.parent.mkdir(parents=True, exist_ok=True)
    with open(ledger, "a+") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        f.seek(0)
        text = f.read().strip()
        rows = json.loads(text) if text else []
        rows = change(rows)
        f.seek(0)
        f.truncate()
        f.write(json.dumps(rows, indent=1) + "\n")
    return rows


def ledger_add(ledger, name: str, pgid: int, run_dir) -> None:
    _edit(ledger, lambda rows: rows + [{"name": name, "pgid": int(pgid),
                                        "run_dir": str(run_dir), "started": time.time()}])


def ledger_remove(ledger, pgid: int) -> None:
    _edit(ledger, lambda rows: [x for x in rows if x.get("pgid") != pgid])


def _group(pgid: int) -> list:
    """The live (not zombie) pids of process group `pgid`, from /proc."""
    out = []
    for d in Path("/proc").iterdir():
        if not d.name.isdigit():
            continue
        try:
            rest = (d / "stat").read_text().rsplit(") ", 1)[1].split()
        except (OSError, IndexError):
            continue
        if rest[0] != "Z" and int(rest[2]) == pgid:
            out.append(int(d.name))
    return sorted(out)


def _group_alive(pgid: int) -> bool:
    return bool(_group(pgid))


def _run_dir_of(pid: int):
    try:
        env = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
    except OSError:
        return None
    for kv in env:
        if kv.startswith(b"SCENSIM_RUN_DIR="):
            return kv.split(b"=", 1)[1].decode(errors="replace")
    return None


def reap(ledger, term_wait: float = 5.0, kill_wait: float = 5.0) -> list:
    """Kill every process group the seat's ledger still names (an earlier run's attachments,
    left when that run's scensim was killed) and empty the ledger. A group counts only while one
    of its processes still has the recorded SCENSIM_RUN_DIR (a pgid can be reused). Each is
    returned as {pgid, pids, attachment, run_dir, signal: TERM|KILL, t_wall}; [] when the seat
    is clean."""
    ledger = Path(ledger)
    if not ledger.is_file():
        return []
    found = []
    for row in _edit(ledger, lambda rows: rows):
        pgid = int(row.get("pgid") or 0)
        pids = [p for p in _group(pgid) if _run_dir_of(p) == row.get("run_dir")] if pgid else []
        if not pids:
            continue
        sent = "TERM"
        for sig, wait, name in ((signal.SIGTERM, term_wait, "TERM"),
                                (signal.SIGKILL, kill_wait, "KILL")):
            sent = name
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.time() + wait
            while _group_alive(pgid) and time.time() < deadline:
                time.sleep(0.05)
            if not _group_alive(pgid):
                break
        found.append({"pgid": pgid, "pids": pids, "attachment": row.get("name"),
                      "run_dir": row.get("run_dir"), "signal": sent, "t_wall": time.time()})
    _edit(ledger, lambda rows: [])
    return found


def roles(entities, pilots) -> dict:
    """Each scenario entity to its role: ``ego``, the pilot's kind, or ``scenario``."""
    by_entity = {p["entity"]: p for p in pilots}
    out = {}
    for e in entities:
        if getattr(e, "ego", False):
            out[e.name] = "ego"
        elif getattr(e, "controller", "") == MODEL_CONTROLLER:
            out[e.name] = "model"
        elif e.name in by_entity:
            out[e.name] = by_entity[e.name].get("kind") or "pilot"
        else:
            out[e.name] = "scenario"
    return out


class CommandGate:
    """A commanding attachment's side of the tick gate (roadmap 092 K12): its entities' kinematic
    commands, one datagram per truth frame it answers.

        with CommandGate() as gate:                  # SCENSIM_TICK_GATE, _COMMANDS, _LOCKSTEP
            for frame in truth:                      # each truth frame, in order
                gate.send(frame.sim_frame, {"walker": (speed, heading, accel_limit)})

    ``send`` answers the truth frame whose world frame is ``frame`` (its ``sim_frame``): under
    lockstep as ``DONE`` (the world holds its next tick for it), else as ``CMD`` (never waited
    for). Speed in m/s (not negative), heading in rad in SSv2's map frame, the acceleration limit
    in m/s^2 (positive); each number in its shortest round-trip form. An entity this attachment
    does not command, a bad number, or a datagram over ``MAX_DATAGRAM`` bytes raises ValueError
    here, rather than being dropped whole by the world. Under lockstep it joins the gate at once
    (``HELLO``) and leaves on ``close`` (``BYE``)."""

    def __init__(self, address=None, entities=None, lockstep=None):
        address = address or os.environ.get("SCENSIM_TICK_GATE", "")
        host, _, port = address.rpartition(":")
        if not host or not port.isdigit():
            raise ValueError(f"tick gate address {address!r}: expected host:port "
                             "(SCENSIM_TICK_GATE)")
        self.entities = list(entities if entities is not None
                             else json.loads(os.environ.get("SCENSIM_COMMANDS", "[]")))
        self.lockstep = (lockstep if lockstep is not None
                         else os.environ.get("SCENSIM_LOCKSTEP", "1") == "1")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((host, int(port)))
        if self.lockstep:
            self.sock.send(b"HELLO")

    def datagram(self, frame: int, commands: dict) -> bytes:
        """The datagram ``send`` would send."""
        if isinstance(frame, bool) or not isinstance(frame, int) or frame < 0:
            raise ValueError(f"frame {frame!r}: a non-negative integer (the truth's sim_frame)")
        words = ["DONE" if self.lockstep else "CMD", str(frame)]
        for name, cmd in commands.items():
            if name not in self.entities:
                raise ValueError(f"{name!r}: not an entity this attachment commands "
                                 f"({', '.join(self.entities) or 'none'})")
            speed, heading, limit = (float(x) for x in cmd)
            if not all(math.isfinite(x) for x in (speed, heading, limit)):
                raise ValueError(f"{name!r}: {cmd!r}: every number must be finite")
            if speed < 0 or limit <= 0:
                raise ValueError(f"{name!r}: speed {speed} must not be negative and the "
                                 f"acceleration limit {limit} must be positive")
            words += [name, repr(speed), repr(heading), repr(limit)]
        data = " ".join(words).encode()
        if len(data) > MAX_DATAGRAM:
            raise ValueError(f"{len(data)} bytes: over the gate's {MAX_DATAGRAM}")
        return data

    def send(self, frame: int, commands: dict) -> None:
        self.sock.send(self.datagram(frame, commands))

    def close(self) -> None:
        if self.sock is None:
            return
        if self.lockstep:
            try:
                self.sock.send(b"BYE")
            except OSError:
                pass
        self.sock.close()
        self.sock = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
