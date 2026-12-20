"""The run's GNSS seed on a stack pilot's vehicle side (scensim #148).

A stack pilot outlives the runs it serves, and on CARLA its acb builds the GNSS receiver's noise
at each hero's spawn from ``gnss_noise_seed`` as that parameter holds then (acb 56e0f9b). The
stack starts it with ``GNSS_SEED`` (0); a run sets it on the pilot's ``acb_bridge`` before SSv2
starts, so its ego's fixes are those of the run's seed: the sample record's for the entity, else
the run's own (``sampled.pilot_seed``). The receiver logs the seed it took (``GNSS <frame>: ...
seed N`` in acb_bridge's ``out``), which the run reads back after it ends: result.json's
``gnss_seeds`` is ``{entity: {sent, applied}}``, and a receiver that took another seed, or
logged none, fails the run.

On CARLA only a pilot with a vehicle side takes one: the stack gave a stack pilot
``gnss_noise_seed`` (``stack.py``); a run's own pilot (``lifetime: run``) gets the run's as a
launch argument (``launch_args``), and its receiver's seed is read back the same way.

On Isaac the receiver is aib's, in the world server, which outlives runs too: its ego node
(``isaac_vehicle``, in the ego pilot's domain) holds the same ``gnss_noise_seed`` parameter, and
aib builds the receiver from it at each ego spawn (option A of #148). The stack records that ego
(``isaac_gnss``: the entity and the node; none when its receiver has no error, so no seed); the
run sets the parameter before SSv2 starts, whatever the pilot's lifetime, and reads back the
world server's log line ``GNSS <rig>: ... seed N (gnss_noise_seed)``. A line without that mark
is the rig's seed: the parameter did not reach that receiver. An Isaac stack has one pilot with
the vehicle side, refused otherwise by name (``stack.py``), so one seed per world server.
"""
import calendar
import re
import subprocess
import time
from pathlib import Path

from scensim import sampled as sampledmod

NODE = "/acb_bridge"
PARAM = "gnss_noise_seed"
LOG = Path("node") / "acb_bridge" / "out"
# Isaac: the world server's log (Python logging, local time, to err; err.N after a respawn)
ISAAC_LOG = Path("node") / "scensim_isaac_world"
# A `ros2 param set --no-daemon` discovers the node itself and may give up before it does
# ("Node not found") although the node is there (#367): ask again, this many times in all
FIND_ATTEMPTS = 4
FIND_PAUSE = 1.0
_ISAAC_LINE = re.compile(r"^(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d),(\d+) .*\bGNSS \S+: error .*"
                         r"\bseed (\d+) \(gnss_noise_seed\)\s*$")
_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_LINE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(\.\d+)?Z\s.*\bGNSS \S+: error .*"
                   r"\bseed (\d+)\s*$")


def _ros_call(rec, argv, pilot, timeout=20.0):
    """``argv`` in the pilot's ROS domain, with the stack's DDS settings: ``(stdout, error)``."""
    from scensim import stack as stackmod   # noqa: PLC0415
    try:
        p = subprocess.run(argv, env=stackmod.ros_env(rec, pilot["domain"], pilot),
                           capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as e:
        return "", str(e) or "no answer"
    return p.stdout + p.stderr, ""


def _sided(rec, entity) -> bool:
    for e in rec.get("pilot_entries") or []:
        if e.get("entity") == entity:
            return PARAM in (e.get("args") or {})
    return False


def wanted(rec, spec, pilots) -> dict:
    """``{entity: seed}`` for the run's CARLA stack pilots that have a vehicle side, or the
    Isaac stack's seeded ego (``isaac_gnss``), whatever its pilot's lifetime."""
    run_seed = getattr(spec, "seed", None)
    run_seed = 0 if run_seed is None else int(run_seed)

    def seed(entity):
        return int(sampledmod.pilot_seed(getattr(spec, "sample", None), entity, run_seed))

    if rec.get("simulator") == "isaac":
        ego = (rec.get("isaac_gnss") or {}).get("entity")
        return {p["entity"]: seed(p["entity"]) for p in pilots if ego and p["entity"] == ego}
    if rec.get("simulator") != "carla":
        return {}
    return {p["entity"]: seed(p["entity"]) for p in pilots
            if p.get("lifetime", "stack") != "run" and _sided(rec, p["entity"])}


def launch_args(rec, bound, seed) -> dict:
    """The launch arguments a run's own pilot takes for its GNSS seed: ``gnss_noise_seed`` on a
    CARLA pilot with a vehicle side (``stack.Bound.sided``), else none."""
    if rec.get("simulator") != "carla" or not bound.sided():
        return {}
    return {PARAM: int(seed)}


def send(rec, seeds: dict, pilots, call=_ros_call):
    """``(the seeds set, why the run cannot go on or "")``: ``gnss_noise_seed`` on each
    pilot's acb_bridge, or on the Isaac world server's ego node, before SSv2 starts."""
    by_entity = {p["entity"]: p for p in pilots}
    isaac = rec.get("simulator") == "isaac"
    node = (rec.get("isaac_gnss") or {}).get("node") if isaac else NODE
    for entity, seed in seeds.items():
        # --no-daemon: a ros2 daemon started here would outlive the call, in the run's
        # process group (seen in the first live run, 2026-12-18)
        for attempt in range(1, FIND_ATTEMPTS + 1):
            out, err = call(rec, ["ros2", "param", "set", "--no-daemon", node, PARAM,
                                  str(seed)], by_entity[entity])
            said = (out.strip().splitlines() or [""])[-1]
            if "Set parameter successful" in out or said != "Node not found":
                break
            if attempt < FIND_ATTEMPTS:
                time.sleep(FIND_PAUSE)
        if "Set parameter successful" not in out:
            who = f"the Isaac ego node {node}" if isaac else "acb_bridge"
            tries = f" ({attempt} attempts)" if attempt > 1 else ""
            return seeds, (f"gnss seed: {who} of pilot {entity} refused {PARAM} {seed} or "
                           f"did not answer: {said or err or 'no answer'}{tries}")
    return seeds, ""


def _logs(root, entity):
    d = Path(root) / f"pilot-{entity}"
    return sorted(d.glob(f"*/{LOG}"), key=lambda p: p.stat().st_mtime)


def _isaac_applied(rec, entity, since: float):
    """The seed the first receiver aib built from ``gnss_noise_seed`` at or after ``since``
    logged in the world server's log (out or err, any of its starts), or None."""
    if (rec.get("isaac_gnss") or {}).get("entity") != entity:
        return None
    first = None
    proc = Path(rec.get("proc") or ".")
    # aib logs to the world server's stdout (`out`); read its stderr too (#367)
    logs = [*proc.glob(f"simulator/*/{ISAAC_LOG}/out*"),
            *proc.glob(f"simulator/*/{ISAAC_LOG}/err*")]
    for log in logs:
        try:
            text = log.read_text(errors="replace")
        except OSError:
            continue
        for line in text.splitlines():
            m = _ISAAC_LINE.match(_ANSI.sub("", line))
            if not m:
                continue
            t = time.mktime(time.strptime(m.group(1), "%Y-%m-%d %H:%M:%S"))
            t += int(m.group(2)) / 10 ** len(m.group(2))
            if t >= since and (first is None or t < first[0]):
                first = (t, int(m.group(3)))
    return first[1] if first else None


def applied(rec, entity, since: float, root=None):
    """The seed the first receiver acb registered at or after ``since`` (wall time, s) logged,
    or None. ``root``: where the pilot's ``pilot-<entity>`` logs are, the stack's ``proc``
    unless given (a run's own pilot: the run's ``logs``). On Isaac, the world server's log."""
    if rec.get("simulator") == "isaac":
        return _isaac_applied(rec, entity, since)
    for log in reversed(_logs(root or rec.get("proc") or ".", entity)):
        try:
            text = log.read_text(errors="replace")
        except OSError:
            continue
        for line in text.splitlines():
            m = _LINE.match(_ANSI.sub("", line))
            if not m:
                continue
            t = calendar.timegm(tuple(int(x) for x in re.split(r"[-T:]", m.group(1))) + (0, 0, 0))
            t += float(m.group(2) or 0)
            if t >= since:
                return int(m.group(3))
    return None


def block(sent: dict, got: dict, simulator="carla"):
    """``(result.json's gnss_seeds, why the run is an error or "")``."""
    where = "the Isaac world server's log" if simulator == "isaac" else "acb_bridge's out"
    out, why = {}, ""
    for entity, seed in sent.items():
        have = got.get(entity)
        out[entity] = {"sent": seed, "applied": have}
        if why:
            continue
        if have is None:
            why = (f"gnss seed: pilot {entity}'s receiver logged no seed after the run set "
                   f"{seed} ({where})")
        elif have != seed:
            why = f"gnss seed: pilot {entity}'s receiver took seed {have}, not the {seed} the run set"
    return out, why
