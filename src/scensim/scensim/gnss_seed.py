"""The run's GNSS seed on a stack pilot's vehicle side (scensim #148).

A stack pilot outlives the runs it serves, and on CARLA its acb builds the GNSS receiver's noise
at each hero's spawn from ``gnss_noise_seed`` as that parameter holds then (acb 56e0f9b). The
stack starts it with ``GNSS_SEED`` (0); a run sets it on the pilot's ``acb_bridge`` before SSv2
starts, so its ego's fixes are those of the run's seed: the sample record's for the entity, else
the run's own (``sampled.pilot_seed``). The receiver logs the seed it took (``GNSS <frame>: ...
seed N`` in acb_bridge's ``out``), which the run reads back after it ends: result.json's
``gnss_seeds`` is ``{entity: {sent, applied}}``, and a receiver that took another seed, or
logged none, fails the run.

Only a CARLA pilot with a vehicle side takes one: the stack gave a stack pilot
``gnss_noise_seed`` (``stack.py``); a run's own pilot (``lifetime: run``) gets the run's as a
launch argument (``launch_args``), and its receiver's seed is read back the same way. Isaac's
receiver (aib) is not covered yet.
"""
import calendar
import re
import subprocess
from pathlib import Path

from scensim import sampled as sampledmod

NODE = "/acb_bridge"
PARAM = "gnss_noise_seed"
LOG = Path("node") / "acb_bridge" / "out"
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
    """``{entity: seed}`` for the run's CARLA stack pilots that have a vehicle side."""
    if rec.get("simulator") != "carla":
        return {}
    run_seed = getattr(spec, "seed", None)
    run_seed = 0 if run_seed is None else int(run_seed)
    return {p["entity"]: int(sampledmod.pilot_seed(getattr(spec, "sample", None),
                                                   p["entity"], run_seed))
            for p in pilots
            if p.get("lifetime", "stack") != "run" and _sided(rec, p["entity"])}


def launch_args(rec, bound, seed) -> dict:
    """The launch arguments a run's own pilot takes for its GNSS seed: ``gnss_noise_seed`` on a
    CARLA pilot with a vehicle side (``stack.Bound.sided``), else none."""
    if rec.get("simulator") != "carla" or not bound.sided():
        return {}
    return {PARAM: int(seed)}


def send(rec, seeds: dict, pilots, call=_ros_call):
    """``(the seeds set, why the run cannot go on or "")``: ``gnss_noise_seed`` on each
    pilot's acb_bridge, before SSv2 starts."""
    by_entity = {p["entity"]: p for p in pilots}
    for entity, seed in seeds.items():
        # --no-daemon: a ros2 daemon started here would outlive the call, in the run's
        # process group (seen in the first live run, 2026-12-18)
        out, err = call(rec, ["ros2", "param", "set", "--no-daemon", NODE, PARAM, str(seed)],
                        by_entity[entity])
        if "Set parameter successful" not in out:
            said = (out.strip().splitlines() or [""])[-1]
            return seeds, (f"gnss seed: acb_bridge of pilot {entity} refused {PARAM} {seed} or "
                           f"did not answer: {said or err or 'no answer'}")
    return seeds, ""


def _logs(root, entity):
    d = Path(root) / f"pilot-{entity}"
    return sorted(d.glob(f"*/{LOG}"), key=lambda p: p.stat().st_mtime)


def applied(rec, entity, since: float, root=None):
    """The seed the first receiver acb registered at or after ``since`` (wall time, s) logged,
    or None. ``root``: where the pilot's ``pilot-<entity>`` logs are, the stack's ``proc``
    unless given (a run's own pilot: the run's ``logs``)."""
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


def block(sent: dict, got: dict):
    """``(result.json's gnss_seeds, why the run is an error or "")``."""
    out, why = {}, ""
    for entity, seed in sent.items():
        have = got.get(entity)
        out[entity] = {"sent": seed, "applied": have}
        if why:
            continue
        if have is None:
            why = (f"gnss seed: pilot {entity}'s receiver logged no seed after the run set "
                   f"{seed} (acb_bridge's out)")
        elif have != seed:
            why = f"gnss seed: pilot {entity}'s receiver took seed {have}, not the {seed} the run set"
    return out, why
