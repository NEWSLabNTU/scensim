"""The cores of processes that crashed during a run, kept with the run (issue 381).

A crashed node's stderr and its ROS file log often end before the reason, so a core is the
record that names it. The kernel writes one only when the crashing process's soft
``RLIMIT_CORE`` allows it, and a run started from a shell with ``ulimit -c 0`` passes that
limit on to everything it starts. ``raise_core_limit`` raises the soft limit to the hard one
in each process scensim starts (``stack.start_process``: the stack, the pilots, SSv2).

After a run, ``collect`` copies the cores written during it into ``<run>/cores/``, with each
crashed process's ROS file log (``*_<pid>_*.log``) under ``ros-<pid>/``, and lists them in
``cores.json``. Cores can be gigabytes, so the copy is capped: at most ``max_cores`` cores a
run (host setting ``cores.max``, default 2; 0 keeps none), and a core is not copied when it
would leave less than ``min_free_gb`` free on the run's disk (``cores.min_free_gb``, default
20). A core left behind is listed with the reason, and stays where the kernel put it.
ROS logs are small and are copied regardless.

Only apport's core directory is read (``core_pattern`` piped to apport, Ubuntu's default). For
another pattern, nothing is collected, and the core is wherever that pattern puts it.
"""
import json
import os
import re
import resource
import shutil
from pathlib import Path

APPORT_DIR = Path("/var/lib/apport/coredump")
MAX_CORES = 2
MIN_FREE_GB = 20.0
SLACK_S = 5.0   # apport finishes writing a moment after the crash
# apport's name: core.<executable path, '/' as '_'>.<uid>.<boot id>.<pid>.<time>
_APPORT_NAME = re.compile(r"^core\.(?P<exe>.+)\.(?P<uid>\d+)\.(?P<boot>[0-9a-f-]+)"
                          r"\.(?P<pid>\d+)\.(?P<time>\d+)$")


def raise_core_limit():
    """The soft core limit up to the hard one; in a child before exec (a ``preexec_fn``) or
    in-process. A hard limit of 0 cannot be raised, and is left as it is."""
    try:
        soft, hard = resource.getrlimit(resource.RLIMIT_CORE)
        if soft != hard:
            resource.setrlimit(resource.RLIMIT_CORE, (hard, hard))
    except (ValueError, OSError):
        pass


def limits(settings=None):
    """``(max_cores, min_free_gb)`` from the host settings' ``cores`` (scensim.config)."""
    c = (settings or {}).get("cores") or {}
    return int(c.get("max", MAX_CORES)), float(c.get("min_free_gb", MIN_FREE_GB))


def core_dir(pattern=None):
    """Where the kernel's cores go, when scensim can read them: apport's directory, else None."""
    if pattern is None:
        try:
            pattern = Path("/proc/sys/kernel/core_pattern").read_text().strip()
        except OSError:
            return None
    return APPORT_DIR if pattern.startswith("|") and "apport" in pattern else None


def ros_log_dirs():
    """Where the ROS file logs of the run's processes may be: ROS_LOG_DIR, else ROS_HOME/log,
    else ~/.ros/log."""
    if os.environ.get("ROS_LOG_DIR"):
        return [Path(os.environ["ROS_LOG_DIR"])]
    home = os.environ.get("ROS_HOME") or os.path.expanduser("~/.ros")
    return [Path(home) / "log"]


def found(directory, since, until, uid=None):
    """This user's cores in ``directory`` written in ``[since, until]``, oldest first:
    ``(path, pid, exe)``."""
    uid = os.getuid() if uid is None else uid
    out = []
    try:
        entries = list(Path(directory).iterdir())
    except OSError:
        return out
    for p in entries:
        m = _APPORT_NAME.match(p.name)
        if not m or int(m["uid"]) != uid:
            continue
        try:
            t = p.stat().st_mtime
        except OSError:
            continue
        if since <= t <= until + SLACK_S:
            out.append((t, p, int(m["pid"]), m["exe"].replace("_", "/")))
    return [(p, pid, exe) for _, p, pid, exe in sorted(out)]


def collect(run_dir, since, until, *, settings=None, directory=None, ros_log_dirs=None,
            max_cores=None, min_free_gb=None, uid=None, free=shutil.disk_usage):
    """Copy the run's cores and their ROS logs into ``<run_dir>/cores/``; the list written to
    ``cores.json`` (empty, and nothing written, when there were none)."""
    directory = core_dir() if directory is None else directory
    if directory is None:
        return []
    set_max, set_free = limits(settings)
    max_cores = set_max if max_cores is None else max_cores
    min_free_gb = set_free if min_free_gb is None else min_free_gb
    log_dirs = globals()["ros_log_dirs"]() if ros_log_dirs is None else ros_log_dirs
    run_dir = Path(run_dir)
    dest = run_dir / "cores"
    record, kept = [], 0
    for src, pid, exe in found(directory, since, until, uid):
        try:
            size = src.stat().st_size
        except OSError:
            continue
        dest.mkdir(parents=True, exist_ok=True)
        entry = {"source": str(src), "pid": pid, "exe": exe, "size": size}
        if kept >= max_cores:
            entry["skipped"] = f"over the run's limit of {max_cores} cores (host setting cores.max)"
        elif free(dest).free - size < min_free_gb * 1e9:
            entry["skipped"] = (f"copying it would leave under {min_free_gb:g} GB free "
                                "(host setting cores.min_free_gb)")
        else:
            try:
                shutil.copyfile(src, dest / src.name)
                entry["kept"] = src.name
                kept += 1
            except OSError as e:
                (dest / src.name).unlink(missing_ok=True)
                entry["skipped"] = f"not copied: {e}"
        logs = []
        for d in log_dirs:
            for log in sorted(Path(d).glob(f"*_{pid}_*.log")) if Path(d).is_dir() else []:
                (dest / f"ros-{pid}").mkdir(exist_ok=True)
                try:
                    shutil.copyfile(log, dest / f"ros-{pid}" / log.name)
                    logs.append(log.name)
                except OSError:
                    pass
        entry["ros_logs"] = logs
        record.append(entry)
    if record:
        (dest / "cores.json").write_text(json.dumps(record, indent=2) + "\n")
    return record
