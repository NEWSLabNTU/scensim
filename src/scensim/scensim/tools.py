"""The host tools the project workflow needs, and their floors (roadmap 077, G26); the
GPU's state when a stack starts (G27); a workspace checked out off its pins (G31); the
Python modules CARLA's agents import (G38); the launcher (roadmap 079).

The launcher is a host setting, ``launcher: auto | play_launch | ros2`` (``auto`` by
default): play_launch when one at 0.41.2 or later is on PATH, else ``ros2 launch``. Only an
explicit ``play_launch`` that is missing or older than 0.41.2 is refused: an older one parses
the stack's launch differently and fails later, far from the cause (a host with 0.18.3
needed another install before a run, 2026-11-15). 0.41.2 is the first that fails a
composable whose LoadNode reply never comes, instead of waiting without end (play_launch
#0103, scensim issue 088).
"""
import os
import re
import shutil
import subprocess
from pathlib import Path

from .findings import Finding

PLAY_LAUNCH_MIN = (0, 41, 2)
PLAY_LAUNCH_FIX = "python3 -m pip install --user 'play_launch>=0.41.2'"


def play_launch_version():
    """``(version tuple, path)`` of the play_launch on PATH; ``(None, path)`` when its
    version does not parse; ``(None, None)`` when there is none."""
    path = shutil.which("play_launch")
    if path is None:
        return None, None
    try:
        out = subprocess.run([path, "--version"], capture_output=True, text=True,
                             timeout=20).stdout
    except (OSError, subprocess.SubprocessError):
        return None, path
    return parse_version(out), path


def parse_version(out: str):
    """The version tuple in ``play_launch --version``'s output, else None."""
    m = re.search(r"play_launch\s+(\d+)\.(\d+)\.(\d+)", out)
    return tuple(int(g) for g in m.groups()) if m else None


LAUNCHERS = ("auto", "play_launch", "ros2")


def _version_text(version):
    return ".".join(map(str, version)) if version else "?"


def launcher(setting="auto", version_fn=None):
    """``(launcher, why)``: the launcher a stack and a run use, ``play_launch`` or ``ros2``,
    for the host setting ``setting``, and the words that say why ("play_launch 0.35.1",
    "play_launch not on PATH"). An explicit ``play_launch`` is kept even when it is missing
    (``findings`` refuses it)."""
    setting = setting or "auto"
    version, path = (version_fn or play_launch_version)()
    if path is None:
        why = "play_launch not on PATH"
    elif version is None:
        why = f"{path}: play_launch's version does not parse"
    elif version < PLAY_LAUNCH_MIN:
        why = f"play_launch {_version_text(version)} is older than {_version_text(PLAY_LAUNCH_MIN)}"
    else:
        why = f"play_launch {_version_text(version)}"
    if setting == "ros2":
        return "ros2", "set"
    if setting == "play_launch":
        return "play_launch", why
    usable = path is not None and version is not None and version >= PLAY_LAUNCH_MIN
    return ("play_launch" if usable else "ros2"), why


def launcher_line(setting="auto", version_fn=None) -> str:
    """What `project check` and `seat show` print: "launcher: auto -> play_launch 0.35.1",
    "launcher: auto -> ros2 (play_launch not on PATH)", "launcher: ros2"."""
    setting = setting or "auto"
    name, why = launcher(setting, version_fn)
    if setting == "auto":
        return f"launcher: auto -> {why}" if name == "play_launch" else \
            f"launcher: auto -> ros2 ({why})"
    return f"launcher: {setting}" if setting == "ros2" else f"launcher: play_launch ({why})"


ROS2_CONTAINERS_NOTE = ("under ros2 launch, a crashed Autoware component ends its container "
                        "(play_launch restarts the component alone)")


def launcher_notes(launcher_name, pilot_kinds) -> list:
    """What the resolved launcher changes for these pilots, said once: under `ros2 launch`
    the pilots' isolated containers (play_launch's) are not there."""
    if launcher_name == "ros2" and any(k != "carla_basic" for k in pilot_kinds):
        return [ROS2_CONTAINERS_NOTE]
    return []


def rviz_display_note(pilots, env=None) -> list:
    """A pilot that opens RViz (`rviz: true`) on a host where DISPLAY is unset: RViz aborts at
    once and is respawned, and under play_launch the run ends `error` on its crashes ("its
    node /rviz2 crashed 17 times"); the cause is the terminal, not the pilot."""
    env = os.environ if env is None else env
    names = [n for n, p in (pilots or {}).items() if isinstance(p, dict) and p.get("rviz")]
    if names and not env.get("DISPLAY"):
        return [f"DISPLAY is not set, and {', '.join(sorted(names))} "
                f"{'opens' if len(names) == 1 else 'open'} RViz (rviz: true): it will crash "
                "at start (fix: export DISPLAY, or rviz: false)"]
    return []


def findings(setting="auto", version_fn=None) -> list:
    """Problems with the launcher: an unknown setting, or an explicit ``play_launch`` that is
    missing or older than the workflow needs (``auto`` falls back to ros2 instead)."""
    setting = setting or "auto"
    if setting not in LAUNCHERS:
        return [Finding("host settings", f"launcher: {setting!r} is not one of "
                        f"{', '.join(LAUNCHERS)}", "launcher: auto", refused=True)]
    if setting != "play_launch":
        return []
    version, path = (version_fn or play_launch_version)()
    floor = _version_text(PLAY_LAUNCH_MIN)
    if path is None:
        return [Finding("host settings", "launcher: play_launch, but play_launch is not on "
                        "PATH", f"{PLAY_LAUNCH_FIX}, or launcher: auto", refused=True)]
    if version is None:
        return [Finding("host settings", f"launcher: play_launch, but {path}: its version does "
                        f"not parse (`play_launch --version`); the workflow needs {floor} or "
                        "newer", PLAY_LAUNCH_FIX)]
    if version < PLAY_LAUNCH_MIN:
        return [Finding("host settings", f"launcher: play_launch, but play_launch "
                        f"{_version_text(version)} ({path}) is older than {floor}",
                        f"{PLAY_LAUNCH_FIX}, or launcher: auto", refused=True)]
    return []


RMW = "rmw_cyclonedds_cpp"


def rmw_fix(distro: str = None) -> str:
    """The install line for the sourced distro (ROS_DISTRO; humble when none is sourced)."""
    distro = distro or os.environ.get("ROS_DISTRO") or "humble"
    return (f"sudo apt install ros-{distro}-rmw-cyclonedds-cpp (or rosdep update, then rosdep "
            "install --from-paths src --ignore-src -y in the workspace)")


def rmw_installed() -> bool:
    """Whether Cyclone DDS's RMW, which every launch of the stack uses, is installed."""
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix(RMW)
        return True
    except Exception:  # noqa: BLE001 (not found, or no ROS environment)
        return False


def rmw_findings(installed_fn=None) -> list:
    """Cyclone DDS's RMW missing (roadmap 079, step 6): every process of the stack runs on it
    (scensim_launch's DDS profile), and a stock ROS 2 install may not have it."""
    if (installed_fn or rmw_installed)():
        return []
    return [Finding("host", f"{RMW} is not installed (the stack runs on Cyclone DDS)", rmw_fix(),
                    refused=True)]


ZENOH_RMW = "rmw_zenoh_cpp"


def zenoh_installed() -> bool:
    """Whether rmw_zenoh_cpp is in the ament index (a pilot on rmw: zenoh needs it)."""
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix(ZENOH_RMW)
        return True
    except Exception:  # noqa: BLE001 (not found, or no ROS environment)
        return False


def zenoh_findings(settings: dict, installed_fn=None) -> list:
    """A pilot on ``rmw: zenoh`` on a host without rmw_zenoh_cpp (roadmap 096 A)."""
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    zenoh = [k for k, p in pilots.items() if isinstance(p, dict) and p.get("rmw") == "zenoh"]
    if not zenoh or (installed_fn or zenoh_installed)():
        return []
    distro = os.environ.get("ROS_DISTRO") or "humble"
    return [Finding("host", f"{ZENOH_RMW} is not installed, and "
                    f"{', '.join(f'pilots.{k}' for k in zenoh)} runs on rmw: zenoh",
                    f"sudo apt install ros-{distro}-rmw-zenoh-cpp", refused=True)]


# GPU memory a stack's simulator needs on its card, roughly, as measured on Town01 (CARLA 0.9.16
# at Epic quality, Isaac Sim 6.1 headless with the SimReady town), and a busy card's load
GPU_NEED_MB = {"carla": 2500, "isaac": 10000}
GPU_BUSY_PERCENT = 80


def gpu_state(index: int):
    """``(used MiB, total MiB, utilisation %)`` of GPU ``index`` (nvidia-smi), else None."""
    try:
        out = subprocess.run(["nvidia-smi", f"--id={index}", "--query-gpu=memory.used,"
                              "memory.total,utilization.gpu", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return None
    try:
        used, total, util = (int(float(x)) for x in out.stdout.strip().split(","))
    except ValueError:
        return None
    return used, total, util


def gpu_note(index: int, simulator: str, state) -> str:
    """A warning when GPU ``index`` has less memory free than ``simulator`` needs, or is busy;
    "" when it looks fine or is unknown. A warning, not a refusal: other users' jobs come and
    go, and the simulator may still fit."""
    if state is None:
        return ""
    used, total, util = state
    free, need = total - used, GPU_NEED_MB.get(simulator, 0)
    why = []
    if need and free < need:
        why.append(f"{free / 1024:.1f} GB free, {simulator} needs about {need / 1024:.1f}")
    if util >= GPU_BUSY_PERCENT:
        why.append(f"{util} % busy")
    if not why:
        return ""
    return (f"GPU {index} ({used / 1024:.1f} of {total / 1024:.1f} GB in use): "
            + ", ".join(why) + "; `nvidia-smi` names its processes, the host setting `gpu:` "
            "(or the seat table's gpus) picks another card")


def submodule_drift(workspace) -> list:
    """``[(path, checked out, pinned)]`` for every submodule of ``workspace``, nested ones
    (a component's ``deps/``) too, checked out at another commit than its parent pins, or not
    checked out at all (``checked out`` None). A build from such a tree runs code the pins do
    not name: on 2026-11-16 a non-recursive update left acb's ``deps/`` on an older vehicle
    spec, and the bridge refused the ego a minute into the run (roadmap 077, G31)."""
    try:
        # --no-optional-locks: no index.lock left behind by a call killed at the timeout
        out = subprocess.run(["git", "--no-optional-locks", "submodule", "status", "--recursive"],
                             cwd=str(workspace),
                             capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return []
    if out.returncode != 0:
        return []
    drift = []
    for line in out.stdout.splitlines():
        if not line or line[0] not in "+-":
            continue
        parts = line[1:].split()
        if len(parts) < 2:
            continue
        sha, path = parts[0], parts[1]
        if line[0] == "-":
            drift.append((path, None, sha))
            continue
        pinned = _pinned(workspace, path)
        drift.append((path, sha, pinned))
    return drift


def _pinned(workspace, path):
    """The commit that ``path``'s parent repository (the innermost one holding it) pins."""
    import os
    full = os.path.join(str(workspace), path)
    try:
        top = subprocess.run(["git", "-C", os.path.dirname(full), "rev-parse", "--show-toplevel"],
                             capture_output=True, text=True, timeout=20).stdout.strip()
        if not top:
            return None
        rel = os.path.relpath(full, top)
        return subprocess.run(["git", "-C", top, "rev-parse", f"HEAD:{rel}"],
                              capture_output=True, text=True, timeout=20).stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def drift_note(drift: list) -> str:
    """One warning line for ``submodule_drift``'s list, "" when it is empty."""
    if not drift:
        return ""
    items = [f"{p} at {c[:7]} (pinned {(pin or '?')[:7]})" if c else f"{p} not checked out"
             for p, c, pin in drift]
    shown = items[:4] + ([f"and {len(items) - 4} more"] if len(items) > 4 else [])
    return ("the workspace is off its pins: " + "; ".join(shown) + ". A build from it may "
            "run other code than the pins name: `git submodule update --init --recursive`, "
            "then rebuild (unless you moved them on purpose)")


# CARLA's agents (PythonAPI/carla/agents, the carla_basic pilot) import these at start; a host
# without them crash-loops the pilot (roadmap 077, G38)
AGENT_MODULES = ("shapely", "networkx")
AGENT_FIX = ("sudo apt install python3-shapely python3-networkx, or "
             "python3 -m pip install --user shapely networkx")


def missing_modules(modules, python="python3"):
    """The modules of ``modules`` that do not import under ``python`` (the interpreter the
    stack's pilots run with, first on PATH); [] when that python cannot be run."""
    missing = []
    for m in modules:
        try:
            r = subprocess.run([python, "-c", f"import {m}"], capture_output=True, timeout=30)
        except (OSError, subprocess.SubprocessError):
            return []
        if r.returncode != 0:
            missing.append(m)
    return missing


def agent_findings(settings: dict, missing_fn=None) -> list:
    """``project check``'s finding for a carla_basic pilot on a host without its modules."""
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    users = sorted(k for k, p in pilots.items()
                   if isinstance(p, dict) and p.get("kind") == "carla_basic")
    if not users:
        return []
    missing = (missing_fn or missing_modules)(AGENT_MODULES)
    if not missing:
        return []
    return [Finding("host", f"python3 cannot import {', '.join(missing)}, which CARLA's agents "
                    f"need (the carla_basic pilot{'s' if len(users) > 1 else ''} "
                    f"{', '.join(users)})", AGENT_FIX, refused=True)]


# Autoware 1.5.0's TensorRT; another version rebuilds CenterPoint's engines at every Autoware
# start (minutes; CLAUDE.md, scripts/autoware_tensorrt.bash). A lifetime: run pilot starts
# Autoware for each run (roadmap 077, G54: the ego drove i1 blind while they built).
TENSORRT_FIX = ("just setup-tensorrt in the scensim checkout, then autoware: {tensorrt_lib: "
                "<its lib directory>} in ~/.config/scensim/host.yaml")


def centerpoint_pilots(project, settings: dict) -> list:
    """The autoware pilots that run CenterPoint (its ``args``, or a suite's ``pilot_args``)."""
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    aw = {k for k, p in pilots.items() if isinstance(p, dict) and p.get("kind") == "autoware"}

    def cp(args):
        return isinstance(args, dict) and \
            str(args.get("lidar_detection_model") or "").startswith("centerpoint")
    out = {k for k in aw if cp(pilots[k].get("args"))}
    import yaml
    for f in sorted((Path(project) / "suites").glob("*.yaml")) if project else []:
        try:
            pa = (yaml.safe_load(f.read_text()) or {}).get("pilot_args") or {}
        except (OSError, yaml.YAMLError, AttributeError):
            continue
        out |= {k for k, a in pa.items() if k in aw and cp(a)} if isinstance(pa, dict) else set()
    return sorted(out)


def tensorrt_ok(lib) -> bool:
    return bool(lib) and any(Path(os.path.expanduser(str(lib))).glob("libnvinfer.so.10*"))


def tensorrt_note(project, settings: dict, host: dict) -> str:
    """A warning when a CenterPoint pilot will run on a TensorRT other than Autoware's."""
    users = centerpoint_pilots(project, settings)
    lib = (host.get("autoware") or {}).get("tensorrt_lib")
    if not users or tensorrt_ok(lib):
        return ""
    why = f"autoware.tensorrt_lib {lib} has no libnvinfer.so.10" if lib else \
        "autoware.tensorrt_lib is not set"
    return (f"the pilot{'s' if len(users) > 1 else ''} {', '.join(users)} run CenterPoint and "
            f"{why}: its engines are rebuilt at every Autoware start (minutes; each run with "
            f"lifetime: run). Fix: {TENSORRT_FIX}")


# Issue 216: Autoware rebuilds every cached engine whose plan another TensorRT built, and two
# autoware pilots on one data_path rebuild the same files at once (about 38 GB of RAM per
# default-profile pilot on a 60 GB host, 2026-11-29). A plan names its builder in its header:
# b"ftrt" at 0, then major, minor, patch, build at bytes 24..27 (TensorRT 10.8.0.43 and
# 10.9.0.34 seen). The layout is not documented, so anything else reads as unknown.
TRT_MAGIC = b"ftrt"
TRT_VERSION_AT = 24
FIRST_BUILD_GB = 38   # one default-profile pilot's first start, 139, 2026-11-29 (issue 216)
ENGINE_FIX = ("start one pilot alone first and keep it up until its console reads "
              "'(0 pending)', so the others load its engines; delete stale engines no pilot uses")


def engine_trt_version(path):
    """The TensorRT version (major, minor, patch, build) that built the plan at ``path``, or
    None when it is not a plan this reader knows."""
    try:
        with open(path, "rb") as f:
            head = f.read(TRT_VERSION_AT + 4)
    except OSError:
        return None
    if len(head) < TRT_VERSION_AT + 4 or head[:4] != TRT_MAGIC:
        return None
    return tuple(head[TRT_VERSION_AT:TRT_VERSION_AT + 4])


def runtime_trt_version(lib):
    """The runtime's (major, minor, patch) in ``lib`` (autoware.tensorrt_lib), from a file name
    that carries it: NVIDIA's wheel ships libnvinfer.so.10 beside
    libnvinfer_builder_resource.so.<x>.<y>.<z> (scripts/autoware_tensorrt.bash); an
    install may name libnvinfer.so.<x>.<y>.<z> itself. None when neither is there."""
    if not lib:
        return None
    for p in sorted(Path(os.path.expanduser(str(lib))).glob("libnvinfer*.so.*")):
        m = re.fullmatch(r"libnvinfer(?:_builder_resource)?\.so\.(\d+)\.(\d+)\.(\d+)", p.name)
        if m:
            return tuple(int(x) for x in m.groups())
    return None


def cached_engines(data_path) -> list:
    """The engines Autoware 1.5.0 caches under ``data_path``: <model>/<stem>.engine beside its
    <stem>.onnx. Other names (an older Autoware's *.fp16-batch6.engine) are not loaded."""
    root = Path(os.path.expanduser(str(data_path)))
    return sorted(p for p in root.glob("*/*.engine") if p.with_suffix(".onnx").is_file())


def autoware_data_paths(settings: dict) -> dict:
    """Each autoware pilot's data_path (its args', else ~/autoware_data) -> its pilots."""
    pilots = settings.get("pilots") if isinstance(settings.get("pilots"), dict) else {}
    out = {}
    for k, p in sorted(pilots.items()):
        if not (isinstance(p, dict) and p.get("kind") == "autoware"):
            continue
        args = p.get("args") if isinstance(p.get("args"), dict) else {}
        path = Path(os.path.expanduser(str(args.get("data_path") or "~/autoware_data")))
        out.setdefault(path, []).append(k)
    return out


def mem_available_gb():
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) / 1048576
    except (OSError, ValueError, IndexError):
        pass
    return None


def _and(names) -> str:
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]


def engine_note(settings: dict, host: dict, mem_gb=None) -> str:
    """A warning when the autoware pilots' cached engines were built by another TensorRT than
    the one they run (issue 216): each pilot that loads them rebuilds them at its start, and
    pilots sharing a data_path do it at once, into the same files. "" when the engines are
    current, or when the runtime is unknown (tensorrt_note covers an unset tensorrt_lib)."""
    runtime = runtime_trt_version((host.get("autoware") or {}).get("tensorrt_lib"))
    if runtime is None:
        return ""
    v = ".".join(str(x) for x in runtime)
    parts, shared = [], False
    for path, users in autoware_data_paths(settings).items():
        stale = stale_engines(path, runtime)
        if not stale:
            continue
        who = (f"the autoware pilot {users[0]} runs" if len(users) == 1 else
               f"the autoware pilots {_and(users)} share it and run")
        text = f"{path} holds engines {', '.join(stale)}, and {who} TensorRT {v}: "
        if len(users) > 1:
            shared = True
            text += ("the stack starts them one at a time, so the first rebuilds them and "
                     "the others load them (issue 216)")
        else:
            text += "it rebuilds them at its start"
        parts.append(text)
    if not parts:
        return ""
    gb = (mem_gb or mem_available_gb)()
    mem = f" ({gb:.0f} GB available)" if gb is not None else ""
    note = "; ".join(parts) + (f". A first build took about {FIRST_BUILD_GB} GB of RAM per "
                               f"default-profile pilot on a 60 GB host{mem}")
    return note + (f". Fix: {ENGINE_FIX}" if shared else "")


def stale_engines(data_path, runtime) -> list:
    """The cached engines under ``data_path`` that runtime ``runtime`` (major, minor, patch)
    would rebuild: "<model>/<file> (TensorRT x.y.z)", or "(an unreadable header)"."""
    out = []
    for e in cached_engines(data_path):
        built = engine_trt_version(e)
        if built is None:
            out.append(f"{e.parent.name}/{e.name} (an unreadable header)")
        elif tuple(built[:3]) != runtime:
            out.append(f"{e.parent.name}/{e.name} (TensorRT "
                       f"{'.'.join(str(x) for x in built[:3])})")
    return out


def engines_unclean(data_path, runtime) -> str:
    """Why the engines under ``data_path`` would be built at a start under ``runtime`` (issue
    216): an unknown runtime, no cached engine (a first start), or stale ones; "" when every
    cached engine is current."""
    if runtime is None:
        return "the runtime's TensorRT version is unknown (autoware.tensorrt_lib unset or unnamed)"
    if not cached_engines(data_path):
        return f"{data_path} holds no cached engine yet (a first start)"
    stale = stale_engines(data_path, runtime)
    if stale:
        v = ".".join(str(x) for x in runtime)
        return f"{data_path} holds engines {', '.join(stale)}, and the runtime is TensorRT {v}"
    return ""


def newest_engine_mtime(data_path):
    """The latest mtime of a cached engine under ``data_path``, None with none."""
    times = []
    for e in cached_engines(data_path):
        try:
            times.append(e.stat().st_mtime)
        except OSError:
            pass
    return max(times) if times else None


def entry_data_path(entry: dict) -> Path:
    """An autoware pilot entry's data_path: its args', else ~/autoware_data."""
    args = entry.get("args") if isinstance(entry.get("args"), dict) else {}
    return Path(os.path.expanduser(str(args.get("data_path") or "~/autoware_data")))


def engine_groups(entries, tensorrt_lib) -> dict:
    """The autoware pilot entries (a stack's ``pilot_entries``, in the testbench's order)
    grouped by data_path: ``{path: {pilots, serial, why}}`` (issue 216). A group of two or more
    is serial when its engines would be built at the start (``engines_unclean``): then its
    pilots start one at a time, each loading what the one before built."""
    runtime = runtime_trt_version(tensorrt_lib)
    groups = {}
    for e in entries or []:
        if e.get("kind") == "autoware":
            groups.setdefault(entry_data_path(e), []).append(e["entity"])
    out = {}
    for path, names in groups.items():
        why = engines_unclean(path, runtime) if len(names) > 1 else ""
        out[path] = {"pilots": names, "serial": bool(why), "why": why}
    return out
