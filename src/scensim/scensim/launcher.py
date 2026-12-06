"""One builder for every launcher command line (roadmap 079, step 2).

scensim starts a launch file as a process of its own in four places: the stack itself (`run
--start-stack`), each nested launch of the stack (the world server, a pilot, SSv2's
scenario), a run's own pilots and a run's SSv2. Each goes through `argv`, for either
launcher (`launcher: auto | play_launch | ros2`, the host setting, resolved by
`scensim.tools.launcher`):

- play_launch: `play_launch launch [--web-addr <ip:port> | --disable-web-ui]
  --disable-diagnostics --log-dir <dir> [play_launch-only flags] <target> <args>`;
- ros2: `ros2 launch <target> <args>`, with ROS_LOG_DIR=<dir> in its environment (its nodes
  then write their logs there; step 4 reads that layout).

play_launch-only flags (the web UI, diagnostics, `--container-mode isolated
--composable-respawn on-crash` for Autoware's containers) go to play_launch alone.
"""
LAUNCHERS = ("play_launch", "ros2")

# Autoware's composable containers under play_launch: a crashed component restarts in its
# own process instead of taking its container down (roadmap 079, step 5 decides ros2's)
ISOLATED_CONTAINERS = ("--container-mode", "isolated", "--composable-respawn", "on-crash")

# a pilot's container mode (roadmap 096 B, issue 249): isolated (each composable in its own
# process, a crashed one reloaded) or observable (play_launch's view of shared containers; a
# crashed composable ends its container, and play_launch says the respawn has no effect there)
CONTAINER_MODES = ("isolated", "observable")

# a pilot's play_launch runtime config: the keys it may set, and those scensim owns (its flags
# set them: diagnostics off for nested launches, the composable respawn with the container mode)
CONFIG_KEYS = ("monitoring", "composable_node_loading", "container_readiness", "processes")
CONFIG_OWNED = {"diagnostics": "scensim turns diagnostics off for a nested launch (077 G59)",
                # 133, 2026-12-03: it once filled a disk (169 GB from one stack) and scensim
                # has no contracts for it; a real use comes back through the user
                "interception": "LD_PRELOAD interception once filled a disk and scensim has "
                                "no contracts for it"}
CONFIG_OWNED_LOADING = ("composable_respawn",)


def container_flags(mode=None, config=None) -> tuple:
    """play_launch's flags for a pilot's containers: `mode` (None: isolated) and its runtime
    `config` (a path, or None)."""
    mode = mode or "isolated"
    if mode not in CONTAINER_MODES:
        raise ValueError(f"container_mode {mode!r}: one of {', '.join(CONTAINER_MODES)}")
    flags = ISOLATED_CONTAINERS if mode == "isolated" else ("--container-mode", "observable")
    return flags + (("--config", str(config)) if config else ())


def config_problems(path) -> list:
    """What a pilot's play_launch config may not set, each named; [] when it is fine."""
    import yaml   # noqa: PLC0415
    try:
        doc = yaml.safe_load(open(path).read())
    except (OSError, yaml.YAMLError) as e:
        return [f"cannot be read ({e})"]
    if doc is None:
        return []
    if not isinstance(doc, dict):
        return ["is not a mapping of play_launch's runtime settings"]
    out = []
    for k in doc:
        if k in CONFIG_OWNED:
            out.append(f"sets {k}, which scensim owns: {CONFIG_OWNED[k]}")
        elif k not in CONFIG_KEYS:
            out.append(f"sets {k}, not one of play_launch's runtime settings "
                       f"({', '.join(CONFIG_KEYS)}): the web address, the log directory and "
                       "the like are scensim's flags")
    loading = doc.get("composable_node_loading")
    if isinstance(loading, dict):
        for k in loading:
            if any(k.startswith(o) for o in CONFIG_OWNED_LOADING):
                out.append(f"sets composable_node_loading.{k}, which scensim owns: the "
                           "container_mode key sets it (isolated: on-crash)")
    return out


def argv(launcher, target, args=None, log_dir=None, web_port=None, web_host="127.0.0.1",
         play_launch_flags=(), diagnostics=False):
    """``(argv, env)``: the command line that launches ``target`` (``[package, file]`` or
    ``[path]``) with ``args`` (``{name: value}``, or ``name:=value`` words), logging under
    ``log_dir``, and the environment it needs beyond the caller's. ``web_port``: play_launch's
    web UI there (None: none); ``play_launch_flags``: flags only play_launch takes;
    ``diagnostics``: play_launch's /diagnostics recording (off for nested launches, G59)."""
    if launcher not in LAUNCHERS:
        raise ValueError(f"launcher {launcher!r}: one of {', '.join(LAUNCHERS)}")
    words = _words(args)
    env = {}
    if launcher == "play_launch":
        cmd = ["play_launch", "launch"]
        cmd += ["--web-addr", f"{web_host}:{web_port}"] if web_port else ["--disable-web-ui"]
        if not diagnostics:
            cmd.append("--disable-diagnostics")  # read by nothing, unbounded (077 G59)
        if log_dir is not None:
            cmd += ["--log-dir", str(log_dir)]
        cmd += list(play_launch_flags)
    else:
        cmd = ["ros2", "launch"]
        if log_dir is not None:
            env["ROS_LOG_DIR"] = str(log_dir)
    return cmd + [str(t) for t in target] + words, env


def _words(args):
    if args is None:
        return []
    if isinstance(args, dict):
        out = []
        for k, v in args.items():
            out.append(f"{k}:={_text(v)}")
        return out
    return [str(a) for a in args]


def _text(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    return "" if value is None else str(value)


def of(record) -> str:
    """The launcher a stack record (stack.json) names; play_launch for a record written
    before roadmap 079."""
    name = (record or {}).get("launcher") or "play_launch"
    return name if name in LAUNCHERS else "play_launch"


def command(launcher, target, args=None, log_dir=None, **kw):
    """`argv` as one command line: its environment, if any, as an `env NAME=value` prefix
    (for callers that start a plain argv: ExecuteProcess, subprocess)."""
    cmd, env = argv(launcher, target, args, log_dir, **kw)
    return (["env"] + [f"{k}={v}" for k, v in env.items()] + cmd) if env else cmd


# --- stopping a launch (issue #180) --------------------------------------------------------

LEADER_GRACE = 15.0   # s for a launch to stop its own children: ros2 launch's SIGTERM at 5 s,
                      # its SIGKILL at 10 s, with a margin
TERM_WAIT = 10.0      # s after the group's SIGTERM
KILL_WAIT = 5.0       # s after the group's SIGKILL


def sigint_ignored(pid) -> bool:
    """Whether ``pid`` has SIGINT ignored (its /proc status SigIgn, bit 2): a launch started as
    a script's background job (`cmd &`) inherits that, and `ros2 launch` keeps it (#180).
    False for a process that is gone."""
    try:
        with open(f"/proc/{int(pid)}/status") as f:
            for line in f:
                if line.startswith("SigIgn:"):
                    return bool(int(line.split()[1], 16) & 0x2)
    except (OSError, ValueError):
        pass
    return False


def _running(pid) -> bool:
    """Whether ``pid`` is a live process, not gone and not a zombie."""
    try:
        with open(f"/proc/{int(pid)}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, ValueError, IndexError):
        return False


def first_signal(pid):
    """The signal a launch is stopped with: SIGINT, its Ctrl-C, unless it ignores SIGINT; then
    SIGTERM, which a launch shuts down on the same way (ros2 launch, play_launch; rclcpp and
    rclpy nodes, and scensim's Rust servers, take both)."""
    import signal
    return signal.SIGTERM if sigint_ignored(pid) else signal.SIGINT


def stop(procs, grace=LEADER_GRACE, term_wait=TERM_WAIT, kill_wait=KILL_WAIT) -> bool:
    """Stop each launch (a ``subprocess.Popen`` or a pid, the leader of its own process group)
    as #180 rules, all at once. First the launch alone, by ``first_signal``: it stops its own
    children and does not respawn them, where a group SIGINT reaches the children of a launch
    that ignores SIGINT and that launch respawns them. Its group is stopped when none of it is
    left, not when the launch exits, so the launch gets ``grace`` s. Whatever is left in a
    group then gets the group's SIGTERM (``term_wait`` s), then its SIGKILL (``kill_wait``).
    True when every group is gone. A wrapper in front of a launch must ``exec`` it, so that
    the pid is the launch's own (scensim's autoware_env.bash and overlay_env.bash do; the
    play_launch command's Python wrapper passes the signal on)."""
    import os
    import signal
    import time
    from scensim import groups
    procs = [p for p in procs if p is not None]
    pids = [getattr(p, "pid", p) for p in procs]

    def left():
        # the group first, then the poll (issue 216): group_alive excludes zombies, so a leader
        # that exits between the two leaves its group "gone"; polled after, it is reaped then,
        # and its returncode is set before stop() returns
        live = [pid for pid in pids if groups.group_alive(pid)]
        for p in procs:
            if hasattr(p, "poll"):
                p.poll()   # reap the leader
        return live

    def wait(live, seconds):
        deadline = time.time() + seconds
        while live and time.time() < deadline:
            time.sleep(0.05)
            live = left()
        return live

    live = left()
    signalled = False
    for pid in live:
        if not _running(pid):
            continue   # the launch is gone and left its children: the group's turn at once
        try:
            os.kill(pid, first_signal(pid))   # the launch alone
            signalled = True
        except (ProcessLookupError, PermissionError):
            pass
    if signalled:
        live = wait(live, grace)
    for sig, seconds in ((signal.SIGTERM, term_wait), (signal.SIGKILL, kill_wait)):
        if not live:
            return True
        for pid in live:
            try:
                os.killpg(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        live = wait(live, seconds)
    return not live
