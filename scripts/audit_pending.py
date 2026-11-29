#!/usr/bin/env python3
"""Issue 065's audit: which past runs were judged while a pilot's launch still had composables
loading. Read-only: it opens run records and pilot consoles, and writes nothing.

    python3 scripts/audit_pending.py <log root> [<log root> ...] [--all] [--json]

A log root holds `<project>/runs/<run id>/` (the host setting `logs`, default
~/.local/state/scensim/logs, or an archive of it). For every run, each pilot that has a launch
(`autoware`, `launch`) is read from its console, the same file readiness reads: a stack pilot's
`<root>/<project>/stacks/<stack id>/proc/pilot-<entity>/console.log`, a run pilot's
`<run>/logs/pilot-<entity>/console.log`.

- play_launch: its `Startup: ... composable a/b loaded (k pending)` lines (every 10 s, stamped),
  its "still constructing" lines (the pending composables' names), and `Startup complete` or
  `STARTUP_SUMMARY` (the load finished).
- ros2 launch: every `Instantiate class` against every `Loaded node` / `Failed to load node`
  reply, up to the first stamped line after the pilot's ready (its replies carry no time).

A run is flagged when its pilot had composables pending at `pilot.ready` (else `run.start`) or at
any progress line before `run.end`. For each flagged pilot: loaded/declared at ready, the most
pending during the run, how long after ready the load finished (`past the end` when it did not
before `run.end`), and the names. Runs and pilots it could not read are listed, never skipped.
Exit 0 when nothing is flagged, 1 when something is, 2 on bad arguments.
"""
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

LAUNCH_KINDS = ("autoware", "launch")
_STAMP = r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?)Z\s"
PL_PROGRESS = re.compile(_STAMP + r".*\bStartup: .*\bcomposable (\d+)/(\d+) loaded \((\d+) pending\)")
PL_DONE = re.compile(_STAMP + r".*(\bStartup complete\b|\bSTARTUP_SUMMARY )")
PL_CONSTRUCTING = re.compile(_STAMP + r".*'composable:([^']+)' still constructing")
PL_ANY = re.compile(_STAMP)
ROS_START = re.compile(r"^\[INFO\] \[launch\]: All log files can be found below ")
ROS_STAMPED = re.compile(r"^\[[^\]]+\]\s+\[[A-Z]+\]\s+\[(\d+(?:\.\d+)?)\]")
ROS_INSTANTIATE = re.compile(r"\[INFO\]\s+\[\d+(?:\.\d+)?\]\s+\[[^\]]+\]:\s+Instantiate class: ")
ROS_REPLY = re.compile(r"Loaded node '[^']+' in container '|Failed to load node '")


def _t(stamp: str) -> float:
    whole, _, frac = stamp.partition(".")
    t = datetime.strptime(whole, "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc).timestamp()
    return t + (float("0." + frac) if frac else 0.0)


def _events(rd: Path) -> dict:
    ev = {"ready": {}}
    path = rd / "timeline.jsonl"
    if not path.is_file():
        return ev
    for line in path.read_text(errors="replace").splitlines():
        try:
            e = json.loads(line)
        except ValueError:
            continue
        kind = e.get("event")
        if kind in ("run.start", "run.end") and kind not in ev:
            ev[kind] = e.get("t_wall")
        elif kind == "pilot.ready":
            ev["ready"].setdefault(e.get("entity"), e.get("t_wall"))
    return ev


def read_play_launch(lines, ready, end) -> dict:
    """The load as play_launch reports it, relative to ``ready`` and ``end`` (wall times)."""
    prog, done, names = [], None, {}
    for line in lines:
        m = PL_PROGRESS.match(line)
        if m:
            prog.append((_t(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))))
            continue
        m = PL_DONE.match(line)
        if m and done is None:
            done = _t(m.group(1))
            continue
        m = PL_CONSTRUCTING.match(line)
        if m:   # first said: it repeats every 30 s while the composable constructs
            names.setdefault(m.group(2), _t(m.group(1)))
    if not prog and done is None:
        return {}
    before = [p for p in prog if p[0] <= ready]
    during = [p for p in prog if ready < p[0] <= end]
    finished = done
    if finished is None:   # the first progress line with nothing pending
        finished = next((p[0] for p in prog if p[3] == 0), None)
    at_ready = (before[-1][1], before[-1][2]) if before else None
    pending_at_ready = (before[-1][3] if before else 0) if (finished is None or finished > ready) else 0
    if finished is not None and finished <= ready:
        at_ready = (at_ready[1], at_ready[1]) if at_ready else at_ready
    max_during = max((p[3] for p in during), default=None)
    if finished is not None and finished <= ready:
        max_during = 0 if during else max_during
    still = sorted(n for n, t in names.items() if t <= end and (finished is None or t < finished))
    return {"launcher": "play_launch", "at_ready": at_ready, "pending_at_ready": pending_at_ready,
            "max_during": max_during, "finished": finished, "names": still}


def read_ros2_launch(lines, ready, end=None) -> dict:
    """The load as ros2 launch's console shows it: instantiations against replies, up to the
    first stamped line after ``ready``."""
    taken = answered = 0
    at_ready = None
    seen = False
    for line in lines:
        m = ROS_STAMPED.match(line)
        if m and at_ready is None and float(m.group(1)) > ready:
            at_ready = (answered, taken)
        if ROS_INSTANTIATE.search(line):
            taken += 1
            seen = True
        elif ROS_REPLY.search(line):
            answered += 1
            seen = True
    if not seen:
        return {}
    if at_ready is None:
        at_ready = (answered, taken)
    # more replies than instantiations: some containers' own output never reaches the console
    # (118: 127 replies, 107 instantiations), so the counts show no pending load but cannot
    # rule one out
    pending = max(0, at_ready[1] - at_ready[0])
    note = (f"more replies than instantiations in the console ({at_ready[0]} against "
            f"{at_ready[1]}): the counts are incomplete" if at_ready[0] > at_ready[1] else "")
    # its replies carry no time: a load pending at ready finished at an unknown time, or never
    finished = ready if pending == 0 else ("unknown" if answered >= taken else None)
    return {"launcher": "ros2 launch", "at_ready": at_ready, "pending_at_ready": pending,
            "max_during": None, "finished": finished, "names": [], "note": note}


def _is_start(line) -> bool:
    return bool(ROS_START.match(line)) or ("Step 1/" in line and "Parsing launch file" in line)


def _line_time(line):
    m = PL_ANY.match(line)
    if m:
        return _t(m.group(1))
    m = ROS_STAMPED.match(line)
    return float(m.group(1)) if m else None


def launch_at(lines, t):
    """The console's launch instance that was running at wall time ``t``: from the last start
    at or before ``t`` (a respawned pilot appends a new one) up to the next start. A start whose
    time is unknown (ros2 launch's own line has none) takes the next stamped line's."""
    starts = [i for i, x in enumerate(lines) if _is_start(x)]
    if not starts:
        return lines
    def when(i):
        for x in lines[i:i + 50]:
            w = _line_time(x)
            if w is not None:
                return w
        return None
    chosen = starts[0]
    for i in starts:
        w = when(i)
        if w is not None and w <= t:
            chosen = i
    nxt = [i for i in starts if i > chosen]
    return lines[chosen:nxt[0] if nxt else len(lines)]


def audit_pilot(console: Path, ready, end, start=None) -> dict:
    lines = launch_at(console.read_text(errors="replace").splitlines(),
                      start if start is not None else ready)
    if any(ROS_START.match(x) for x in lines[:1]):
        return read_ros2_launch(lines, ready, end)
    return read_play_launch(lines, ready, end) or read_ros2_launch(lines, ready, end)


def audit(*roots):
    """``(rows, missing)``: one row per pilot with a launch that was read, and what could not be
    read, each with why."""
    rows, missing = [], []
    for root in map(Path, roots):
        for rd in sorted(root.glob("*/runs/*")):
            if not rd.is_dir():
                continue
            project = rd.parent.parent.name
            try:
                res = json.loads((rd / "result.json").read_text())
            except (OSError, ValueError) as e:
                missing.append({"run": rd.name, "project": project, "pilot": None,
                                "why": f"result.json unreadable ({type(e).__name__})", "dir": str(rd)})
                continue
            pilots = {e: p for e, p in (res.get("pilots") or {}).items()
                      if isinstance(p, dict) and p.get("kind") in LAUNCH_KINDS}
            if not pilots:
                continue
            ev = _events(rd)
            if ev.get("run.start") is None or ev.get("run.end") is None:
                missing.append({"run": rd.name, "project": project, "pilot": None,
                                "why": "timeline.jsonl has no run.start or run.end", "dir": str(rd)})
                continue
            sid = (res.get("provenance") or {}).get("stack_id") or res.get("stack_id")
            for ent, p in pilots.items():
                life = p.get("lifetime", "stack")
                if life == "run":
                    console = rd / "logs" / f"pilot-{ent}" / "console.log"
                else:
                    console = root / project / "stacks" / str(sid) / "proc" / f"pilot-{ent}" / "console.log"
                base = {"run": rd.name, "project": project, "pilot": ent, "verdict": res.get("verdict"),
                        "lifetime": life, "console": str(console)}
                if not console.is_file():
                    missing.append(dict(base, why=f"no pilot console at {console}"))
                    continue
                ready = ev["ready"].get(ent) or ev["run.start"]
                got = audit_pilot(console, ready, ev["run.end"], ev["run.start"])
                if not got:
                    missing.append(dict(base, why="its console reports no composable load"))
                    continue
                fin = got["finished"]
                if fin == "unknown":
                    until = "unknown"
                elif fin is None or fin > ev["run.end"]:
                    until = None
                else:
                    until = max(0.0, fin - ready)
                row = dict(base, launcher=got["launcher"], at_ready=got["at_ready"],
                           max_during=got["max_during"], names=got["names"], pending_until=until,
                           note=got.get("note", ""))
                row["flagged"] = bool(got["pending_at_ready"] or (got["max_during"] or 0) > 0)
                if row["flagged"] and isinstance(fin, float) and fin <= ready:
                    row["flagged"] = False
                rows.append(row)
    return rows, missing


def _fmt(r) -> str:
    ar = f"{r['at_ready'][0]}/{r['at_ready'][1]}" if r.get("at_ready") else "-"
    u = r["pending_until"]
    until = "past the end" if u is None else (u if isinstance(u, str) else f"{u:.0f} s")
    names = ", ".join(n.rsplit("/", 1)[-1] for n in r["names"]) or "-"
    return (f"| {r['run']} | {r['project']} | {r['verdict']} | {r['pilot']} | {r['lifetime']} | "
            f"{r['launcher']} | {ar} | {r['max_during'] if r['max_during'] is not None else '-'} | "
            f"{until} | {names} |")


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    show_all, as_json = "--all" in argv, "--json" in argv
    roots = [a for a in argv if not a.startswith("--")]
    bad = [a for a in argv if a.startswith("--") and a not in ("--all", "--json")]
    if not roots or bad:
        print((__doc__ or "").split("\n\n")[1], file=sys.stderr)
        return 2
    rows, missing = audit(*roots)
    flagged = [r for r in rows if r["flagged"]]
    if as_json:
        print(json.dumps({"rows": rows if show_all else flagged, "missing": missing}, indent=1))
    else:
        print(f"{len(rows)} pilot launches read; {len(flagged)} judged with composables pending; "
              f"{len(missing)} not readable")
        print("| run | project | verdict | pilot | lifetime | launcher | loaded at ready | "
              "most pending during | load finished after ready | pending |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for r in (rows if show_all else flagged):
            print(_fmt(r))
        noted = [r for r in rows if r.get("note")]
        if noted:
            print(f"\n{len(noted)} pilot launches not flagged whose counts are incomplete "
                  f"(e.g. {noted[0]['run']}: {noted[0]['note']})")
        if missing:
            print("\nnot readable:")
            for m in missing:
                print(f"- {m['run']} ({m['project']}) {m['pilot'] or ''}: {m['why']}")
    return 1 if flagged else 0


if __name__ == "__main__":
    sys.exit(main())
