#!/usr/bin/env python3
"""Label the runs whose pilot drove on the car's true pose (scensim issues 202, 229).

    scripts/label_truth_fed.py <dir>... [--dry-run] [--list <file.md>]

Before issue 202 the simple pilot read the car's true pose (/carla/ground_truth/odom on CARLA,
/ground_truth/odom on Isaac); no setting changed that. Those runs are kept, not re-run: each
gets a LABEL-truth-fed.md beside its result.json, and every scensim tool that cites runs as an
evaluation (scensim.results.not_evaluable) refuses a labelled one. The run's own files are not
touched, and an existing label is never overwritten.

A run is truth-fed when its result.json (found anywhere under the directories given) is not
already marked a debug run (`debug: [pilot_truth_pose]`) and either one of its pilots is a
`carla_basic` one (CARLA's BasicAgent on CARLA's true state, issue 229), or it has no
`pose_source` (results from after issue 202 say where each pilot's pose came from) and one of
its pilots is a `simple` one or names `ground_truth` among its inputs (a launch pilot running
simple_pilot). --list writes the labelled runs as a Markdown list, for the issue.
"""
import argparse
import json
import os
import sys
from datetime import date
from pathlib import Path

LABEL = "LABEL-truth-fed.md"


def why(run_dir):
    """Why the run at run_dir drove on the true pose, or None."""
    try:
        r = json.loads((Path(run_dir) / "result.json").read_text())
    except (OSError, ValueError):
        return None
    if not isinstance(r, dict) or "pilot_truth_pose" in (r.get("debug") or []):
        return None   # already marked a debug run (issues 202, 229)
    for entity, p in sorted((r.get("pilots") or {}).items()):
        if isinstance(p, dict) and p.get("kind") == "carla_basic":
            return f"pilot {entity}: kind carla_basic, CARLA's true state (issue 229)"
    if "pose_source" in r:
        return None   # after issue 202: its own record says where each pose came from
    for entity, p in sorted((r.get("pilots") or {}).items()):
        if not isinstance(p, dict):
            continue
        if "ground_truth" in (p.get("inputs") or []):
            return f"pilot {entity}: inputs [ground_truth]"
        if p.get("kind") == "simple":
            return f"pilot {entity}: kind simple, before issue 202 (the true pose)"
    return None


def find(roots, read=None):
    """[(run_dir, why)] under roots, sorted by path. `read`, a dict, gets each root's count of
    result.json files."""
    out = []
    for root in map(Path, roots):
        n = 0
        for here, dirs, files in os.walk(root):
            dirs.sort()
            if "result.json" in files:
                n += 1
                w = why(here)
                if w:
                    out.append((Path(here), w))
        if read is not None:
            read[str(root)] = n
    return sorted(out)


def bad_roots(roots, read):
    """A message per root that is gone or holds no run: an empty mount must not read as no
    truth-fed runs."""
    out = []
    for r in roots:
        if not Path(r).is_dir():
            out.append(f"{r}: no such directory")
        elif not read.get(str(Path(r))):
            out.append(f"{r}: no result.json under it")
    return out


def label(run_dir, reason, day):
    """Write the label beside the run's result; False when one is already there."""
    p = Path(run_dir) / LABEL
    if p.exists():
        return False
    p.write_text(
        "# Truth-fed run\n\n"
        "This run's pilot drove on the car's true pose (the simulator's ground truth), not on "
        "the car's own sensors, before scensim #202 and #229 marked such runs as debug runs. "
        "The run is kept as it is; it is not an evaluation, and scensim's tools refuse to cite "
        "it as one.\n\n"
        f"- Why: {reason}\n"
        f"- Labelled: {day} (scripts/label_truth_fed.py)\n")
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dirs", nargs="+", help="directories to search for runs")
    ap.add_argument("--dry-run", action="store_true", help="list, write no label")
    ap.add_argument("--list", help="write the labelled runs as a Markdown list here")
    a = ap.parse_args(argv)
    read = {}
    found = find(a.dirs, read)
    bad = bad_roots(a.dirs, read)
    if bad:
        print("\n".join(bad) + "\nnothing labelled or listed", file=sys.stderr)
        return 2
    day = date.today().isoformat()
    written = 0
    for d, w in found:
        new = False if a.dry_run else label(d, w, day)
        written += new
        print(f"{'would label' if a.dry_run else ('labelled' if new else 'already')}  {d}  ({w})")
    if a.list:
        Path(a.list).write_text("".join(f"- `{d}`: {w}\n" for d, w in found))
    print(f"{sum(read.values())} run(s) read; {len(found)} truth-fed; {written} label(s) "
          "written", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
