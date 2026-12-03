#!/usr/bin/env python3
"""The issue and phase migration planner (docs/design/pr-workflow-and-github-issues.md, rollout
step 4), and its creating run.

    python3 scripts/migrate_issues.py [--root DIR] [--json]
    python3 scripts/migrate_issues.py --create --repo OWNER/NAME --log FILE.jsonl

Reads docs/issues/README.md and the open issue docs, docs/roadmap/README.md and the active phases'
docs, and scripts/gh_labels.yaml, and prints every label and issue it would create on GitHub,
then the counts. It creates nothing and opens no connection: the user reviews the count first
(each creation notifies watchers), and the creating step comes after that review.

`--create` is that step, run once (through `gh`): labels, then issues, then phases. It writes
one JSON line per creation to the log right after the API call succeeds (kind, old id: the label,
doc-NNN or phase-NNN, GitHub number, URL, time), so a run that dies leaves an exact record. A
rerun skips what the log holds and, by title, what GitHub already has (logged as `found`).

- An issue is open unless its status starts with fixed, closed, not a defect, diagnosed or
  explained; those stay files only. Each open one becomes `doc-NNN: <its doc's title>`, its body
  the summary, severity, status and a link to the file (`#N` means GitHub from the cutover).
- P- is the severity. C-limitation for a known limit, C-measurement for a record, else C-bug.
  S-parked (parked), S-held (held, on hold), S-blocked, S-needs-ruling from the status, and
  S-needs-ruling in place of P- while the severity is still to be judged. A- from
  words in the title, summary and file name; the dry run is where a wrong guess is caught.
- A phase is active when it is a research track, or when no track names it and its status is
  not done, complete, released, superseded, folded, deferred or parked. Each becomes one
  C-tracking issue, its steps (`Step`, `Item` or `Part` headings) as boxes; a phase a track
  names is that track's item and keeps its doc as history (the roadmap README).
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

REPO_URL = "https://github.com/NEWSLabNTU/scensim/blob/main/"
ROW = re.compile(r"^\| \[(\d{3})\]\(([^)]+)\) \| (.*) \| ([^|]*) \| ([^|]*) \|\s*$")
CLOSED = ("fixed", "closed", "not a defect", "diagnosed", "explained")
PHASE = re.compile(r"^- \[(\d{3}): ([^\]]+)\]\(([^)]+)\)\s*(.*)$")
DONE = ("done", "complete", "released", "superseded", "folded", "deferred", "parked")
STEP = re.compile(r"^#{2,4} ((?:Step|Item|Part)\b.*)$")

# A- from words; a word at a boundary, lower case
AREAS = [
    ("A-isaac", r"isaac|usd|physx|kit"),
    ("A-carla", r"carla(?! vehicle bridge)|town0\d"),
    ("A-acb", r"acb|acb_bridge|pedal map"),
    ("A-aib", r"aib|rig\b"),
    ("A-ecu", r"ecu|esc\b|abs\b|brake module|power steering"),
    ("A-spec", r"vehicle spec|spec_hash|sim_vehicle_spec"),
    ("A-protocol", r"protocol|world server|zmq"),
    ("A-batch", r"batch|replay|agreement"),
    ("A-sampler", r"sampler|claim|sampling"),
    ("A-launch", r"launch|recipe|play_launch|stack|bg-av|ego-av"),
    ("A-agent", r"agent|relay"),
    ("A-ci", r"\bgate\b|pytest|test lane|isaac lane|\bci\b"),
    ("A-docs", r"\bdocs?\b|tutorial|readme"),
    ("A-testing", r"verdict|judge|physical_verdict|testbench|suite|claim"),
    ("A-bridge", r"\bbridge\b|ssv2|scenario_world_bridge"),
]


def load_labels(root):
    data = yaml.safe_load((Path(root) / "scripts" / "gh_labels.yaml").read_text())
    out = []
    for fam in data["families"].values():
        for name, desc in fam["labels"].items():
            out.append({"name": name, "color": fam["color"], "description": desc})
    return out


def is_open(status):
    s = status.strip().lower()
    return not s.startswith(CLOSED)


def title_of(doc, num):
    for line in doc.splitlines():
        if line.startswith("# "):
            return re.sub(r"^\d{3}:\s*", "", line[2:].strip())
    return f"issue {num}"


def kind_of(status):
    s = status.lower()
    if "known limit" in s:
        return "C-limitation"
    if "record" in s:
        return "C-measurement"
    return "C-bug"


def holds_of(status):
    s = status.lower()
    out = []
    if "parked" in s:
        out.append("S-parked")
    if "on hold" in s or re.search(r"\bheld\b(?! to\b)", s):  # "held to 28 m/s" is a speed
        out.append("S-held")
    if "blocked" in s:
        out.append("S-blocked")
    if "needs ruling" in s or "waits for the user" in s:
        out.append("S-needs-ruling")
    return out


def areas_of(text):
    t = text.lower()
    return [a for a, pat in AREAS if re.search(pat, t)]


def priority_of(severity):
    s = severity.strip().lower()
    return {"high": "P-high", "medium": "P-medium", "low": "P-low"}.get(s.split()[0] if s else "")


def plan_issues(root):
    issues_dir = Path(root) / "docs" / "issues"
    out = []
    for line in (issues_dir / "README.md").read_text().splitlines():
        m = ROW.match(line)
        if not m:
            continue
        num, fname, summary, severity, status = (g.strip() for g in m.groups())
        if not is_open(status):
            continue
        path = issues_dir / fname
        doc = path.read_text() if path.is_file() else ""
        title = title_of(doc, num)
        labels = [kind_of(status)] + holds_of(status) + areas_of(f"{title} {summary} {fname}")
        p = priority_of(severity)
        labels.append(p or "S-needs-ruling")  # no severity yet: the user ranks it
        rel = f"docs/issues/{fname}"
        body = (f"{summary}\n\n"
                f"Severity: {severity}. Status when migrated: {status}\n\n"
                f"Migrated from doc-{num}: [{rel}]({REPO_URL}{rel}), which stays as history. "
                f"Diagnoses, measurements and results follow as comments.")
        out.append({"doc": f"doc-{num}", "title": f"doc-{num}: {title}", "labels": labels,
                    "body": body})
    return out


def plan_phases(root):
    road = Path(root) / "docs" / "roadmap"
    out = []
    section = ""
    lines = (road / "README.md").read_text().splitlines()
    # the phases a research track names: the track's items, their docs history (README)
    named = set()
    in_tracks = False
    for line in lines:
        if line.startswith("## "):
            in_tracks = line[3:].lower().startswith("research tracks")
        m = PHASE.match(line)
        if in_tracks and m:
            named |= set(re.findall(r"\b(\d{3})\b", m.group(4)))
    for line in lines:
        if line.startswith("## "):
            section = line[3:].lower()
            continue
        m = PHASE.match(line)
        if not m:
            continue
        num, title, fname, rest = m.groups()
        if num in named:
            continue
        rest = rest.lstrip("—- ").strip()
        bold = re.match(r"\*\*([^*]+)\*\*", rest)
        status = bold.group(1).strip() if bold else ""
        if section.startswith("research tracks"):
            status = status or "track"
        elif not status or status.lower().startswith(DONE) or rest.lower().startswith("superseded"):
            continue
        path = road / fname
        doc = path.read_text() if path.is_file() else ""
        steps = [s.group(1).strip() for s in map(STEP.match, doc.splitlines()) if s]
        labels = ["C-tracking"] + holds_of(status) + areas_of(f"{title} {fname}")
        rel = f"docs/roadmap/{fname}"
        boxes = "\n".join(f"- [ ] {s}" for s in steps) or "(work items listed at the cutover)"
        body = (f"Phase {num}: {title}. Its design record: [{rel}]({REPO_URL}{rel}).\n\n"
                f"Status when migrated: {status}\n\n{boxes}")
        out.append({"doc": f"roadmap-{num}", "title": f"Phase {num}: {title}", "labels": labels,
                    "body": body})
    return out


def plan(root):
    root = Path(root)
    return {"labels": load_labels(root), "issues": plan_issues(root),
            "phases": plan_phases(root)}


def number_of(url):
    """The issue number at the end of an issue's URL, as `gh issue create` prints it."""
    return int(url.strip().rstrip("/").rsplit("/", 1)[1])


class GhClient:
    """GitHub through the `gh` CLI, for one repository. A creation waits a second first:
    GitHub's secondary rate limit asks for that between requests that notify."""

    def __init__(self, repo):
        self.repo = repo

    def _gh(self, *args):
        return subprocess.run(["gh", *args, "--repo", self.repo], check=True,
                              capture_output=True, text=True).stdout

    def labels(self):
        out = self._gh("label", "list", "--limit", "1000", "--json", "name")
        return {lab["name"] for lab in json.loads(out)}

    def issues(self):
        out = self._gh("issue", "list", "--state", "all", "--limit", "5000",
                       "--json", "number,title,url")
        return {i["title"]: (i["number"], i["url"]) for i in json.loads(out)}

    def create_label(self, label):
        time.sleep(1)
        self._gh("label", "create", label["name"], "--color", label["color"],
                 "--description", label["description"])
        return f"https://github.com/{self.repo}/labels/{label['name']}"

    def create_issue(self, title, body, labels):
        time.sleep(1)
        args = ["issue", "create", "--title", title, "--body", body]
        for name in labels:
            args += ["--label", name]
        url = self._gh(*args).strip()
        return number_of(url), url


def create(p, gh, log_path):
    """Create the plan's labels, issues and phases on GitHub, logging each as it is made."""
    log_path = Path(log_path)
    done = set()
    if log_path.is_file():
        for line in log_path.read_text().splitlines():
            if line.strip():
                rec = json.loads(line)
                done.add((rec["kind"], rec["old"]))
    have_labels = gh.labels()
    have_issues = gh.issues()
    with log_path.open("a") as log:
        def record(kind, old, number, url, found):
            rec = {"kind": kind, "old": old, "number": number, "url": url,
                   "time": datetime.now(timezone.utc).isoformat(timespec="seconds")}
            if found:
                rec["found"] = True
            log.write(json.dumps(rec) + "\n")
            log.flush()
            os.fsync(log.fileno())

        for lab in p["labels"]:
            if ("label", lab["name"]) in done:
                continue
            if lab["name"] in have_labels:
                record("label", lab["name"], None, None, True)
                continue
            url = gh.create_label(lab)
            record("label", lab["name"], None, url, False)
        for kind, key in (("issue", "issues"), ("phase", "phases")):
            for i in p[key]:
                old = i["doc"].replace("roadmap-", "phase-")
                if (kind, old) in done:
                    continue
                if i["title"] in have_issues:
                    n, url = have_issues[i["title"]]
                    record(kind, old, n, url, True)
                    continue
                n, url = gh.create_issue(i["title"], i["body"], i["labels"])
                record(kind, old, n, url, False)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--root", default=str(Path(__file__).resolve().parents[1]))
    ap.add_argument("--json", action="store_true", help="the plan as JSON instead of text")
    ap.add_argument("--create", action="store_true",
                    help="create everything on GitHub (once, after the user's review)")
    ap.add_argument("--repo", help="OWNER/NAME, with --create")
    ap.add_argument("--log", help="the JSON lines record of each creation, with --create")
    args = ap.parse_args(argv)
    if args.create and not (args.repo and args.log):
        ap.error("--create needs --repo and --log")
    p = plan(args.root)
    if args.create:
        create(p, GhClient(args.repo), args.log)
        print(f"created; record: {args.log}")
        return 0
    if args.json:
        json.dump(p, sys.stdout, indent=1)
        print()
        return 0
    print("== labels")
    for l in p["labels"]:
        print(f"  {l['name']} #{l['color']}: {l['description']}")
    for kind in ("issues", "phases"):
        print(f"== {kind}")
        for i in p[kind]:
            print(f"  {i['title']}  [{', '.join(i['labels'])}]")
    unranked = [i["doc"] for i in p["issues"] if not any(l.startswith("P-") for l in i["labels"])]
    if unranked:
        print(f"without a priority: {', '.join(unranked)}")
    n = {k: len(v) for k, v in p.items()}
    print(f"labels: {n['labels']}  issues: {n['issues']}  phases: {n['phases']}  "
          f"total: {sum(n.values())}")
    print("dry run: nothing created")
    return 0


if __name__ == "__main__":
    sys.exit(main())
