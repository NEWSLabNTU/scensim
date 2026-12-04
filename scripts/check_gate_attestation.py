#!/usr/bin/env python3
"""The gate attestation of a pull request (docs/design/pr-workflow-and-github-issues.md).

Before a PR is marked ready, its author runs `just gate` on a lab host (CARLA, Isaac and the GPU
lanes included, which CI does not run) and pastes the gate's summary line into the PR body:

    gate ok <sha> tree <tree8> on <host> <time>: build test check clean; ...

The line attests the PR's own change, not a tree. The change is the diff outside docs/ from the
merge-base with the base branch to the commit, as `git patch-id --stable`; the gated commit's
(from its own merge-base) must equal the PR head's. So:

  - a rebase that applies cleanly keeps the change, and the attestation carries over;
  - a rebase that resolved a conflict in code changes it: the PR needs a re-gate;
  - docs commits beside the gated code change nothing;
  - a PR whose diff outside docs/ is empty (docs only) needs no line, and passes saying so;
  - a `gate FAILED` line never counts;
  - the line's driver (#109: `driver <sha8>[+edited]`, the commit whose gate.sh ran) must be
    the gated commit, unedited: each gate runs from a fresh worktree at the gated commit, so
    a stale or edited gate script cannot attest (#116). A line dated before #109 landed
    (DRIVER_SINCE) has no driver field and needs none; a line whose time cannot be read
    gets no such grace.

Integration with the new base is the merge queue's job. A draft PR needs no line yet (drafts
never merge); its result is reported, not required.

    check_gate_attestation.py --head <sha> --base <ref> (--body-file <f> | --event <json>)
        [--draft] [--fetch <remote>]

With --event, the body, head, base and draft come from a pull_request payload. --fetch fetches
a gated commit that is not here from that remote first. Exit 0: attested, docs only or a draft;
1: not attested; 2: usage.
"""
import argparse
import datetime
import json
import re
import subprocess
import sys

LINE = re.compile(r"^\s*`?gate ok (?P<sha>[0-9a-f]{40})\b(?P<rest>.*)")
TIME = re.compile(r"^ tree \S+ on \S+ (?P<time>\S+): ")
DRIVER = re.compile(r"; driver (?P<driver>[^;\s]+);")
# #112 (issue #109) merged: lines from gates before it name no driver
DRIVER_SINCE = datetime.datetime(2026, 12, 4, 8, 40, 55, tzinfo=datetime.timezone.utc)
OUTSIDE_DOCS = [".", ":(exclude)docs"]


def lines(body):
    """The gated commits the body's `gate ok` lines name, in order."""
    return [m["sha"] for m in map(LINE.match, (body or "").splitlines()) if m]


def driver_refusal(body, sha):
    """Why the body's line for sha may not attest because of its driver, or None (#116)."""
    for m in map(LINE.match, (body or "").splitlines()):
        if not m or m["sha"] != sha:
            continue
        rest = m["rest"]
        d = DRIVER.search(rest)
        if d is None:
            t = TIME.match(rest)
            try:
                when = datetime.datetime.fromisoformat(t["time"]) if t else None
            except ValueError:
                when = None
            if when is not None and when.tzinfo is not None and when < DRIVER_SINCE:
                return None
            return (f"gate of {sha[:8]} names no driver (a gate.sh from before #109, or a "
                    "line whose time cannot be read): re-gate from a worktree at the commit")
        if d["driver"] != sha[:8]:
            return (f"gate of {sha[:8]} ran driver {d['driver']}, not the gated commit: "
                    "re-gate from a fresh worktree at the commit")
        return None
    return None


def git(*args, ok=False):
    out = subprocess.run(["git", *args], capture_output=True, text=True, check=False)
    if out.returncode != 0:
        if ok:
            return None
        raise RuntimeError(f"git {' '.join(args)}: {out.stderr.strip()}")
    return out.stdout


def is_commit(sha):
    return git("rev-parse", "--verify", "--quiet", f"{sha}^{{commit}}", ok=True) is not None


def change(sha, base):
    """The commit's change outside docs/ since its merge-base with base: a patch-id, or None
    when that diff is empty."""
    mb = git("merge-base", base, sha).strip()
    diff = git("diff", "--binary", mb, sha, "--", *OUTSIDE_DOCS)
    if not diff.strip():
        return None
    out = subprocess.run(["git", "patch-id", "--stable"], input=diff, capture_output=True,
                         text=True, check=True).stdout.split()
    return out[0] if out else None


def verdict(body, head, base, draft=False, fetch=None):
    """(ok, message)."""
    mine = change(head, base)
    if mine is None:
        return True, ("gate attestation: docs only (no change outside docs/ since the "
                      f"merge-base with {base}); no gate line needed")
    found = lines(body)
    why = []
    for sha in found:
        if not is_commit(sha) and fetch:
            git("fetch", "-q", "--depth=200", fetch, sha, ok=True)
        if not is_commit(sha):
            why.append(f"gated commit {sha[:8]} not found here")
            continue
        refused = driver_refusal(body, sha)
        if refused:
            why.append(refused)
            continue
        if change(sha, base) == mine:
            return True, (f"gate attestation: attested by the gate of {sha[:8]} (same change "
                          f"outside docs/, patch-id {mine[:8]})")
        why.append(f"gate of {sha[:8]} is of another change (a code conflict resolved in a "
                   "rebase, or another commit): re-gate")
    if not found:
        why = ["no `gate ok <sha>` line in the PR body"]
    if draft:
        return True, (f"gate attestation: not yet ({'; '.join(why)}); required when the PR is "
                      "marked ready")
    return False, (f"gate attestation FAILED: {'; '.join(why)}. Run `just gate <head sha>` on a "
                   "lab host and paste its `gate ok` line into the PR body")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--head", help="the PR's head commit (default: the event's)")
    ap.add_argument("--base", help="the base branch (default: the event's, as origin/<ref>)")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--body-file")
    src.add_argument("--event", help="a pull_request event payload")
    ap.add_argument("--draft", action="store_true")
    ap.add_argument("--fetch", metavar="REMOTE", help="fetch a gated commit not here from it")
    a = ap.parse_args(argv)
    head, base, draft = a.head, a.base, a.draft
    if a.event:
        with open(a.event) as f:
            pr = json.load(f).get("pull_request")
        if not pr:
            print("gate attestation: the event has no pull_request", file=sys.stderr)
            return 2
        body = pr.get("body") or ""
        head = head or pr["head"]["sha"]
        base = base or pr.get("base", {}).get("ref")
        draft = draft or bool(pr.get("draft"))
    else:
        with open(a.body_file) as f:
            body = f.read()
    if not head or not base:
        print("gate attestation: needs --head and --base", file=sys.stderr)
        return 2
    for name, ref in (("head", head), ("base", base)):
        if not is_commit(ref):
            print(f"gate attestation: {name} {ref} is not a commit here (fetch it first)",
                  file=sys.stderr)
            return 2
    ok, msg = verdict(body, head, base, draft, a.fetch)
    print(msg)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
