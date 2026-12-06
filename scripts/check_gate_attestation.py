#!/usr/bin/env python3
"""The gate attestation of a pull request (docs/design/pr-workflow-and-github-issues.md).

Before a PR is marked ready, its author runs `just gate` on a lab host (CARLA, Isaac and the GPU
lanes included, which CI does not run) and pastes the gate's summary line into the PR body:

    gate ok <sha> tree <tree8> on <host> <time>: lint build test check clean; ...

The line attests the PR's own change, not a tree. The change is the diff of every path that is
not documentation, from the merge-base with the base branch to the commit, as `git patch-id
--stable`; the gated commit's (from its own merge-base) must equal the PR head's. Documentation
is scripts/ci_docs_only.py's, the queue lane's own rule (#210): a .md file under docs/ or at the
top level, or an issue or PR template, that no test reads. So:

  - a rebase that applies cleanly keeps the change, and the attestation carries over;
  - a rebase that resolved a conflict in code changes it: the PR needs a re-gate;
  - docs commits beside the gated code change nothing;
  - a PR that changes only documentation (docs only) needs no line, and passes saying so;
  - a document a test reads is code here, as in the queue lane: changing it needs a gate;
  - a `gate FAILED` line never counts;
  - the line's driver (#109: `driver <sha8>[+edited]`, the commit whose gate.sh ran) must be
    the gated commit, unedited: each gate runs from a fresh worktree at the gated commit, so
    a stale or edited gate script cannot attest (#116). A gated commit whose own
    scripts/gate.sh writes no driver field (branched before #109) needs none; a line that
    has one must still name the gated commit.

Integration with the new base is the merge queue's job. A draft PR needs no line yet (drafts
never merge); its result is reported, not required.

    check_gate_attestation.py --head <sha> --base <ref> (--body-file <f> | --event <json>)
        [--draft] [--fetch <remote>]

With --event, the body, head, base and draft come from a pull_request payload. --fetch fetches
a gated commit that is not here from that remote first. Exit 0: attested, docs only or a draft;
1: not attested; 2: usage.
"""
import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

LINE = re.compile(r"^\s*`?gate ok (?P<sha>[0-9a-f]{40})\b(?P<rest>.*)")
DRIVER = re.compile(r"; driver (?P<driver>[^;\s]+);")
# what #109 put in scripts/gate.sh's summary line: a gate.sh with it writes the driver field
DRIVER_CODE = "; driver $driver;"
sys.path.insert(0, str(Path(__file__).resolve().parent))
import ci_docs_only  # noqa: E402  (the queue lane's documentation rule, #210)


def lines(body):
    """The gated commits the body's `gate ok` lines name, in order."""
    return [m["sha"] for m in map(LINE.match, (body or "").splitlines()) if m]


def writes_driver(sha):
    """Whether the commit's own scripts/gate.sh writes the driver field (#109)."""
    gate = git("show", f"{sha}:scripts/gate.sh", ok=True)
    return gate is not None and DRIVER_CODE in gate


def driver_refusal(body, sha):
    """Why the body's line for sha may not attest because of its driver, or None (#116)."""
    for m in map(LINE.match, (body or "").splitlines()):
        if not m or m["sha"] != sha:
            continue
        d = DRIVER.search(m["rest"])
        if d is None:
            if writes_driver(sha):
                return (f"gate of {sha[:8]} names no driver, though that commit's gate.sh "
                        "writes one (a stale gate.sh ran): re-gate from a worktree at the "
                        "commit")
            return None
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


_READ = {}


def read_by_tests():
    """ci_docs_only.read_by_tests of this checkout, once."""
    if "map" not in _READ:
        _READ["map"] = ci_docs_only.read_by_tests(Path(git("rev-parse", "--show-toplevel").strip()))
    return _READ["map"]


def change(sha, base):
    """The commit's change since its merge-base with base, documentation left out (#210): a
    patch-id, or None when only documentation changed."""
    mb = git("merge-base", base, sha).strip()
    names = git("diff", "--name-only", "--no-renames", mb, sha).splitlines()
    keep = [p for p in names
            if p.strip() and not ci_docs_only.unread_documentation(p, read_by_tests())]
    if not keep:
        return None
    diff = git("diff", "--binary", "--no-renames", mb, sha, "--",
               *(f":(literal){p}" for p in keep))
    if not diff.strip():
        return None
    out = subprocess.run(["git", "patch-id", "--stable"], input=diff, capture_output=True,
                         text=True, check=True).stdout.split()
    return out[0] if out else None


def verdict(body, head, base, draft=False, fetch=None):
    """(ok, message)."""
    mine = change(head, base)
    if mine is None:
        return True, ("gate attestation: docs only (only documentation no test reads, "
                      f"scripts/ci_docs_only.py's rule, since the merge-base with {base}); no "
                      "gate line needed")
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
                          f"outside the documentation, patch-id {mine[:8]})")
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
