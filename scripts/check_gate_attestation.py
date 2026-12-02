#!/usr/bin/env python3
"""The gate attestation of a pull request (docs/design/pr-workflow-and-github-issues.md).

Before a PR is marked ready, its author runs `just gate` on a lab host (CARLA, Isaac and the GPU
lanes included, which CI does not run) and pastes the gate's summary line into the PR body:

    gate ok <sha> tree <tree8> on <host> <time>: build test check clean; ...

CI checks that a line of the body names the tree of the PR's head commit: the gated tree is
the tree under review, whatever commit carries it (a reworded or re-signed commit keeps its
tree). A body whose `gate ok` lines all name other trees fails, naming the trees it found and
the head's; a `gate FAILED` line never counts. A draft PR needs no line yet (drafts never
merge); one is reported, not required.

    check_gate_attestation.py --head <sha> (--body-file <file> | --event <github event json>)
        [--draft]

With --event, the body, the head and draft come from the pull_request event's payload
($GITHUB_EVENT_PATH). Exit 0: attested (or a draft); 1: not attested; 2: usage.
"""
import argparse
import json
import re
import subprocess
import sys

LINE = re.compile(r"^\s*`?gate ok (?P<sha>[0-9a-f]{40}) tree (?P<tree>[0-9a-f]{8})\b")


def lines(body):
    """Every `gate ok` line of the body: (sha, tree8), in order."""
    return [(m["sha"], m["tree"]) for m in map(LINE.match, (body or "").splitlines()) if m]


def tree_of(sha, git="git"):
    out = subprocess.run([git, "rev-parse", "--verify", "--quiet", f"{sha}^{{tree}}"],
                         capture_output=True, text=True, check=False)
    return out.stdout.strip() if out.returncode == 0 else None


def verdict(body, head_tree, draft=False):
    """(ok, message) for a body against the head's full tree hash."""
    found = lines(body)
    if any(tree == head_tree[:8] for _sha, tree in found):
        sha = next(sha for sha, tree in found if tree == head_tree[:8])
        return True, f"gate attestation: ok, gate of {sha[:8]} names this head's tree {head_tree[:8]}"
    if not found:
        why = "no `gate ok <sha> tree <tree8>` line in the PR body"
    else:
        trees = ", ".join(f"{tree} (gate of {sha[:8]})" for sha, tree in found)
        why = f"the PR body's gate lines name tree {trees}, not this head's tree {head_tree[:8]}"
    if draft:
        return True, f"gate attestation: not yet ({why}); required when the PR is marked ready"
    return False, (f"gate attestation FAILED: {why}. Run `just gate <head sha>` on a lab host "
                   "and paste its `gate ok` line into the PR body")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--head", help="the PR's head commit (default: the event's)")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--body-file")
    src.add_argument("--event", help="a pull_request event payload (GITHUB_EVENT_PATH)")
    ap.add_argument("--draft", action="store_true")
    a = ap.parse_args(argv)
    draft = a.draft
    if a.event:
        with open(a.event) as f:
            pr = json.load(f).get("pull_request")
        if not pr:
            print("gate attestation: the event has no pull_request", file=sys.stderr)
            return 2
        body, head = pr.get("body") or "", a.head or pr["head"]["sha"]
        draft = draft or bool(pr.get("draft"))
    else:
        with open(a.body_file) as f:
            body = f.read()
        head = a.head
    if not head:
        print("gate attestation: no head commit (--head)", file=sys.stderr)
        return 2
    tree = tree_of(head)
    if not tree:
        print(f"gate attestation: {head} is not a commit here (fetch it first)", file=sys.stderr)
        return 2
    ok, msg = verdict(body, tree, draft)
    print(msg)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
