#!/usr/bin/env python3
"""Move one of our repositories to a landed commit, and every pin that follows from it, in the order that
keeps scripts/check_pins.py green on main (scripts/land_pin.sh runs this):

    scripts/land_pin.sh [--dry-run] [--onto <branch> [--gated <sha>]] <repo> <sha> [<repo> <sha> ...] [-- note]
    scripts/land_pin.sh [--dry-run] <repo> <sha> [note]

1. Each <sha> must already be on its <repo>'s origin/<branch>, the branch its .gitmodules entry here
   tracks, else main (push and land it there first; issue 124: the SSv2 fork's managed-ego-unforked).
   Several targets land as one cascade and one commit here (issue 083: check_pins wants every deps/
   pin equal to this repository's, so a component whose main moved two repositories needs both moved
   here together).
2. The cascade: every component whose deps/ pins a moving repository moves too, transitively --
   sim_vehicle_spec moves autoware_sim_vehicle, which moves autoware_isaac_bridge, which moves
   scensim_isaac_world. In dependency order, each gets a new commit on its main with its moving deps bumped,
   all in one commit, when its main pins any of them elsewhere than its target; otherwise (its main already
   pins every one at its target, issue 083) it moves here to its main as it is, with no commit of its own.
   A target is treated the same, from its given commit: when that commit pins a repository the cascade
   moves (aib pinning autoware_sim_vehicle while sim_vehicle_spec lands), it gets a new commit on top
   bumping it. That commit goes on the target's main, so the given commit must be its main's tip; one
   behind it is refused by name rather than landing the commits after it (issue 085).
   The cascade works on main only: a component it would move whose src/ entry here, or whose moving
   deps/ entry, tracks another branch is refused by name, naming the branch (issue 124).
3. This repository's checkout must hold nothing that is not on its origin/main: the pins are committed onto
   origin/main, so a local commit would be left out. It is refused, in a dry run too, naming the commits.
4. Every commit is made locally first: the components' (from their origin/main), then this repository's
   pins, one commit for the whole cascade. check_pins runs on that. Only then is anything pushed: the
   components in dependency order, then this repository. A failed check pushes nothing; a component
   whose main moved meanwhile stops the push before this repository's pins, so main never names a
   partial cascade. This repository's pin commit is made on a detached HEAD, on no branch; a
   component's main, which it resets to origin/main, is refused when another worktree of that
   repository has main checked out (issue 115: a branch reset under another worktree leaves it
   with its old files staged against the new commit).

5. --onto <branch>: this repository's pins go on origin/<branch> instead of origin/main, so a change here that
   needs them (code using a component's new interface) lands with them, as one tip, pushed to origin/<branch>
   (the branch its PR is opened from; the PR lands it), never to main (issue 395). The branch must be pushed
   and fast-forward origin/main; the checkout may hold its commits. Since that lands code, not only pins, the
   tip must have passed the full gate: --gated <sha> names a commit the gate passed on whose tree is the
   tip's (the pin commit is made here, so the tip's own sha is new; its content is what was gated; refused
   when the cascade makes new component commits, whose shas are new each run), or else
   the command in LAND_PIN_GATE (a shell line, run in this checkout at the tip, with the components' new
   commits in place) runs, and must exit 0. Without either it is refused. Nothing is pushed before that.
6. Guards (issue 096): the checkout's HEAD, the landing components' commits and a clean tree are
   recorded before LAND_PIN_GATE runs and compared after it; any change (the checkout switched or
   edited while the gate ran) refuses the push, since the gate then tested something else. Just
   before pushing, origin/main here and each new component's origin/main are fetched again; if
   any moved past what the landing built on, nothing is pushed (exit 3), so a moved main never
   leaves components pushed and this repository's pins refused. The commits pushed are the
   ones built, by SHA: if HEAD here or a component's main is anything else at push time,
   nothing is pushed.

Plain fast-forward pushes of rebased mains, never forced. --dry-run prints the cascade and touches
nothing. LAND_PIN_TRAILER, when set, is appended to each commit message (the session's attribution).
"""

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def git(*a, cwd=ROOT, check=True, capture=True):
    r = subprocess.run(["git", "-C", str(cwd), *a], text=True,
                       stdout=subprocess.PIPE if capture else None, stderr=subprocess.PIPE if capture else None)
    if check and r.returncode:
        raise SystemExit(f"git -C {cwd} {' '.join(a)}: {(r.stderr or '').strip()}")
    return (r.stdout or "").strip()


def checked_out_elsewhere(branch, cwd=ROOT):
    """The other worktrees of `cwd`'s repository that have refs/heads/<branch> checked out (issue
    115), by their git directories, `cwd`'s own left out: the repository's (its main worktree's;
    a submodule's is under the superproject's .git/modules, which `git worktree list` names in
    place of its checkout) and each `worktrees/<name>` of it."""
    def absolute(p):
        p = Path(p)
        return (p if p.is_absolute() else Path(cwd) / p).resolve()

    own = absolute(git("rev-parse", "--absolute-git-dir", cwd=cwd))
    common = absolute(git("rev-parse", "--git-common-dir", cwd=cwd))
    linked = sorted((common / "worktrees").glob("*")) if (common / "worktrees").is_dir() else []
    out = []
    for d in [common, *linked]:
        d = d.resolve()
        head = d / "HEAD"
        if d == own or not head.exists():
            continue
        if head.read_text().strip() == f"ref: refs/heads/{branch}":
            where = d / "gitdir"  # a linked worktree's: the path of its .git file
            out.append(str(Path(where.read_text().strip()).parent) if where.exists() else str(d))
    return out


def ok(*a, cwd=ROOT):
    return subprocess.run(["git", "-C", str(cwd), *a], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0


def pin(repo_dir, rev, path):
    """The gitlink at `path` in `rev` of the repository at repo_dir, or None."""
    out = git("ls-tree", rev, path, cwd=repo_dir, check=False)
    return out.split()[2] if out else None


# What a build adds to a Cargo.lock on this workspace's hosts and nothing else: colcon-cargo
# patches the ROS crates in, and cargo records the ones a crate does not use (issue 096)
_BUILD_ONLY_LOCK = re.compile(r'(\[\[patch\.unused\]\]|name = "[^"]*"|version = "[^"]*"|)')


def _build_only(cwd, line) -> bool:
    """Whether a dirty `git status` line is a build's own: a Cargo.lock whose only change is
    added `[[patch.unused]]` entries."""
    path = line[3:]
    if line[:2] != " M" or Path(path).name != "Cargo.lock":
        return False
    diff = git("diff", "-U0", "--no-color", "--", path, cwd=cwd, check=False).splitlines()
    body = [d for d in diff if d[:1] in "+-" and not d.startswith(("+++", "---"))]
    return bool(body) and all(d.startswith("+") and _BUILD_ONLY_LOCK.fullmatch(d[1:].strip())
                              for d in body)


def _dirty(cwd, label="") -> list:
    # raw, not git(): its output is stripped, and a porcelain line's first column is a space
    out = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no",
                          "--ignore-submodules=all"], cwd=cwd, capture_output=True,
                         text=True).stdout
    return [f"{label}{line}" for line in out.splitlines() if line and not _build_only(cwd, line)]


def sync_deps(src, c):
    """Component `c`'s deps/ checkouts at the commits its gitlinks name, so the gate tests the
    landing's tree as a fresh `--recursive` clone would. A component that moves as it is (its main
    already pins the targets, no commit of its own) kept its deps/ where they were: the gate ran
    autoware_sim_vehicle's generator on its old sim_vehicle_spec (094 P2, land4). A commit only
    local (a cascade commit not pushed yet) is fetched from this checkout's src/<repo>."""
    sync_tree(src, src / c)


def sync_tree(src, cd):
    """`cd`'s deps/ checkouts at its gitlinks, and theirs in turn, to any depth: a test that reads
    a dependency's own deps/ (scensim_isaac_world's of aib's sim_vehicle_spec) sees the commits
    the landing names, as a `--recursive` clone would (issue 105: one level only, and the gate
    tested aib's new commit against its old spec)."""
    if not (cd / "deps").is_dir():
        return
    for line in git("ls-files", "-s", "deps", cwd=cd).splitlines():
        mode, sha, _, path = line.split(None, 3)
        if mode != "160000":
            continue
        dep = cd / path
        git("submodule", "update", "-q", "--init", "--no-fetch", path, cwd=cd, check=False)
        if not ok("cat-file", "-e", f"{sha}^{{commit}}", cwd=dep):
            name = Path(path).name
            if (src / name).is_dir():
                git("fetch", "-q", "--no-recurse-submodules", str(src / name), sha, cwd=dep,
                    check=False)
            if not ok("cat-file", "-e", f"{sha}^{{commit}}", cwd=dep):
                git("fetch", "-q", "--no-recurse-submodules", "origin", cwd=dep)
        git("checkout", "-q", sha, cwd=dep)
        sync_tree(src, dep)


def pin_others(src, landing):
    """Every component under src/ that the landing does not move, checked out at this
    checkout's HEAD gitlink for it (detached, its branches untouched); or, when any has an
    uncommitted change (which the gate would test too), those changes, as
    `src/<name>: <status line>`, and nothing is moved for that one (issue 111)."""
    dirty = []
    for name in gitmodule_components(ROOT):
        if name in landing:
            continue
        cd = src / name
        lines = _dirty(cd, f"src/{name}: ")   # the gate would test these too
        if lines:
            dirty += lines
            continue
        want = pin(ROOT, "HEAD", f"src/{name}")
        if not want or git("rev-parse", "HEAD", cwd=cd) == want:
            continue
        if not ok("cat-file", "-e", f"{want}^{{commit}}", cwd=cd):
            git("fetch", "-q", "--no-recurse-submodules", "origin", cwd=cd)
        git("checkout", "-q", want, cwd=cd)
    return dirty


def tracked_branch(repo, rev, path):
    """(branch, named): the branch a submodule at `path` of `repo`'s `rev` tracks, and whether
    .gitmodules names it (else main)."""
    r = subprocess.run(["git", "-C", str(repo), "config", "--blob", f"{rev}:.gitmodules",
                        f"submodule.{path}.branch"], capture_output=True, text=True)
    b = r.stdout.strip()
    return (b or "main"), bool(b)


def ours(checkout):
    return "NEWSLabNTU/" in git("remote", "get-url", "origin", cwd=checkout, check=False)


def on_remote(checkout, sha, branch, explicit):
    """`sha` on its remote as CLAUDE.md's submodule rule wants it: on origin/<branch> for our
    repositories and forks (the .gitmodules branch, else main); a third-party one's pin is a
    release or a chosen commit, so on its default branch (origin/HEAD) or under a tag, unless
    .gitmodules names a branch."""
    git("fetch", "-q", "--no-recurse-submodules", "--tags", "origin", cwd=checkout, check=False)
    out = git("branch", "-r", "--contains", sha, cwd=checkout, check=False).split()
    if explicit or ours(checkout):
        return f"origin/{branch}" in out
    head = git("symbolic-ref", "-q", "refs/remotes/origin/HEAD", cwd=checkout, check=False)
    default = head.replace("refs/remotes/", "") if head else None
    return (default in out if default else bool(out)) or bool(
        git("tag", "--contains", sha, cwd=checkout, check=False))


def unpushed(rev, pending=()):
    """Every commit `rev` pins here (src/<c>) and every deps/ gitlink of those commits that is
    not on its remote's tracked branch (`git branch -r --contains`): ["<path> <sha>: ..."]. The
    gate may test a commit fetched from a local checkout (sync_deps); a push must not name one.
    `pending`: the commits land_pin itself is about to push (the cascade's), passed over, so the
    check can run before any push. For a third-party pin it proves only that the commit exists
    upstream; that it is a release or a commit chosen on purpose stays a review matter."""
    out = []
    for line in git("ls-tree", "-r", rev, "src", cwd=ROOT).splitlines():
        mode, kind, sha, path = line.split(None, 3)
        if kind != "commit":
            continue
        c = ROOT / path
        branch, named = tracked_branch(ROOT, rev, path)
        if sha not in pending and not on_remote(c, sha, branch, named):
            out.append(f"{path} {sha[:12]}: not on its remote "
                       f"({'origin/' + branch if named or ours(c) else 'no branch or tag'})")
            continue
        for dl in git("ls-tree", "-r", sha, "deps", cwd=c, check=False).splitlines():
            dmode, dkind, dsha, dpath = dl.split(None, 3)
            if dkind != "commit":
                continue
            dep = c / dpath
            dbranch, dnamed = tracked_branch(c, sha, dpath)
            if dsha in pending:
                continue
            if not (dep / ".git").exists() or not on_remote(dep, dsha, dbranch, dnamed):
                out.append(f"{path}/{dpath} {dsha[:12]}: not on its remote "
                           f"(origin/{dbranch})")
    return out


def gitmodule_components(root):
    """The names of `root`'s submodules under src/, from its .gitmodules."""
    r = subprocess.run(["git", "-C", str(root), "config", "-f", ".gitmodules", "--get-regexp",
                        r"^submodule\..*\.path$"], capture_output=True, text=True)
    paths = [line.split(None, 1)[1] for line in r.stdout.splitlines() if " " in line]
    return sorted(p.split("/", 1)[1] for p in paths
                  if p.startswith("src/") and "/" not in p.split("/", 1)[1])


def component_checks(src, components):
    """Each landing component's own `just check-generated`, where its justfile has one: this
    repository's gate does not run a component's suite, so a component whose generator was not
    rerun against its moved deps (aib's MuSHR rig, 094 P2) landed stale. ["<c>: <its output>"]
    for each that fails; run in the component's checkout, its deps/ synced (sync_deps)."""
    failed = []
    for c in components:
        cd = src / c
        if not (cd / "justfile").is_file():
            continue
        listed = subprocess.run(["just", "--summary"], cwd=cd, capture_output=True, text=True)
        if listed.returncode or "check-generated" not in listed.stdout.split():
            continue
        r = subprocess.run(["just", "check-generated"], cwd=cd, capture_output=True, text=True)
        print(f"== {c}: just check-generated: {'ok' if r.returncode == 0 else 'FAILED'}")
        if r.returncode:
            # the check's own words, not just's "Recipe failed" line
            said = [ln for ln in (r.stdout + r.stderr).splitlines()
                    if ln.strip() and not ln.startswith("error: Recipe")]
            failed.append(f"{c}: " + ("; ".join(said[-3:]) if said else f"exit {r.returncode}"))
    return failed


def checkout_state(src, components) -> dict:
    """This checkout's HEAD, each landing component's checked-out commit, and what is uncommitted
    in tracked files (here or in those components), less what a build itself writes (a
    Cargo.lock's unused patches): compared before and after a gate."""
    heads = {".": git("rev-parse", "HEAD")}
    for c in components:
        heads[f"src/{c}"] = git("rev-parse", "HEAD", cwd=src / c, check=False)
    dirty = [d for c in components for d in _dirty(src / c, f"src/{c}: ")]
    dirty += _dirty(ROOT)
    return {"heads": heads, "dirty": dirty}


def options(argv):
    """(argv without --onto/--gated, onto, gated); None when an option lacks its value or --gated comes
    without --onto."""
    argv, onto, gated = list(argv), None, None
    for flag in ("--onto", "--gated"):
        if flag in argv:
            i = argv.index(flag)
            if i + 1 >= len(argv) or argv[i + 1].startswith("-"):
                return None
            value = argv[i + 1]
            del argv[i:i + 2]
            if flag == "--onto":
                onto = value
            else:
                gated = value
    if gated and not onto:
        return None
    return argv, onto, gated


def parse(argv):
    """(dry, [(repo, sha), ...], note) of the arguments; None when they make no landing."""
    dry = bool(argv) and argv[0] == "--dry-run"
    if dry:
        argv = argv[1:]
    note = ""
    if "--" in argv:
        i = argv.index("--")
        argv, note = argv[:i], " ".join(argv[i + 1:])
    elif len(argv) == 3:  # the one-target form: <repo> <sha> [note]
        argv, note = argv[:2], argv[2]
    if len(argv) < 2 or len(argv) % 2:
        return None
    pairs = list(zip(argv[0::2], argv[1::2]))
    if len({r for r, _ in pairs}) != len(pairs):
        return None
    return dry, pairs, note


def main(argv):
    opts = options(argv)
    parsed = opts and parse(opts[0])
    if not parsed:
        print(__doc__, file=sys.stderr)
        return 2
    _, onto, gated = opts
    dry, pairs, note = parsed
    trailer = "\n\n" + os.environ["LAND_PIN_TRAILER"] if os.environ.get("LAND_PIN_TRAILER") else ""
    src = ROOT / "src"
    # the components are this repository's submodules under src/ (.gitmodules), not the
    # checkouts that happen to be initialised: an uninitialised one was left out of the cascade
    # and its pins out of the check, silently (issue 101)
    comps = gitmodule_components(ROOT)
    missing = [c for c in comps if not (src / c / ".git").exists()]
    if missing:
        print("not initialised, so the landing cannot see their deps/ pins: "
              + ", ".join(f"src/{c}" for c in missing)
              + "\n  git submodule update --init --recursive "
              + " ".join(f"src/{c}" for c in missing), file=sys.stderr)
        return 2
    for repo, _ in pairs:
        if repo not in comps:
            print(f"no submodule src/{repo}", file=sys.stderr)
            return 2

    git("fetch", "-q", "origin")
    if _dirty(ROOT):  # a build's own Cargo.lock patches aside
        print(f"{ROOT} has local changes", file=sys.stderr)
        return 2
    base = "origin/main"  # this repository's pins are read from, and committed onto, its origin/main
    if onto:  # or onto a pushed branch carrying code here that needs them (5)
        base = f"origin/{onto}"
        if not ok("rev-parse", "-q", "--verify", f"{base}^{{commit}}"):
            print(f"no branch {onto} on origin (push it first)", file=sys.stderr)
            return 2
        if not ok("merge-base", "--is-ancestor", "origin/main", base):
            print(f"{onto} does not fast-forward origin/main: rebase it onto origin/main and push it under a "
                  "new name", file=sys.stderr)
            return 2
        if not gated and not os.environ.get("LAND_PIN_GATE"):
            print("--onto lands code: give --gated <sha> (a commit the full gate passed on, with the tip's "
                  "tree) or set LAND_PIN_GATE to the gate's command", file=sys.stderr)
            return 2
    # A commit here that is not on origin/main would be left out of the landing, silently (the pins go on
    # origin/main): refuse it, in a dry run too, naming it
    ahead = git("log", "--format=%h %s", f"{base}..HEAD")
    if ahead:
        print(f"{ROOT}'s checkout has commits that are not on {base}, which this landing would leave out:\n"
              + "\n".join(f"  {line}" for line in ahead.splitlines())
              + f"\npush or land these first, or run from a checkout at {base}", file=sys.stderr)
        return 2

    targets = {}
    for repo, sha in pairs:
        top = src / repo
        git("fetch", "-q", "origin", cwd=top)
        full = git("rev-parse", "-q", "--verify", f"{sha}^{{commit}}", cwd=top, check=False)
        if not full:
            print(f"{repo} has no commit {sha} (pushed?)", file=sys.stderr)
            return 2
        # from the branch its .gitmodules entry tracks, else main (issue 124: the SSv2 fork's
        # managed-ego-unforked)
        branch, _ = tracked_branch(ROOT, base, f"src/{repo}")
        if not ok("merge-base", "--is-ancestor", full, f"origin/{branch}", cwd=top):
            print(f"{repo} {sha} is not on its origin/{branch} (the branch src/{repo} tracks): "
                  "land it there first", file=sys.stderr)
            return 2
        targets[repo] = full

    # each component's deps (repos it pins under deps/), read from the component's origin/main
    deps = {}
    for c in comps:
        d = src / c / "deps"
        if not d.is_dir():
            continue
        git("fetch", "-q", "origin", cwd=src / c)
        deps[c] = {n for n in comps if pin(src / c, "origin/main", f"deps/{n}")}

    # the moving set: the targets and, transitively, every component that pins a moving repo
    moving = set(targets)
    changed = True
    while changed:
        changed = False
        for c in sorted(deps):
            if c not in moving and deps[c] & moving:
                moving.add(c)
                changed = True
    order = []  # the moving components, the targets among them, in dependency order
    rest = sorted(moving)
    while rest:
        ready = [c for c in rest if all(d not in rest for d in deps.get(c, ()))]
        if not ready:
            print(f"a dependency cycle among {rest}", file=sys.stderr)
            return 2
        order += ready
        rest = [c for c in rest if c not in ready]
    # the cascade reads, commits on and pushes a component's main: one it would move that tracks
    # another branch, or whose moving deps/ entry does, is refused by name (issue 124), in a dry
    # run too; nothing tracks another branch under deps/ today
    for c in order:
        mv = sorted(deps.get(c, set()) & moving - {c})
        if c in targets and not mv:  # a target landing as given: from its own tracked branch
            continue
        b, _ = tracked_branch(ROOT, base, f"src/{c}")
        if b != "main":
            print(f"{c}: src/{c} tracks {b}, and the cascade moves a component on its main only "
                  "(issue 124): land it by hand, or move its pins first", file=sys.stderr)
            return 2
        for d in mv:
            db, _ = tracked_branch(src / c, "origin/main", f"deps/{d}")
            if db != "main":
                print(f"{c}: its deps/{d} tracks {db}, and the cascade bumps a deps/ entry on main "
                      "only (issue 124): land it by hand", file=sys.stderr)
                return 2
    # each: a new commit bumping its moving deps when its main (a target: the given commit) pins any of them
    # elsewhere than its target (a dep that gets a new commit itself counts as elsewhere), else that commit
    # as it is (issue 083). A target bumped so must be its main's tip: the new commit goes on its main, and
    # anything after the given commit would land with it (issue 085).
    target, new = dict(targets), []
    for c in order:
        mv = sorted(deps.get(c, set()) & moving - {c})
        at = targets.get(c) or "origin/main"
        if any(d in new or pin(src / c, at, f"deps/{d}") != target[d] for d in mv):
            if c in targets and targets[c] != git("rev-parse", "origin/main", cwd=src / c):
                print(f"{c} {targets[c][:7]} pins " + ", ".join(
                    d for d in mv if d in new or pin(src / c, at, f"deps/{d}") != target[d])
                      + " elsewhere than this landing moves it, and is not its main's tip: land its main, "
                      "or move those pins in it first", file=sys.stderr)
                return 2
            new.append(c)
            target[c] = None
        elif c not in targets:
            target[c] = git("rev-parse", "origin/main", cwd=src / c)
    if gated and new:  # a new component commit gets a new sha each run: no earlier gate saw this tree
        print("--gated cannot name this landing's content: the cascade makes new commits in "
              + ", ".join(new) + ", whose shas no earlier gate saw; run the gate in this landing "
              "(LAND_PIN_GATE), or land those components first", file=sys.stderr)
        return 2
    short = lambda s: s[:7] if s else "(new)"  # noqa: E731
    for repo, full in targets.items():
        print(f"{repo} -> {short(full)} ({git('log', '-1', '--format=%s', full, cwd=src / repo)})")
    for c in order:
        if c not in new:
            if c not in targets:
                print(f"== {c}: its main {short(target[c])} already pins its moving deps")
            continue
        mv = sorted(deps[c] & moving - {c})
        print(f"== {c}: " + ", ".join(f"deps/{d} {short(pin(src / c, 'origin/main', f'deps/{d}'))} -> "
                                      f"{short(target.get(d))}" for d in mv))
        if dry:
            continue
        cd = src / c
        # its main is reset to origin/main here: refused when another worktree of its repository
        # has main checked out, which the reset would move under it (issue 115)
        others = checked_out_elsewhere("main", cd)
        if others:
            print(f"{c}: its main is checked out in another worktree ({', '.join(others)}), which "
                  "the landing would move under it: switch that worktree off main; nothing pushed",
                  file=sys.stderr)
            return 1
        git("checkout", "-q", "-B", "main", "origin/main", cwd=cd)
        for d in mv:
            git("submodule", "update", "-q", "--init", f"deps/{d}", cwd=cd)
            if d in new:  # a component bumped above: its commit is still only local, so fetch it from there
                # without recursing: its own deps/ may name commits that are only local too, in other checkouts
                git("fetch", "-q", "--no-recurse-submodules", str(src / d), target[d], cwd=cd / "deps" / d)
            else:  # a target, or a component at its main: on its remote
                git("fetch", "-q", "--no-recurse-submodules", "origin", cwd=cd / "deps" / d)
            git("checkout", "-q", target[d], cwd=cd / "deps" / d)
            git("add", f"deps/{d}", cwd=cd)
        names = ", ".join(f"{d} {short(target[d])}" for d in mv)
        git("commit", "-q", "-m", f"deps: {names}{trailer}", cwd=cd)
        target[c] = git("rev-parse", "HEAD", cwd=cd)
    landing = order
    for c in landing:
        cur = pin(ROOT, base, f"src/{c}")
        if cur != target[c]:
            print(f"== src/{c} {short(cur)} -> {short(target[c])}")
    if onto:
        print(f"== onto {onto} ({git('log', '-1', '--format=%h %s', base)}); gate: "
              + (f"--gated {gated}" if gated else f"LAND_PIN_GATE ({os.environ['LAND_PIN_GATE']})"))
    if dry:
        print("dry run: nothing changed")
        return 0

    # the pins are committed on a detached HEAD, no branch: `checkout -B land-pin` moved a branch
    # other worktrees had checked out, under them (git 2.34 allows it; issue 115)
    git("checkout", "-q", "--detach", base)
    for c in landing:
        git("checkout", "-q", target[c], cwd=src / c)
        sync_deps(src, c)
        git("add", f"src/{c}")
    if not git("diff", "--cached", "--name-only"):
        if not onto:
            subprocess.run([sys.executable, "scripts/check_pins.py"], cwd=ROOT, check=True)
            print("pins already at " + ", ".join(f"{r} {short(f)}" for r, f in targets.items()))
            return 0
        print(f"pins already at their targets in {onto}: it lands as it is")  # its code still lands
    else:
        names = ", ".join(f"{c} {short(target[c])}" for c in landing
                          if pin(ROOT, base, f"src/{c}") != target[c])
        git("commit", "-q", "-m", f"pins: {names}{' (' + note + ')' if note else ''}{trailer}")
    if subprocess.run([sys.executable, "scripts/check_pins.py"], cwd=ROOT).returncode:
        print("check_pins failed: nothing pushed (the local commits stay for a look)", file=sys.stderr)
        return 1
    # the landing as built: these exact commits, and only they, are pushed (issue 096)
    built = {".": git("rev-parse", "HEAD")}
    built.update({c: git("rev-parse", "main", cwd=src / c) for c in new})
    if onto and gated:  # the gate passed on this content (5)
        full = git("rev-parse", "-q", "--verify", f"{gated}^{{commit}}", check=False)
        tree = git("rev-parse", "HEAD^{tree}")
        if not full or git("rev-parse", f"{full}^{{tree}}") != tree:
            print(f"--gated {gated} is not this tip's content (tree {tree[:12]}): gate the tip, or name the "
                  "commit the gate passed on; nothing pushed", file=sys.stderr)
            return 1
    elif onto:
        print(f"== gate: {os.environ['LAND_PIN_GATE']}")
        # what the gate is about to test: anything that moves under it (a checkout switched, a
        # file edited mid-run) means it tested something else, and nothing is pushed (issue 096)
        # every component's deps/, not only the landing ones': one that does not move here was
        # still checked out on its old deps (scensim_carla_world against a stale
        # scensim_world_protocol, 094 P2's aib landing), and the build failed on code that was right
        # and every component the landing does not move at the tip's own gitlink, as a fresh
        # clone of it has them: a checkout left on a local branch (sim_vehicle_spec on a
        # change not landed yet) made the gate test a tree that was not the landing's, which
        # failed on code that was right (issue 111). An uncommitted change there refuses it.
        stale = pin_others(src, landing)
        if stale:
            print("a component the landing does not move has uncommitted changes, so the gate "
                  "cannot test the tip's tree: commit or stash them; nothing pushed\n  "
                  + "\n  ".join(stale), file=sys.stderr)
            return 1
        for c in sorted(p.name for p in src.iterdir() if (p / "deps").is_dir()):
            sync_deps(src, c)
        before = checkout_state(src, landing)
        failed = component_checks(src, landing)
        if failed:
            print("a landing component's own generated-file check failed: nothing pushed\n  "
                  + "\n  ".join(failed), file=sys.stderr)
            return 1
        if before["dirty"]:
            print("the checkout has uncommitted changes before the gate: nothing pushed\n  "
                  + "\n  ".join(before["dirty"]), file=sys.stderr)
            return 1
        if subprocess.run(os.environ["LAND_PIN_GATE"], shell=True, cwd=ROOT).returncode:
            print("the gate failed: nothing pushed (the local commits stay for a look)", file=sys.stderr)
            return 1
        after = checkout_state(src, landing)
        if after != before:
            moved = [k for k in sorted(set(before["heads"]) | set(after["heads"]))
                     if before["heads"].get(k) != after["heads"].get(k)]
            print("the checkout changed while the gate ran, so the gate tested something else: "
                  "nothing pushed\n  " + "\n  ".join(
                      [f"{k}: {short(before['heads'].get(k))} -> {short(after['heads'].get(k))}"
                       for k in moved] + after["dirty"]), file=sys.stderr)
            return 1
    # a main that moved since the landing began would leave the components pushed and this
    # repository's pins refused, a partial landing: look again just before pushing (issue 096)
    git("fetch", "-q", "origin")
    if not ok("merge-base", "--is-ancestor", "origin/main", "HEAD"):
        print("origin/main moved during the landing (" + git("log", "-1", "--format=%h %s", "origin/main")
              + "): nothing pushed; rebase and land again", file=sys.stderr)
        return 3
    if onto:  # the branch the tip is pushed to: someone pushing to it meanwhile is a moved base too
        git("fetch", "-q", "origin", f"+refs/heads/{onto}:refs/remotes/origin/{onto}")
        if not ok("merge-base", "--is-ancestor", f"origin/{onto}", "HEAD"):
            print(f"{onto} moved during the landing (" + git("log", "-1", "--format=%h %s", f"origin/{onto}")
                  + "): nothing pushed; land again", file=sys.stderr)
            return 3
    for c in new:  # and each component's main, so no component is pushed when a later one would fail
        git("fetch", "-q", "origin", cwd=src / c)
        if not ok("merge-base", "--is-ancestor", "origin/main", "main", cwd=src / c):
            print(f"{c}'s origin/main moved during the landing: nothing pushed; land again",
                  file=sys.stderr)
            return 3
    now = {".": git("rev-parse", "HEAD")}
    now.update({c: git("rev-parse", "main", cwd=src / c) for c in new})
    if now != built:
        print("what would be pushed is not the landing as built: nothing pushed\n  " + "\n  ".join(
            f"{k}: built {short(built[k])}, now {short(now[k])}" for k in built if now[k] != built[k]),
            file=sys.stderr)
        return 1
    # before any push: every pin is on its remote but the cascade's own commits, so a refusal
    # leaves no component's main moved (133); the final check below sees them pushed
    missing = unpushed(built["."], pending={built[c] for c in new})
    if missing:
        print("pinned commits not on their remote's tracked branch: nothing pushed\n  "
              + "\n  ".join(missing), file=sys.stderr)
        return 4
    for c in new:  # dependency order: a component's deps are on their remotes before it is
        r = subprocess.run(["git", "-C", str(src / c), "push", "-q", "origin", f"{built[c]}:main"])
        if r.returncode:
            print(f"push of {c} failed (its main moved?): stopped before this repository's pins; pushed so "
                  f"far: {new[:new.index(c)] or 'none'}. Rerun to cascade again.", file=sys.stderr)
            return 3
    missing = unpushed(built["."])
    if missing:   # CLAUDE.md: never pin a commit that is only local (deps/ gitlinks too)
        print("pinned commits not on their remote's tracked branch: this repository's pins are "
              "not pushed\n  " + "\n  ".join(missing), file=sys.stderr)
        return 4
    # this repository's tip goes where its pins were read from: main, or with --onto the PR's branch
    # (main is merge-queue-only; issue 395)
    git("push", "-q", "origin", f"{built['.']}:refs/heads/{onto or 'main'}", capture=False)
    print(git("log", "--oneline", "-1"))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
