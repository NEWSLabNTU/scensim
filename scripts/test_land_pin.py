"""scripts/land_pin.py on scratch repositories (issue 083): pure git on the local disk, no network.

The scratch world mirrors this workspace's shape: bare "origins" for a superproject and five components, A and B
pinned by C under deps/ (as sim_vehicle_spec and sim_vehicle_ecu are by aib), C pinned by D, D by E (a chain of
three new commits, whose deepest is only local while the next is made: autoware_sim_vehicle, aib,
scensim_isaac_world), and the superproject pinning all five under src/ with copies of check_pins.py and
land_pin.py.
"""
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent


def run(*a, cwd=None, check=True):
    r = subprocess.run(list(a), cwd=cwd, capture_output=True, text=True)
    if check and r.returncode:
        raise AssertionError(f"{a} in {cwd}: {r.returncode}\n{r.stdout}\n{r.stderr}")
    return r


def git(cwd, *a):
    return run("git", *a, cwd=cwd).stdout.strip()


def commit(cwd, msg):
    (Path(cwd) / "f.txt").write_text(msg + "\n")
    git(cwd, "add", "-A")
    git(cwd, "commit", "-q", "-m", msg)
    return git(cwd, "rev-parse", "HEAD")


class World:
    """origin/<name>.git for A, B, C, D and super; a work clone of each component in work/<name>."""

    def __init__(self, tmp):
        self.tmp = tmp
        self.origin = tmp / "origin"
        self.work = tmp / "work"
        for n in ("A", "B", "C", "D", "E", "super"):
            run("git", "init", "-q", "--bare", "-b", "main", str(self.origin / f"{n}.git"))
        self.sha = {}
        for n in ("A", "B"):
            d = self.clone(n)
            self.sha[n] = commit(d, f"{n} 1")
            git(d, "push", "-q", "origin", "main")
        self.sha["C"] = self.component("C", ("A", "B"))
        self.sha["D"] = self.component("D", ("C",))
        self.sha["E"] = self.component("E", ("D",))
        s = self.clone("super")
        (s / "scripts").mkdir()
        for f in ("check_pins.py", "land_pin.py"):
            shutil.copy(HERE / f, s / "scripts" / f)
        for n in ("A", "B", "C", "D", "E"):
            git(s, "submodule", "add", "-q", self.url(n), f"src/{n}")
        git(s, "commit", "-q", "-m", "super 1")
        git(s, "push", "-q", "origin", "main")
        git(s, "submodule", "update", "-q", "--init", "--recursive")  # as a workspace's checkouts are
        self.super = s

    def url(self, n):
        return str(self.origin / f"{n}.git")

    def clone(self, n):
        d = self.work / n
        run("git", "clone", "-q", self.url(n), str(d))
        git(d, "checkout", "-q", "-B", "main")
        return d

    def component(self, n, deps):
        d = self.clone(n)
        commit(d, f"{n} 1")
        for x in deps:
            git(d, "submodule", "add", "-q", self.url(x), f"deps/{x}")
        git(d, "commit", "-q", "-m", f"{n} deps")
        git(d, "push", "-q", "origin", "main")
        return git(d, "rev-parse", "HEAD")

    def advance(self, n):
        """A new commit on n's origin/main; its sha."""
        d = self.work / n
        git(d, "pull", "-q", "--rebase", "origin", "main")
        sha = commit(d, f"{n} {len(git(d, 'log', '--oneline').splitlines()) + 1}")
        git(d, "push", "-q", "origin", "main")
        return sha

    def bump_deps(self, n, moves):
        """A commit on n's origin/main moving deps/<x> to sha, for x, sha in moves; its sha."""
        d = self.work / n
        git(d, "pull", "-q", "--rebase", "origin", "main")
        for x, sha in moves.items():
            sub = d / "deps" / x
            git(sub, "fetch", "-q", "origin")
            git(sub, "checkout", "-q", sha)
            git(d, "add", f"deps/{x}")
        git(d, "commit", "-q", "-m", f"{n} deps " + " ".join(moves))
        git(d, "push", "-q", "origin", "main")
        return git(d, "rev-parse", "HEAD")

    def land(self, *args):
        return run(sys.executable, "scripts/land_pin.py", *args, cwd=self.super, check=False)

    def pin(self, rev, path, cwd=None):
        out = git(cwd or self.super, "ls-tree", rev, path).split()
        return out[2] if out else None

    def remote_pin(self, n, branch="main"):
        git(self.super, "fetch", "-q", "origin")
        return self.pin(f"origin/{branch}", f"src/{n}")

    def check_pins(self):
        return run(sys.executable, "scripts/check_pins.py", cwd=self.super, check=False)


@pytest.fixture
def world(tmp_path, monkeypatch):
    home = tmp_path / "home"
    home.mkdir()
    (home / ".gitconfig").write_text("[user]\n\tname = t\n\temail = t@example.com\n"
                                     "[protocol \"file\"]\n\tallow = always\n[init]\n\tdefaultBranch = main\n")
    monkeypatch.setenv("HOME", str(home))
    for k in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "LAND_PIN_TRAILER"):
        monkeypatch.delenv(k, raising=False)
    w = World(tmp_path)
    assert w.check_pins().returncode == 0
    return w


def test_one_target_cascades_as_before(world):
    a2 = world.advance("A")
    r = world.land("A", a2[:7])
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("A") == a2
    c = world.remote_pin("C")
    assert c != world.sha["C"] and world.pin(c, "deps/A", world.super / "src" / "C") == a2
    d = world.remote_pin("D")
    assert world.pin(d, "deps/C", world.super / "src" / "D") == c
    e = world.remote_pin("E")                             # three new commits in a chain (083's second gap)
    assert world.pin(e, "deps/D", world.super / "src" / "E") == d
    assert world.check_pins().returncode == 0


def test_the_dry_run_changes_nothing(world):
    a2 = world.advance("A")
    before = world.remote_pin("A")
    r = world.land("--dry-run", "A", a2)
    assert r.returncode == 0 and "dry run: nothing changed" in r.stdout
    assert world.remote_pin("A") == before == world.sha["A"]


def test_two_targets_land_in_one_commit(world):
    a2, b2 = world.advance("A"), world.advance("B")
    r = world.land("A", a2, "B", b2, "--", "both")
    assert r.returncode == 0, r.stdout + r.stderr
    log = git(world.super, "log", "--oneline", "origin/main")
    assert len(log.splitlines()) == 2 and "(both)" in log.splitlines()[0]
    c = world.remote_pin("C")
    cdir = world.super / "src" / "C"
    assert (world.pin(c, "deps/A", cdir), world.pin(c, "deps/B", cdir)) == (a2, b2)
    assert world.check_pins().returncode == 0


def test_step_2s_case_a_component_already_at_both_targets(world):
    """091 step 2: C's main already pins the new A and B (aib already pinned the new spec and ecu): C moves to its
    main with no commit of its own, D is bumped to it, and the pins check green. The old script moved only the
    target and failed check_pins."""
    a2, b2 = world.advance("A"), world.advance("B")
    c2 = world.bump_deps("C", {"A": a2, "B": b2})
    r = world.land("--dry-run", "A", a2, "B", b2)
    assert r.returncode == 0 and "C: its main" in r.stdout and "already pins" in r.stdout, r.stdout
    r = world.land("A", a2, "B", b2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("C") == c2                    # its main, not a new commit
    git(world.work / "C", "fetch", "-q", "origin")
    assert git(world.work / "C", "rev-parse", "origin/main") == c2
    d = world.remote_pin("D")
    assert world.pin(d, "deps/C", world.super / "src" / "D") == c2
    assert world.check_pins().returncode == 0


def test_a_component_moving_as_it_is_has_its_deps_checked_out_at_its_gitlinks(world):
    """094 P2 (land4): C moves to its main as it is (no commit of its own), and this checkout's
    src/C/deps/ must be at the commits C's gitlinks name, as a fresh --recursive clone's are, so
    the gate tests the landing's tree. Before, they stayed where they were, and the gate ran C's
    code against its old A."""
    a2, b2 = world.advance("A"), world.advance("B")
    world.bump_deps("C", {"A": a2, "B": b2})
    cdir = world.super / "src" / "C"
    assert git(cdir / "deps" / "A", "rev-parse", "HEAD") == world.sha["A"]    # the old one
    r = world.land("A", a2, "B", b2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert git(cdir / "deps" / "A", "rev-parse", "HEAD") == a2
    assert git(cdir / "deps" / "B", "rev-parse", "HEAD") == b2
    ddir = world.super / "src" / "D"                    # and a cascade commit's deps (local only)
    assert git(ddir / "deps" / "C", "rev-parse", "HEAD") == world.pin("HEAD", "deps/C", ddir)


def test_one_target_with_its_partner_already_landed_in_a_dependent(world):
    """The failure 083 records: landing B alone while C's main pins the new A and B. C then has to move here, and with
    it A: check_pins refuses the landing, naming A, and nothing is pushed."""
    a2, b2 = world.advance("A"), world.advance("B")
    world.bump_deps("C", {"A": a2, "B": b2})
    r = world.land("B", b2)
    assert r.returncode == 1 and "deps/A" in r.stdout, r.stdout + r.stderr
    assert world.remote_pin("B") == world.sha["B"]        # nothing pushed


def test_bad_arguments(world):
    assert world.land("A").returncode == 2
    assert world.land("A", "x", "B", "y", "C").returncode == 2  # pairs and a stray argument
    assert world.land("A", "deadbeef", "A", "deadbeef").returncode == 2  # a repository twice
    assert world.land("Z", "deadbeef").returncode == 2


def test_a_target_pinning_a_repo_its_own_cascade_moves_is_bumped(world):
    """Issue 085 (091 W19's shape): A and D land together; D's given commit pins C, which the cascade moves
    (C pins A). D gets a new commit on top of the given one, pinning C's new commit; E follows. Before the fix
    D landed as given and check_pins refused it."""
    a2 = world.advance("A")
    d2 = world.advance("D")                               # D's main tip, still pinning C's old commit
    r = world.land("--dry-run", "A", a2, "D", d2)
    assert r.returncode == 0, r.stdout + r.stderr
    r = world.land("A", a2, "D", d2)
    assert r.returncode == 0, r.stdout + r.stderr
    c = world.remote_pin("C")
    assert c != world.sha["C"] and world.pin(c, "deps/A", world.super / "src" / "C") == a2
    d = world.remote_pin("D")
    ddir = world.super / "src" / "D"
    assert d != d2 and git(ddir, "rev-parse", f"{d}~1") == d2   # on top of the given commit
    assert world.pin(d, "deps/C", ddir) == c
    e = world.remote_pin("E")
    assert world.pin(e, "deps/D", world.super / "src" / "E") == d
    assert world.check_pins().returncode == 0


def test_a_target_behind_its_main_that_would_need_a_bump_is_refused(world):
    """Issue 085: the bump goes on the target's main, so a given commit behind its main's tip is refused by
    name rather than landing the commits after it unasked."""
    a2 = world.advance("A")
    d2 = world.advance("D")
    world.advance("D")                                    # D's main moves past d2
    r = world.land("A", a2, "D", d2)
    assert r.returncode == 2 and "not its main's tip" in r.stderr and "C" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]        # nothing pushed


def test_a_local_commit_here_is_refused_by_name_in_a_dry_run_too(world):
    """A commit in this repository's checkout that is not on origin/main would be left out of the landing
    (the pins go on origin/main): refused, naming it, dry run or not; a detached HEAD at origin/main passes."""
    a2 = world.advance("A")
    (world.super / "notes.txt").write_text("local\n")
    git(world.super, "add", "notes.txt")
    git(world.super, "commit", "-q", "-m", "a local note")
    for args in (("--dry-run", "A", a2), ("A", a2)):
        r = world.land(*args)
        assert r.returncode == 2 and "a local note" in r.stderr and "push or land these first" in r.stderr, \
            r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]        # nothing pushed
    git(world.super, "checkout", "-q", "--detach", "origin/main")
    r = world.land("--dry-run", "A", a2)
    assert r.returncode == 0, r.stdout + r.stderr


# --- --onto: code here that needs the pins lands with them, as one tip (5) ---------------------------------

def code_branch(world, name="feat"):
    """A pushed branch of the superproject with a code commit on origin/main; checked out; its sha."""
    s = world.super
    git(s, "fetch", "-q", "origin")
    git(s, "checkout", "-q", "-B", name, "origin/main")
    (s / "code.txt").write_text("uses A's new interface\n")
    git(s, "add", "code.txt")
    git(s, "commit", "-q", "-m", "code that needs A 2")
    git(s, "push", "-q", "origin", name)
    return git(s, "rev-parse", "HEAD")


def test_onto_lands_the_code_and_the_pins_as_one_tip(world, monkeypatch):
    a2 = world.advance("A")
    code = code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "test -f code.txt")   # runs in the checkout, at the tip
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("A", "feat") == a2                # on the branch (issue 395)
    assert world.remote_pin("A") == world.sha["A"]             # main is the PR's to move
    tip = git(world.super, "rev-parse", "origin/feat")
    assert git(world.super, "rev-parse", "origin/feat~1") == code   # the pins on top of the code
    assert git(world.super, "show", "origin/feat:code.txt") == "uses A's new interface"
    assert git(world.super, "log", "--merges", "--oneline", "origin/feat") == ""
    assert tip != code and world.check_pins().returncode == 0


def merge_queue_only(world, name="super"):
    """The origin refuses a direct push to main, as a merge-queue-only repository does (issue 395)."""
    hook = world.origin / f"{name}.git" / "hooks" / "pre-receive"
    hook.write_text("#!/bin/sh\nwhile read old new ref; do\n  [ \"$ref\" = refs/heads/main ] && "
                    "{ echo 'Changes must be made through the merge queue' >&2; exit 1; }\ndone\nexit 0\n")
    hook.chmod(0o755)


def test_onto_pushes_the_tip_to_the_branch_not_main(world, monkeypatch):
    """Issue 395: --onto puts the pins on origin/<branch>, the branch the PR is opened from; main is
    merge-queue-only and refuses a direct push."""
    e2 = world.advance("E")                                   # no cascade: only this repository pushes
    code = code_branch(world)
    main = git(world.origin / "super.git", "rev-parse", "main")
    merge_queue_only(world)
    monkeypatch.setenv("LAND_PIN_GATE", "test -f code.txt")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert git(world.origin / "super.git", "rev-parse", "main") == main   # main untouched
    tip = git(world.origin / "super.git", "rev-parse", "feat")
    assert git(world.super, "rev-parse", f"{tip}~1") == code            # the pins on top of the code
    assert world.pin(tip, "src/E") == e2


def test_onto_a_branch_moved_during_the_landing_pushes_nothing(world, monkeypatch):
    """Someone pushed to the branch while the gate ran: the tip no longer fast-forwards it, so
    nothing is pushed (no component either)."""
    a2 = world.advance("A")
    code_branch(world)
    c_main = git(world.origin / "C.git", "rev-parse", "main")
    other = world.work / "super-feat"
    run("git", "clone", "-q", "-b", "feat", world.url("super"), str(other))
    monkeypatch.setenv("LAND_PIN_GATE", f"cd {other} && git commit -q --allow-empty -m mid && "
                                        "git push -q origin feat")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 3 and "feat moved during the landing" in r.stderr, r.stdout + r.stderr
    assert git(world.origin / "C.git", "rev-parse", "main") == c_main
    assert world.remote_pin("A") == world.sha["A"]


def test_onto_without_a_gate_is_refused(world):
    a2 = world.advance("A")
    code_branch(world)
    for args in (("--dry-run", "--onto", "feat", "A", a2), ("--onto", "feat", "A", a2)):
        r = world.land(*args)
        assert r.returncode == 2 and "--gated" in r.stderr and "LAND_PIN_GATE" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]
    r = world.land("--gated", "abc", "A", a2)                 # --gated alone means nothing
    assert r.returncode == 2


def test_onto_a_branch_behind_main_is_refused(world, monkeypatch):
    a2 = world.advance("A")
    code_branch(world)
    other = world.work / "super2"
    run("git", "clone", "-q", world.url("super"), str(other))
    commit(other, "someone else lands first")
    git(other, "push", "-q", "origin", "main")
    monkeypatch.setenv("LAND_PIN_GATE", "true")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 2 and "does not fast-forward origin/main" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]


def test_onto_a_failed_gate_pushes_nothing_and_gated_takes_the_tips_content(world, monkeypatch):
    # E has no dependents: no cascade, so the tip's content is the same on a second run
    e2 = world.advance("E")
    code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "false")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 1 and "the gate failed: nothing pushed" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]
    gated = git(world.super, "rev-parse", "HEAD")             # the tip the gate ran on, left for a look
    monkeypatch.delenv("LAND_PIN_GATE")
    git(world.super, "checkout", "-q", "feat")
    # a commit with other content is not the tip's: refused, nothing pushed
    r = world.land("--onto", "feat", "--gated", git(world.super, "rev-parse", "feat"), "E", e2)
    assert r.returncode == 1 and "is not this tip's content" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]
    # the gated commit's tree is the new tip's (the pin commit is made anew: its sha may differ, or not,
    # when made within the same second; the content is what counts)
    git(world.super, "checkout", "-q", "feat")
    r = world.land("--onto", "feat", "--gated", gated, "E", e2)
    assert r.returncode == 0, r.stdout + r.stderr
    git(world.super, "fetch", "-q", "origin")
    tip = git(world.super, "rev-parse", "origin/feat")
    assert git(world.super, "rev-parse", f"{tip}^{{tree}}") == \
        git(world.super, "rev-parse", f"{gated}^{{tree}}")


def test_onto_gated_is_refused_when_the_cascade_makes_new_commits(world):
    a2 = world.advance("A")                                   # A moves C, D and E: new commits each run
    code_branch(world)
    r = world.land("--onto", "feat", "--gated", "HEAD", "A", a2)
    assert r.returncode == 2 and "the cascade makes new commits in C, D, E" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]


def test_onto_dry_run_names_the_branch_and_the_gate(world, monkeypatch):
    a2 = world.advance("A")
    code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "just test")
    r = world.land("--dry-run", "--onto", "feat", "A", a2)
    assert r.returncode == 0 and "== onto feat" in r.stdout and "LAND_PIN_GATE (just test)" in r.stdout, \
        r.stdout + r.stderr
    assert "dry run: nothing changed" in r.stdout and world.remote_pin("A") == world.sha["A"]


# --- guards (issue 096): the gate tests what lands, and a moved main pushes nothing ----------------------

def test_a_checkout_changed_while_the_gate_ran_pushes_nothing(world, monkeypatch):
    e2 = world.advance("E")
    code_branch(world)
    # the gate's own run switches the checkout (139's case: a survey command in the same tree)
    monkeypatch.setenv("LAND_PIN_GATE", "git checkout -q --detach origin/main")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 1 and "changed while the gate ran" in r.stderr and ".: " in r.stderr, \
        r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]
    # or edits a tracked file in it
    git(world.super, "checkout", "-q", "feat")
    monkeypatch.setenv("LAND_PIN_GATE", "echo x >> code.txt")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 1 and "changed while the gate ran" in r.stderr and "code.txt" in r.stderr, \
        r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]


def test_an_uncommitted_change_before_the_gate_is_refused(world, monkeypatch):
    e2 = world.advance("E")
    code_branch(world)
    (world.super / "code.txt").write_text("edited, not committed\n")
    monkeypatch.setenv("LAND_PIN_GATE", "true")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode in (1, 2) and world.remote_pin("E") == world.sha["E"], r.stdout + r.stderr


def other_lands_on(world, name):
    """A shell line that lands a commit on `name`'s origin/main from another clone."""
    d = world.work / f"{name}-other"
    if not d.exists():
        run("git", "clone", "-q", world.url(name), str(d))
    return f"cd {d} && git pull -q --rebase origin main && git commit -q --allow-empty -m mid && git push -q origin main"


def test_a_main_that_moves_during_the_landing_pushes_nothing(world, monkeypatch):
    """The gate passes, but someone landed meanwhile: no component is pushed, so there is no
    partial landing (components moved, this repository's pins refused)."""
    a2 = world.advance("A")
    code_branch(world)
    c_main = git(world.origin / "C.git", "rev-parse", "main")
    monkeypatch.setenv("LAND_PIN_GATE", other_lands_on(world, "super"))
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 3 and "origin/main moved during the landing" in r.stderr, r.stdout + r.stderr
    assert git(world.origin / "C.git", "rev-parse", "main") == c_main   # C's bump not pushed
    assert world.remote_pin("A") == world.sha["A"]


def test_a_component_main_that_moves_pushes_nothing(world, monkeypatch):
    a2 = world.advance("A")
    code_branch(world)
    d_main = git(world.origin / "D.git", "rev-parse", "main")
    c_main = git(world.origin / "C.git", "rev-parse", "main")
    monkeypatch.setenv("LAND_PIN_GATE", other_lands_on(world, "E"))   # the last in the cascade
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 3 and "E's origin/main moved" in r.stderr, r.stdout + r.stderr
    assert git(world.origin / "C.git", "rev-parse", "main") == c_main  # nothing before E pushed either
    assert git(world.origin / "D.git", "rev-parse", "main") == d_main


def test_a_head_moved_after_the_build_pushes_nothing(world, monkeypatch):
    """The gate leaves HEAD elsewhere (with the tree unchanged, as a commit amended): the
    landing pushes the commits it built or nothing."""
    e2 = world.advance("E")
    code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "git commit -q --amend --no-edit --allow-empty -m moved")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 1, r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]


LOCK = '[[package]]\nname = "a"\nversion = "0.1.0"\n'
UNUSED = '\n[[patch.unused]]\nname = "rcl_interfaces"\nversion = "0.0.0"\n'


def lock_branch(world, name="feat"):
    """code_branch with a tracked Cargo.lock in the superproject."""
    s = world.super
    git(s, "fetch", "-q", "origin")
    git(s, "checkout", "-q", "-B", name, "origin/main")
    (s / "code.txt").write_text("uses A's new interface\n")
    (s / "Cargo.lock").write_text(LOCK)
    git(s, "add", "code.txt", "Cargo.lock")
    git(s, "commit", "-q", "-m", "code with a lock")
    git(s, "push", "-q", "origin", name)


def test_a_build_that_adds_unused_patches_to_a_lock_still_lands(world, monkeypatch):
    """colcon-cargo's patches make every build append [[patch.unused]] to a Cargo.lock: a build's
    own change, before or after the gate, not a change to what was tested."""
    e2 = world.advance("E")
    lock_branch(world)
    (world.super / "Cargo.lock").write_text(LOCK + UNUSED)          # an earlier build's, before
    extra = world.work / "unused.txt"
    extra.write_text(UNUSED.replace("rcl_interfaces", "builtin_interfaces"))
    monkeypatch.setenv("LAND_PIN_GATE", f"cat {extra} >> Cargo.lock")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("E", "feat") == e2


def test_a_real_change_to_a_lock_during_the_gate_is_refused(world, monkeypatch):
    e2 = world.advance("E")
    lock_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "sed -i 's/0.1.0/0.2.0/' Cargo.lock")
    r = world.land("--onto", "feat", "E", e2)
    assert r.returncode == 1 and "Cargo.lock" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("E") == world.sha["E"]


def _unpushed(world, rev="HEAD"):
    code = ("import sys; sys.path.insert(0, 'scripts'); import land_pin, json; "
            f"print(json.dumps(land_pin.unpushed({rev!r})))")
    import json
    return json.loads(run(sys.executable, "-c", code, cwd=world.super).stdout)


def test_a_pin_or_a_deps_gitlink_not_on_its_remote_is_named(world):
    """133: the gate may test a commit fetched from a local checkout, but this repository's pins
    are pushed only when every commit they name, and every deps/ gitlink of those, is on its
    remote's tracked branch."""
    assert _unpushed(world) == []
    a_dir = world.super / "src" / "C" / "deps" / "A"       # an A commit nobody pushed
    a_local = commit(a_dir, "A local")
    cdir = world.super / "src" / "C"
    git(cdir, "add", "deps/A")
    c_bad = commit(cdir, "C pins an unpushed A")
    git(cdir, "push", "-q", "origin", "HEAD:main")         # C itself is on its remote
    git(world.super, "add", "src/C")
    commit(world.super, "super pins C")
    assert _unpushed(world) == [f"src/C/deps/A {a_local[:12]}: not on its remote (origin/main)"]
    d_local = commit(world.super / "src" / "D", "D local")  # and a pin of a commit only local
    git(world.super, "add", "src/D")
    commit(world.super, "super pins D")
    got = _unpushed(world)
    assert f"src/D {d_local[:12]}: not on its remote (no branch or tag)" in got, got
    assert len(got) == 2, got
    _ = c_bad


def test_a_third_party_pin_on_its_default_branch_is_on_its_remote(world):
    """A third-party pin (not NEWSLabNTU's; color_names' default branch is master) is a release
    or a chosen commit: on its default branch or under a tag, no main asked of it."""
    run("git", "init", "-q", "--bare", "-b", "master", str(world.origin / "T.git"))
    t = world.work / "T"
    run("git", "clone", "-q", world.url("T"), str(t))
    git(t, "checkout", "-q", "-B", "master")
    sha = commit(t, "T 1")
    git(t, "push", "-q", "origin", "master")
    git(world.super, "submodule", "add", "-q", world.url("T"), "src/T")
    commit(world.super, "super pins T")
    assert _unpushed(world) == []
    commit(world.super / "src" / "T", "T local")      # on no branch, under no tag: named
    git(world.super, "add", "src/T")
    commit(world.super, "super pins a local T")
    assert [x.split()[0] for x in _unpushed(world)] == ["src/T"]
    _ = sha


def test_an_unpushed_pin_is_refused_before_any_component_is_pushed(world, monkeypatch):
    """133: the guard runs before any push too (the cascade's own commits passed over), so a
    landing that would be refused leaves every component's main where it was."""
    a2 = world.advance("A")
    s = world.super
    git(s, "fetch", "-q", "origin")
    git(s, "checkout", "-q", "-B", "feat", "origin/main")
    run("git", "init", "-q", "--bare", "-b", "main", str(world.origin / "T.git"))
    t = world.work / "T"                                   # a repository nothing depends on
    run("git", "clone", "-q", world.url("T"), str(t))
    git(t, "checkout", "-q", "-B", "main")
    commit(t, "T 1")
    git(t, "push", "-q", "origin", "main")
    git(s, "submodule", "add", "-q", world.url("T"), "src/T")
    t_local = commit(s / "src" / "T", "T local")          # a pin of a commit nobody pushed
    git(s, "add", "src/T", ".gitmodules")
    git(s, "commit", "-q", "-m", "code pinning a local T")
    git(s, "push", "-q", "origin", "feat")
    c_before = git(world.work / "C", "ls-remote", "origin", "main").split()[0]
    monkeypatch.setenv("LAND_PIN_GATE", "true")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 4 and f"src/T {t_local[:12]}" in r.stderr, r.stdout + r.stderr
    assert "nothing pushed" in r.stderr
    assert git(world.work / "C", "ls-remote", "origin", "main").split()[0] == c_before
    assert world.remote_pin("A") == world.sha["A"]


@pytest.mark.skipif(shutil.which("just") is None, reason="no just")
def test_a_landing_components_stale_generated_files_push_nothing(world, monkeypatch):
    """133 (aib's MuSHR rig): the gate runs each landing component's own `just check-generated`
    where it has one; a component whose generated files are stale refuses the landing."""
    a2 = world.advance("A")
    cdir = world.work / "C"                 # C's main gains a check that fails
    git(cdir, "pull", "-q", "--rebase", "origin", "main")
    (cdir / "justfile").write_text("check-generated:\n    @echo 'stale: gen/x.yaml' && false\n")
    git(cdir, "add", "justfile")
    git(cdir, "commit", "-q", "-m", "C: a generator check")
    git(cdir, "push", "-q", "origin", "main")
    code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", "true")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 1 and "C: stale: gen/x.yaml" in r.stderr, r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]           # nothing pushed
    (cdir / "justfile").write_text("check-generated:\n    @echo ok\n")    # fixed: it lands
    git(cdir, "commit", "-q", "-am", "C: check passes")
    git(cdir, "push", "-q", "origin", "main")
    git(world.super, "checkout", "-q", "-B", "feat", "origin/feat")   # the refused run's commits off
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 0 and "C: just check-generated: ok" in r.stdout, r.stdout + r.stderr


def test_a_component_not_landing_has_its_deps_synced_before_the_gate(world, monkeypatch):
    """094 P2's aib landing: a component the landing does not move kept a stale deps/ checkout,
    and the gate built against it. F depends only on B; landing A moves C, D and E, not F."""
    run("git", "init", "-q", "--bare", "-b", "main", str(world.origin / "F.git"))
    world.component("F", ("B",))
    s = world.super
    git(s, "fetch", "-q", "origin")
    git(s, "checkout", "-q", "-B", "feat", "origin/main")
    git(s, "submodule", "add", "-q", world.url("F"), "src/F")
    git(s, "submodule", "update", "-q", "--init", "--recursive", "src/F")
    git(s, "commit", "-q", "-m", "super adds F")
    git(s, "push", "-q", "origin", "feat")
    fdep = s / "src" / "F" / "deps" / "B"
    want = git(fdep, "rev-parse", "HEAD")
    git(fdep, "checkout", "-q", "--detach", "HEAD")            # a stale nested checkout: a local
    git(fdep, "commit", "-q", "--allow-empty", "-m", "stale")  # commit off F's gitlink
    assert git(fdep, "rev-parse", "HEAD") != want
    a2 = world.advance("A")
    monkeypatch.setenv("LAND_PIN_GATE", f"test \"$(git -C src/F/deps/B rev-parse HEAD)\" = {want}")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert git(fdep, "rev-parse", "HEAD") == want


def test_an_uninitialised_component_refuses_the_landing_by_name(world):
    """Issue 101: the components were the initialised checkouts under src/, so one not checked
    out was left out of the cascade and the pin check silently. They come from .gitmodules now,
    and an uninitialised one is refused by name before anything changes."""
    a2 = world.advance("A")
    git(world.super, "submodule", "deinit", "-q", "-f", "src/E")
    r = world.land("A", a2)
    assert r.returncode == 2 and "src/E" in r.stderr and "not initialised" in r.stderr, \
        r.stdout + r.stderr
    assert world.remote_pin("A") == world.sha["A"]           # nothing pushed
    git(world.super, "submodule", "update", "-q", "--init", "--recursive", "src/E")
    r = world.land("A", a2)
    assert r.returncode == 0, r.stdout + r.stderr


def test_a_dependencys_own_deps_are_synced_too(world, monkeypatch):
    """Issue 105: scensim_isaac_world's deps/autoware_isaac_bridge moved to aib's new commit, but
    that checkout's own deps/sim_vehicle_spec stayed at the old spec, and the gate tested the new
    aib against it. Here D's deps/C moves to C's cascade commit (A a2); D's deps/C/deps/A must
    follow, as in a --recursive clone."""
    a2 = world.advance("A")
    nested = world.super / "src" / "D" / "deps" / "C" / "deps" / "A"
    assert git(nested, "rev-parse", "HEAD") == world.sha["A"]      # the old one
    code_branch(world)
    monkeypatch.setenv("LAND_PIN_GATE", f"test \"$(git -C src/D/deps/C/deps/A rev-parse HEAD)\" = {a2}")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert git(nested, "rev-parse", "HEAD") == a2


def test_a_component_not_landing_is_at_the_tips_gitlink_for_the_gate(world, monkeypatch):
    """Issue 111: src/B, which landing A does not move, was left on a local commit (a change
    not landed yet), and the gate tested that instead of the tip's B. It is checked out at the
    tip's gitlink before the gate, its branch kept."""
    bdir = world.super / "src" / "B"
    want = git(bdir, "rev-parse", "HEAD")
    git(bdir, "checkout", "-q", "-b", "local-work")
    commit(bdir, "B, not landed")
    assert git(bdir, "rev-parse", "HEAD") != want
    code_branch(world)
    a2 = world.advance("A")
    monkeypatch.setenv("LAND_PIN_GATE", f"test \"$(git -C src/B rev-parse HEAD)\" = {want}")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert git(bdir, "rev-parse", "HEAD") == want
    assert git(bdir, "rev-parse", "local-work") != want          # the work is still there


def test_an_uncommitted_change_in_a_component_not_landing_refuses_by_name(world, monkeypatch):
    bdir = world.super / "src" / "B"
    (bdir / "f").write_text("edited, not committed\n")
    git(bdir, "add", "f")
    code_branch(world)
    a2 = world.advance("A")
    monkeypatch.setenv("LAND_PIN_GATE", "true")
    r = world.land("--onto", "feat", "A", a2)
    assert r.returncode == 1, r.stdout + r.stderr
    assert "src/B: " in r.stderr and "nothing pushed" in r.stderr


def test_the_pins_commit_moves_no_branch_another_worktree_holds(world):
    """Issue 115: `checkout -B land-pin` moved the branch other worktrees had checked out. The pins
    are committed on a detached HEAD now, so a worktree on any branch keeps it."""
    other = world.tmp / "other"
    git(world.super, "branch", "land-pin", "main")
    git(world.super, "worktree", "add", "-q", str(other), "land-pin")
    before = git(world.super, "rev-parse", "refs/heads/land-pin")
    a2 = world.advance("A")
    r = world.land("A", a2)
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("A") == a2
    assert git(world.super, "rev-parse", "refs/heads/land-pin") == before
    assert git(other, "symbolic-ref", "--short", "HEAD") == "land-pin"
    assert git(other, "diff", "--cached", "--name-only") == ""
    assert run("git", "symbolic-ref", "-q", "HEAD", cwd=world.super, check=False).returncode != 0
    assert git(world.super, "rev-parse", "HEAD") == git(world.super, "rev-parse", "origin/main")


def test_a_component_whose_main_another_worktree_holds_is_refused(world):
    """Issue 115: a landing resets a cascading component's main to origin/main; with main checked
    out in another worktree of that repository, that would move it under it: refused, nothing
    pushed."""
    c = world.super / "src" / "C"
    git(c, "checkout", "-q", "--detach")
    other = world.tmp / "c-other"
    git(c, "worktree", "add", "-q", str(other), "main")
    a2 = world.advance("A")
    remote_c = world.remote_pin("C")
    r = world.land("A", a2)
    assert r.returncode == 1
    assert "C: its main is checked out in another worktree" in r.stderr
    assert world.remote_pin("A") == world.sha["A"] and world.remote_pin("C") == remote_c


def forked(world, name="F", branch="fork"):
    """A component F whose src/ entry tracks `branch` (as the SSv2 fork's managed-ego-unforked):
    its origin has main and that branch; a commit on the branch only, its sha."""
    run("git", "init", "-q", "--bare", "-b", "main", str(world.origin / f"{name}.git"))
    d = world.clone(name)
    commit(d, f"{name} 1")
    git(d, "push", "-q", "origin", "main")
    git(d, "checkout", "-q", "-b", branch)
    git(d, "push", "-q", "origin", branch)
    s = world.super
    git(s, "submodule", "add", "-q", "-b", branch, world.url(name), f"src/{name}")
    git(s, "commit", "-q", "-m", f"super pins {name} on {branch}")
    git(s, "push", "-q", "origin", "main")
    sha = commit(d, f"{name} on {branch}")
    git(d, "push", "-q", "origin", branch)
    return sha


def test_a_target_on_its_tracked_branch_lands(world):
    """Issue 124: a submodule whose .gitmodules names a branch lands from that branch, not main."""
    f2 = forked(world)
    r = world.land("--dry-run", "F", f2[:9])
    assert r.returncode == 0 and "dry run: nothing changed" in r.stdout, r.stdout + r.stderr
    r = world.land("F", f2[:9])
    assert r.returncode == 0, r.stdout + r.stderr
    assert world.remote_pin("F") == f2
    assert world.check_pins().returncode == 0


def test_a_target_on_neither_its_branch_nor_main_is_refused_naming_the_branch(world):
    forked(world)
    d = world.work / "F"
    git(d, "checkout", "-q", "-b", "other")
    stray = commit(d, "F on other")
    git(d, "push", "-q", "origin", "other")
    r = world.land("--dry-run", "F", stray[:9])
    assert r.returncode == 2
    assert f"F {stray[:9]} is not on its origin/fork (the branch src/F tracks)" in r.stderr, r.stderr


def test_a_submodule_with_no_branch_still_lands_from_main(world):
    """The default: no `branch =` is main; a commit on another branch only is refused."""
    d = world.work / "A"
    git(d, "pull", "-q", "--rebase", "origin", "main")
    git(d, "checkout", "-q", "-b", "side")
    side = commit(d, "A on side")
    git(d, "push", "-q", "origin", "side")
    r = world.land("--dry-run", "A", side[:9])
    assert r.returncode == 2
    assert f"A {side[:9]} is not on its origin/main (the branch src/A tracks)" in r.stderr, r.stderr
    git(d, "checkout", "-q", "main")
    a2 = world.advance("A")
    assert world.land("--dry-run", "A", a2).returncode == 0


def test_the_cascade_refuses_a_component_tracking_another_branch_by_name(world):
    """Issue 124 (133): the cascade commits on and pushes a component's main; a component whose
    moving deps/ entry tracks another branch is refused, naming it, the entry and the branch."""
    c = world.work / "C"
    git(c, "pull", "-q", "--rebase", "origin", "main")
    git(c, "config", "-f", ".gitmodules", "submodule.deps/A.branch", "feat")
    git(c, "add", ".gitmodules")
    git(c, "commit", "-q", "-m", "C: deps/A tracks feat")
    git(c, "push", "-q", "origin", "main")
    a2 = world.advance("A")
    r = world.land("--dry-run", "A", a2)
    assert r.returncode == 2
    assert "C: its deps/A tracks feat" in r.stderr, r.stderr


def test_the_cascade_refuses_a_moving_component_whose_src_entry_tracks_another_branch(world):
    s = world.super
    git(s, "config", "-f", ".gitmodules", "submodule.src/C.branch", "feat")
    git(s, "add", ".gitmodules")
    git(s, "commit", "-q", "-m", "super: src/C tracks feat")
    git(s, "push", "-q", "origin", "main")
    a2 = world.advance("A")
    r = world.land("--dry-run", "A", a2)
    assert r.returncode == 2
    assert "C: src/C tracks feat" in r.stderr, r.stderr
