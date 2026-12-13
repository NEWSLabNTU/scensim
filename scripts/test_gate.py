"""scripts/gate.sh (issue 191) against a stub `just` in a throwaway repository: no real build."""
import os
import subprocess
from pathlib import Path

GATE = Path(__file__).resolve().parent / "gate.sh"

STUB = """#!/bin/bash
# a stub `just`: STUB_FAIL=<step> fails that step, STUB_DIRTY=<step> changes a tracked file,
# STUB_FIRST=<line> prints that line before a failing step's last one,
# STUB_LANE=ran|skipped picks `just test`'s last line, STUB_LOCK=<path> prints the gate lock's
# holder and whether the step inherited the lock's descriptor (#138)
step=$1
if [ -n "${STUB_LOCK:-}" ]; then
    echo "stub lock: $(cat "$STUB_LOCK")"
    for fd in /proc/$$/fd/*; do
        [ "$(readlink "$fd")" = "$STUB_LOCK" ] && echo "stub lock fd: inherited"
    done
fi
echo "stub env: MAKEFLAGS=${MAKEFLAGS:-} CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-} COLCON_DEFAULTS_FILE=${COLCON_DEFAULTS_FILE:-} PWD=$PWD"
echo "stub gpu: CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES-unset}"
echo "stub live: SCENSIM_TEST_PYDEPS=${SCENSIM_TEST_PYDEPS-unset} SCENSIM_TEST_REQUIRE_LIVE=${SCENSIM_TEST_REQUIRE_LIVE-unset}"
[ "${STUB_FAIL:-}" = "$step" ] && { [ -n "${STUB_FIRST:-}" ] && echo "$STUB_FIRST"; echo "$step broke"; exit 3; }
[ "${STUB_DIRTY:-}" = "$step" ] && echo dirt >> tracked.txt
if [ "$step" = test ]; then
    if [ "${STUB_LANE:-ran}" = ran ]; then
        echo "just test: done; Isaac-Python lane: ran (937 tests in 3 suites, OK)"
    else
        echo "just test: done; NOT RUN: the Isaac-Python lane: ISAAC_ROOT unset"
    fi
fi
echo "$step ok"
"""


def repo(tmp_path):
    r = tmp_path / "repo"
    r.mkdir()
    env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
               GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
    subprocess.run(["git", "init", "-q", str(r)], check=True)
    (r / "tracked.txt").write_text("x\n")
    subprocess.run(["git", "-C", str(r), "add", "tracked.txt"], check=True)
    subprocess.run(["git", "-C", str(r), "commit", "-qm", "one"], check=True, env=env)
    stub = tmp_path / "just-stub"
    stub.write_text(STUB)
    stub.chmod(0o755)
    return r, stub


BLAS_OK = "echo 'OpenBLAS core: Haswell in /stub'; echo 'result: ok'"


def pydeps(tmp_path, with_zmq=True):
    """A stand-in for SCENSIM_TEST_PYDEPS (#154): a directory holding an importable `zmq`."""
    d = tmp_path / ("pydeps" if with_zmq else "pydeps-empty")
    (d / "zmq").mkdir(parents=True, exist_ok=True) if with_zmq else d.mkdir(exist_ok=True)
    if with_zmq:
        (d / "zmq" / "__init__.py").write_text("")
    return str(d)


def df_stub(tmp_path, root_gb=500, tmp_gb=500, name="df"):
    """A stand-in for `df -Pk <path>` (#205): ${TMPDIR:-/tmp} itself has tmp_gb free, every
    other path root_gb (pytest's tmp_path is under /tmp too)."""
    f = tmp_path / f"{name}-{root_gb}-{tmp_gb}.sh"
    f.write_text(f"""#!/bin/bash
kb={root_gb * 1024 * 1024}
[ "$1" = "${{TMPDIR:-/tmp}}" ] && kb={tmp_gb * 1024 * 1024}
echo "Filesystem 1024-blocks Used Available Capacity Mounted on"
echo "/dev/stub 9999999999 1 $kb 1% /"
""")
    f.chmod(0o755)
    return str(f)


def gate(r, stub, tmp_path, dirname="g", isaac=None, host=None, blas=BLAS_OK, script=GATE,
         cwd=None, **stub_env):
    # the stub's own settings reach it through the clean environment's only door: a wrapper
    wrapper = tmp_path / f"just-{dirname}"
    exports = "".join(f"export {k}={v}\n" for k, v in stub_env.items())
    wrapper.write_text(f"#!/bin/bash\n{exports}exec {stub} \"$@\"\n")
    wrapper.chmod(0o755)
    carry = ("ISAAC_ROOT", "SCENSIM_BUILD_JOBS", "MAKEFLAGS", "CARGO_BUILD_JOBS",
             "COLCON_DEFAULTS_FILE", "CUDA_VISIBLE_DEVICES", "GATE_WRAP", "GATE_GPU",
             "OPENBLAS_CORETYPE", "SCENSIM_TEST_PYDEPS", "SCENSIM_TEST_REQUIRE_LIVE")
    env = {k: v for k, v in os.environ.items() if k not in carry}
    env["SCENSIM_TEST_PYDEPS"] = pydeps(tmp_path)
    env["GATE_DF"] = df_stub(tmp_path)          # #205: the host's disks never decide a test
    env.update(host or {})
    env = {k: v for k, v in env.items() if v is not None}
    env.update(GATE_JUST=str(wrapper), SCENSIM_GATE_ROOT=str(tmp_path / "gates"),
               GATE_LOCK=str(tmp_path / "gate.lock"))
    # the BLAS check (#88): a stub in place of scripts/blas_check.py, which this repo lacks
    check = tmp_path / f"blas-{dirname}.sh"
    check.write_text(f"#!/bin/bash\n{blas}\n")
    check.chmod(0o755)
    env["GATE_BLAS"] = str(check)
    if isaac:
        env["ISAAC_ROOT"] = isaac
    d = tmp_path / "gates" / dirname
    p = subprocess.run(["bash", str(script), "HEAD", str(d)], cwd=cwd or r, env=env,
                       capture_output=True, text=True)
    return p, d


def test_a_clean_gate_passes_and_names_the_commit_and_versions(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, isaac="/somewhere")
    assert p.returncode == 0, p.stderr
    sha = subprocess.run(["git", "-C", str(r), "rev-parse", "HEAD"], capture_output=True,
                         text=True).stdout.strip()
    line = p.stdout.strip().splitlines()[-1]
    assert line.startswith(f"gate ok {sha} tree ")
    assert "lint build test check clean; blas ok (Haswell); Isaac lane ran (937 tests)" in line
    assert "colcon-cargo-ros2 " in line and "rustfmt " in line
    assert (d / "gate.txt").read_text().splitlines()[0] == line
    assert "status after check: []" in (d / "gate.log").read_text()


def test_without_isaac_the_summary_says_so(tmp_path):
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path, STUB_LANE="skipped")
    assert p.returncode == 0, p.stderr
    assert "Isaac lane: not on this host (ISAAC_ROOT unset)" in p.stdout


def test_a_skipped_lane_fails_where_isaac_is_set(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, isaac="/somewhere", STUB_LANE="skipped")
    assert p.returncode == 1
    assert "at test: ISAAC_ROOT is set but the Isaac-Python lane did not run" in p.stderr
    assert (d / "gate.txt").read_text().startswith("gate FAILED ")


def test_a_dirty_tree_after_a_step_fails_naming_it(tmp_path):
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path, STUB_DIRTY="build")
    assert p.returncode == 1
    assert "at build: tracked changes after the step:" in p.stderr
    assert "tracked.txt" in p.stderr


def test_a_failing_step_fails_the_gate(tmp_path):
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path, STUB_FAIL="check")
    assert p.returncode == 1
    assert "at check: `just check` exited non-zero (last line: check broke)" in p.stderr
    assert "first:" not in p.stderr


def test_a_failing_step_quotes_its_first_diff_line(tmp_path):
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path, STUB_FAIL="check",
                STUB_FIRST="'Diff in src/profiles.rs:521:'")
    assert p.returncode == 1
    assert ("(last line: check broke; first: Diff in src/profiles.rs:521:)"
            in p.stderr), p.stderr


def test_an_existing_directory_is_refused(tmp_path):
    r, stub = repo(tmp_path)
    (tmp_path / "gates" / "g").mkdir(parents=True)
    p, _ = gate(r, stub, tmp_path)
    assert p.returncode == 2
    assert "exists (a gate never reuses a tree)" in p.stderr


def test_an_unknown_commit_is_refused(tmp_path):
    r, _ = repo(tmp_path)
    p = subprocess.run(["bash", str(GATE), "0" * 40], cwd=r, capture_output=True, text=True,
                       env=dict(os.environ, SCENSIM_GATE_ROOT=str(tmp_path / "gates"),
                                SCENSIM_TEST_PYDEPS=pydeps(tmp_path)))
    assert p.returncode == 2 and "not a commit here" in p.stderr


def test_the_gate_carries_the_hosts_settings_and_names_them(tmp_path):
    """118's gap: .env and an allow-list of the caller's host settings reach the steps."""
    r, stub = repo(tmp_path)
    (r / ".env").write_text("SCENSIM_GATE_TEST=1\n")
    p, d = gate(r, stub, tmp_path, host={"MAKEFLAGS": "-j3", "CARGO_BUILD_JOBS": "4",
                                         "COLCON_DEFAULTS_FILE": "/c.yaml",
                                         "SOMETHING_ELSE": "x"})
    assert p.returncode == 0, p.stderr
    assert (d / ".env").read_text() == "SCENSIM_GATE_TEST=1\n"
    log = (d / "gate.log").read_text()
    assert "stub env: MAKEFLAGS=-j3 CARGO_BUILD_JOBS=4 COLCON_DEFAULTS_FILE=/c.yaml" in log
    assert "SOMETHING_ELSE" not in log
    line = p.stdout.strip().splitlines()[-1]
    assert line.endswith("; carried .env MAKEFLAGS CARGO_BUILD_JOBS COLCON_DEFAULTS_FILE "
                         "SCENSIM_TEST_PYDEPS"), line


def driver_worktree(r, tmp_path):
    """#289: a gate driven from a fresh worktree of the primary checkout, which has no .env."""
    w = tmp_path / "driver"
    subprocess.run(["git", "-C", str(r), "worktree", "add", "-q", "--detach", str(w), "HEAD"],
                   check=True)
    return w


def test_a_driver_worktree_without_env_carries_the_primary_checkouts(tmp_path):
    """#289: the driver worktree has no .env, so ISAAC_ROOT never reached the steps."""
    r, stub = repo(tmp_path)
    (r / ".env").write_text("ISAAC_ROOT=/somewhere\nSCENSIM_GATE_TEST=1\n")
    w = driver_worktree(r, tmp_path)
    p, d = gate(r, stub, tmp_path, cwd=w)
    assert p.returncode == 0, p.stderr
    assert (d / ".env").read_text() == "ISAAC_ROOT=/somewhere\nSCENSIM_GATE_TEST=1\n"
    line = p.stdout.strip().splitlines()[-1]
    assert "carried .env(primary checkout) SCENSIM_TEST_PYDEPS" in line, line
    assert str(r.resolve()) not in line and str(tmp_path) not in line, line
    assert "Isaac lane ran (937 tests)" in line, line


def test_the_driver_worktrees_own_env_wins(tmp_path):
    r, stub = repo(tmp_path)
    (r / ".env").write_text("SCENSIM_GATE_TEST=primary\n")
    w = driver_worktree(r, tmp_path)
    (w / ".env").write_text("SCENSIM_GATE_TEST=own\n")
    p, d = gate(r, stub, tmp_path, cwd=w)
    assert p.returncode == 0, p.stderr
    assert (d / ".env").read_text() == "SCENSIM_GATE_TEST=own\n"
    assert p.stdout.strip().splitlines()[-1].endswith("; carried .env SCENSIM_TEST_PYDEPS")


def test_isaac_root_in_the_carried_env_requires_the_lane(tmp_path):
    """#289: an ISAAC_ROOT the steps get from .env (just's dotenv-load) counts as set."""
    r, stub = repo(tmp_path)
    (r / ".env").write_text("ISAAC_ROOT='/somewhere'\n")
    w = driver_worktree(r, tmp_path)
    p, d = gate(r, stub, tmp_path, cwd=w, STUB_LANE="skipped")
    assert p.returncode == 1
    assert ("at test: ISAAC_ROOT is set (in .env) but the Isaac-Python lane did not run"
            in p.stderr), p.stderr


def test_a_lane_that_ran_is_never_reported_as_not_run(tmp_path):
    """#289: the NOT RUN wording only where ISAAC_ROOT is really unset."""
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path)
    assert p.returncode == 0, p.stderr
    line = p.stdout.strip().splitlines()[-1]
    assert "Isaac lane ran (937 tests)" in line and "not on this host" not in line, line


def test_gate_wrap_runs_every_step_under_it(tmp_path):
    r, stub = repo(tmp_path)
    wrap = tmp_path / "wrap.sh"
    marks = tmp_path / "wrapped.txt"
    wrap.write_text(f"#!/bin/bash\necho \"$*\" >> {marks}\nexec \"$@\"\n")
    wrap.chmod(0o755)
    p, _ = gate(r, stub, tmp_path, host={"GATE_WRAP": str(wrap)})
    assert p.returncode == 0, p.stderr
    assert [ln.split()[-1] for ln in marks.read_text().splitlines()] == ["lint", "build", "test", "check"]
    assert p.stdout.strip().splitlines()[-1].endswith(
        f"; carried SCENSIM_TEST_PYDEPS; under {wrap}")


# --- issue 269: a gate runs on the CPU unless GATE_GPU names a GPU ---------------------------

def gpu_seen(d):
    """The CUDA_VISIBLE_DEVICES each step saw, from the stub's own report."""
    return {ln.split("=", 1)[1] for ln in (d / "gate.log").read_text().splitlines()
            if ln.startswith("stub gpu: CUDA_VISIBLE_DEVICES=")}


def test_a_gate_hides_every_gpu_by_default(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, isaac="/somewhere")
    assert p.returncode == 0, p.stderr
    assert gpu_seen(d) == {"-1"}
    assert "; Isaac lane ran (937 tests); cpu-only; " in p.stdout.strip().splitlines()[-1]


def test_an_empty_cuda_visible_devices_still_hides_every_gpu(tmp_path):
    """139's case: an empty value was not carried, and env -i left every GPU visible."""
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"CUDA_VISIBLE_DEVICES": ""})
    assert p.returncode == 0, p.stderr
    assert gpu_seen(d) == {"-1"}
    assert "; cpu-only; " in p.stdout.strip().splitlines()[-1]


def test_the_callers_cuda_visible_devices_gives_the_gate_no_gpu(tmp_path):
    """The gate command every peer ran carried CUDA_VISIBLE_DEVICES=1: that is not a request."""
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"CUDA_VISIBLE_DEVICES": "1"})
    assert p.returncode == 0, p.stderr
    assert gpu_seen(d) == {"-1"}
    line = p.stdout.strip().splitlines()[-1]
    assert "; cpu-only; " in line and "CUDA_VISIBLE_DEVICES" not in line.split("; carried ")[1]


def test_gate_gpu_names_the_gpu_the_steps_see(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"GATE_GPU": "1", "CUDA_VISIBLE_DEVICES": "0"})
    assert p.returncode == 0, p.stderr
    assert gpu_seen(d) == {"1"}
    assert "; GPU 1; " in p.stdout.strip().splitlines()[-1]


def test_a_gate_gpu_that_names_no_gpu_is_refused(tmp_path):
    r, stub = repo(tmp_path)
    for bad in ("", "-1", "x", "1;2"):
        p, d = gate(r, stub, tmp_path, dirname=f"g{len(bad)}{bad.isdigit()}",
                    host={"GATE_GPU": bad})
        assert p.returncode == 2, (bad, p.stdout, p.stderr)
        assert "GATE_GPU" in p.stderr and not d.exists(), (bad, p.stderr)



def driver(tmp_path):
    """A driver checkout: a repository whose scripts/gate.sh is this gate.sh, committed."""
    dr = tmp_path / "driver"
    (dr / "scripts").mkdir(parents=True)
    script = dr / "scripts" / "gate.sh"
    script.write_text(GATE.read_text())
    env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
               GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
    subprocess.run(["git", "init", "-q", str(dr)], check=True)
    subprocess.run(["git", "-C", str(dr), "add", "scripts/gate.sh"], check=True)
    subprocess.run(["git", "-C", str(dr), "commit", "-qm", "driver"], check=True, env=env)
    head = subprocess.run(["git", "-C", str(dr), "rev-parse", "HEAD"], capture_output=True,
                          text=True, check=True).stdout.strip()
    return script, head


def test_the_line_names_the_driver_whose_gate_script_ran(tmp_path):
    # issue #109: `just gate` runs the calling checkout's gate.sh, so the line names that
    # checkout's commit; a stale driver then shows in the attestation
    r, stub = repo(tmp_path)
    script, head = driver(tmp_path)
    p, d = gate(r, stub, tmp_path, script=script)
    assert p.returncode == 0, p.stderr
    line = p.stdout.strip().splitlines()[-1]
    assert f"; cpu-only; driver {head[:8]}; colcon-cargo-ros2 " in line
    assert "+edited" not in line


def test_an_edited_driver_script_is_marked(tmp_path):
    r, stub = repo(tmp_path)
    script, head = driver(tmp_path)
    script.write_text(script.read_text() + "\n# a local edit\n")
    p, d = gate(r, stub, tmp_path, script=script)
    assert p.returncode == 0, p.stderr
    assert f"; driver {head[:8]}+edited; " in p.stdout.strip().splitlines()[-1]



# --- #138: one gate at a time per host, a lock the kernel releases ---------------------------

def hold_lock(path, holder):
    """Hold the gate lock as a running gate does, its holder line in it."""
    import fcntl
    f = open(path, "a+")
    fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    f.seek(0)
    f.truncate()
    f.write(holder + "\n")
    f.flush()
    return f


def test_a_second_gate_on_the_host_is_refused_naming_the_first(tmp_path):
    r, stub = repo(tmp_path)
    first = "f" * 40 + " by someone pid 4242 in /x/gate-ffffffff since 2026-12-04T22:00:00+08:00"
    held = hold_lock(tmp_path / "gate.lock", first)
    try:
        p, d = gate(r, stub, tmp_path)
    finally:
        held.close()
    assert p.returncode == 2, (p.stdout, p.stderr)
    assert " at lock: " in p.stderr and "f" * 40 in p.stderr, p.stderr
    assert not d.exists()


def test_a_running_gate_holds_the_lock_and_names_itself_and_no_step_inherits_it(tmp_path):
    r, stub = repo(tmp_path)
    lock = tmp_path / "gate.lock"
    p, d = gate(r, stub, tmp_path, STUB_LOCK=str(lock))
    assert p.returncode == 0, p.stderr
    sha = subprocess.run(["git", "-C", str(r), "rev-parse", "HEAD"], capture_output=True,
                         text=True).stdout.strip()
    log = (d / "gate.log").read_text()
    assert f"stub lock: {sha} by " in log and str(d) in log, log
    assert "stub lock fd: inherited" not in log


def test_a_gate_runs_once_the_holder_lets_go(tmp_path):
    r, stub = repo(tmp_path)
    hold_lock(tmp_path / "gate.lock", "someone").close()
    p, d = gate(r, stub, tmp_path)
    assert p.returncode == 0, p.stderr


# --- scripts/gate_clean.sh: a landed gate's worktree goes, a rebased one's SHA is tagged ----

CLEAN = Path(__file__).resolve().parent / "gate_clean.sh"
ENV = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
           GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")


def git(r, *a):
    return subprocess.run(["git", "-C", str(r), *a], check=True, capture_output=True,
                          text=True, env=ENV).stdout.strip()


def commit(r, name, text):
    (r / name).write_text(text)
    git(r, "add", name)
    git(r, "commit", "-qm", name)
    return git(r, "rev-parse", "HEAD")


def landed_repo(tmp_path):
    """A clone of a bare origin with one commit on main, and a gate worktree root."""
    origin = tmp_path / "origin.git"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(origin)], check=True)
    r = tmp_path / "work"
    subprocess.run(["git", "clone", "-q", str(origin), str(r)], check=True,
                   capture_output=True)
    git(r, "checkout", "-q", "-b", "main")
    commit(r, "a.txt", "a\n")
    git(r, "push", "-q", "origin", "main")
    return r, tmp_path / "gates"


def gate_tree(r, root, sha):
    d = root / f"gate-{sha[:8]}"
    git(r, "worktree", "add", "-q", "--detach", str(d), sha)
    return d


def clean(r, root, sha, *extra):
    return subprocess.run(["bash", str(CLEAN), sha, *extra], cwd=r, capture_output=True,
                          text=True, env=dict(ENV, SCENSIM_GATE_ROOT=str(root)))


def test_gate_clean_removes_a_worktree_whose_commit_is_on_origin(tmp_path):
    r, root = landed_repo(tmp_path)
    sha = commit(r, "b.txt", "b\n")
    d = gate_tree(r, root, sha)
    git(r, "push", "-q", "origin", "main")
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    assert not d.exists() and "tag gate/" not in p.stdout    # (the echo names notag:=)
    assert git(r, "tag", "-l") == ""


def test_gate_clean_echoes_each_flag_as_true_or_false(tmp_path):
    """The first line names every flag as given: 139 saw `notag:=true1` (the flag's internal 1
    printed after its name)."""
    r, root = landed_repo(tmp_path)
    for extra, want in (((), "notag:=false unlanded:=false"),
                        (("notag:=true",), "notag:=true unlanded:=false"),
                        (("unlanded:=true", "dry_run:=true"), "notag:=false unlanded:=true"),
                        (("notag:=true", "unlanded:=true", "dry_run:=true"),
                         "notag:=true unlanded:=true")):
        sha = commit(r, f"f{len(extra)}{want[6]}", "x")
        git(r, "push", "-q", "origin", "main")
        gate_tree(r, root, sha)
        first = clean(r, root, sha, *extra).stdout.splitlines()[0]
        assert want in first, first
        assert "true1" not in first and "false1" not in first, first
        assert ("dry_run:=true" in first) == ("dry_run:=true" in extra), first


def rebased_gate(tmp_path):
    r, root = landed_repo(tmp_path)
    git(r, "checkout", "-q", "-b", "topic")
    sha = commit(r, "b.txt", "b\n")
    d = gate_tree(r, root, sha)
    git(r, "checkout", "-q", "main")
    commit(r, "c.txt", "c\n")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "topic")
    git(r, "rebase", "-q", "main")
    git(r, "push", "-q", "origin", "topic:main")
    git(r, "checkout", "-q", "main")
    git(r, "branch", "-q", "-f", "topic", "main")
    return r, root, sha, d


def test_gate_clean_notag_keeps_a_rebased_gate_and_prints_the_tag_command(tmp_path):
    """118's user gives their own go for every tag: notag never tags."""
    r, root, sha, d = rebased_gate(tmp_path)
    p = clean(r, root, sha, "notag:=true")
    assert p.returncode == 1, p.stdout + p.stderr
    assert d.exists() and git(r, "tag", "-l") == ""
    assert f"  git tag gate/gate-{sha[:8]} {sha} && just gate-clean {sha}" in p.stdout


def test_gate_clean_notag_still_removes_a_gate_on_origin(tmp_path):
    r, root = landed_repo(tmp_path)
    sha = commit(r, "b.txt", "b\n")
    d = gate_tree(r, root, sha)
    git(r, "push", "-q", "origin", "main")
    p = clean(r, root, sha, "notag:=true")
    assert p.returncode == 0 and not d.exists(), p.stdout + p.stderr


def test_gate_clean_tags_a_gate_that_landed_rebased(tmp_path):
    r, root = landed_repo(tmp_path)
    git(r, "checkout", "-q", "-b", "topic")
    sha = commit(r, "b.txt", "b\n")
    d = gate_tree(r, root, sha)
    git(r, "checkout", "-q", "main")
    commit(r, "c.txt", "c\n")                         # main moved while the gate ran
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "topic")
    git(r, "rebase", "-q", "main")                    # the rebased commit is what lands
    git(r, "push", "-q", "origin", "topic:main")
    git(r, "checkout", "-q", "main")
    git(r, "branch", "-q", "-f", "topic", "main")     # nothing local holds the gated SHA
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    tag = f"gate/gate-{sha[:8]}"
    assert f"tag {tag} -> {sha}" in p.stdout
    assert git(r, "rev-parse", f"{tag}^{{commit}}") == sha
    assert not d.exists()


def test_gate_clean_keeps_a_gate_whose_commit_has_not_landed(tmp_path):
    r, root = landed_repo(tmp_path)
    sha = commit(r, "b.txt", "b\n")
    d = gate_tree(r, root, sha)
    p = clean(r, root, sha)
    assert p.returncode == 1 and "kept" in p.stdout
    assert d.exists() and git(r, "tag", "-l") == ""


def test_gate_clean_keeps_a_worktree_with_tracked_changes(tmp_path):
    r, root = landed_repo(tmp_path)
    sha = commit(r, "b.txt", "b\n")
    git(r, "push", "-q", "origin", "main")
    d = gate_tree(r, root, sha)
    (d / "b.txt").write_text("changed\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "has tracked changes: kept" in p.stdout
    assert d.exists()


# --- gate_clean.sh: a commit rebased past a docs-only neighbour (211's, 243's 9574e315) ------
# A commit whose patch-id changed in a rebase only because docs/ context moved (another
# issue's index row beside its own) counts as landed: outside docs/ its patch must be the
# same, context and all; inside docs/ its added and removed lines, context ignored.

INDEX = "r209\nr210\nr211 open\nr212\nr213\n"


def wfile(r, name, text):
    (r / name).parent.mkdir(parents=True, exist_ok=True)
    (r / name).write_text(text)
    git(r, "add", name)


def docs_context_gate(tmp_path, topic_index="r209\nr210\nr211 fixed\nr212\nr213\n",
                      main_index="r209\nr210\nr211 open\nr212\nr213\nr214\n",
                      main_code=None, resolve=None, amend=None):
    """main has an issue index and a code file; topic changes the code and its index row
    (two commits, the gated stack); main then gains a neighbour row (and, if asked, a code
    change); topic is rebased onto it and pushed as main; nothing local holds the gated SHA."""
    r, root = landed_repo(tmp_path)
    wfile(r, "docs/issues/README.md", INDEX)
    wfile(r, "src/code.py", "a = 1\nb = 2\nc = 3\nd = 4\n")
    git(r, "commit", "-qm", "index and code")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "-b", "topic")
    wfile(r, "src/code.py", "a = 1\nb = 20\nc = 3\nd = 4\n")
    git(r, "commit", "-qm", "code: b is 20")
    wfile(r, "docs/issues/README.md", topic_index)
    git(r, "commit", "-qm", "docs: 211 fixed")
    sha = git(r, "rev-parse", "HEAD")
    d = gate_tree(r, root, sha)
    git(r, "checkout", "-q", "main")
    wfile(r, "docs/issues/README.md", main_index)
    if main_code:
        wfile(r, "src/code.py", main_code)
    git(r, "commit", "-qm", "docs: 214 filed")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "topic")
    p = subprocess.run(["git", "-C", str(r), "rebase", "-q", "main"], capture_output=True,
                       text=True, env=ENV)
    if p.returncode:                         # a conflict: resolve it as the test says
        resolve(r)
        subprocess.run(["git", "-C", str(r), "-c", "core.editor=true", "rebase", "--continue"],
                       check=True, capture_output=True, env=ENV)
    if amend:                                # the rebased docs commit changed by hand
        amend(r)
        git(r, "commit", "-q", "--amend", "--no-edit")
    git(r, "push", "-q", "origin", "topic:main")
    git(r, "checkout", "-q", "main")
    git(r, "pull", "-q", "--ff-only", "origin", "main")
    git(r, "branch", "-q", "-D", "topic")
    return r, root, sha, d


def take_both_rows(text):
    def resolve(r):
        wfile(r, "docs/issues/README.md", text)
    return resolve


def test_a_stack_whose_docs_context_moved_in_a_rebase_counts_as_landed(tmp_path):
    r, root, sha, d = docs_context_gate(
        tmp_path, resolve=take_both_rows("r209\nr210\nr211 fixed\nr212\nr213\nr214\n"))
    assert git(r, "cherry", "origin/main", sha, git(r, "merge-base", sha, "origin/main"))\
        .count("+") == 1                                          # today's check: kept
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "outside docs/, its docs/ lines identical with context ignored" in p.stdout
    assert f"tag gate/gate-{sha[:8]} -> {sha}" in p.stdout
    assert not d.exists()


def test_a_docs_commit_over_several_files_counts_as_landed(tmp_path):
    """211's own shape: the docs commit adds a section to its issue file, edits a design doc
    and its index row. (On gate-3d2c60c5 git 2.34's patch-id of the whole -U0 diff differed
    between the two commits while every file's agreed, so files are compared one by one; this
    small shape does not reproduce that, the live dry run on gate-3d2c60c5 did.)"""
    def more(r):
        wfile(r, "docs/issues/211-x.md", "# 211\n\n**Status:** fixed\n\n## The fix\n\n- a\n- b\n")
        wfile(r, "docs/design/assets.md", "# Assets\n\n1. fetch\n2. check the disk\n")
    r, root = landed_repo(tmp_path)
    wfile(r, "docs/issues/README.md", INDEX)
    wfile(r, "docs/issues/211-x.md", "# 211\n\n**Status:** open\n")
    wfile(r, "docs/design/assets.md", "# Assets\n\n1. fetch\n")
    git(r, "commit", "-qm", "index")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "-b", "topic")
    more(r)
    wfile(r, "docs/issues/README.md", "r209\nr210\nr211 fixed\nr212\nr213\n")
    git(r, "commit", "-qm", "docs: 211 fixed")
    sha = git(r, "rev-parse", "HEAD")
    d = gate_tree(r, root, sha)
    git(r, "checkout", "-q", "main")
    wfile(r, "docs/issues/README.md", "r209\nr210\nr211 open\nr212\nr213\nr214\n")
    git(r, "commit", "-qm", "docs: 214 filed")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "topic")
    git(r, "rebase", "-q", "main")
    git(r, "push", "-q", "origin", "topic:main")
    git(r, "checkout", "-q", "main")
    git(r, "pull", "-q", "--ff-only", "origin", "main")
    git(r, "branch", "-q", "-D", "topic")
    p = clean(r, root, sha, "dry_run:=true")
    assert p.returncode == 0 and "would remove" in p.stdout, p.stdout + p.stderr
    assert d.exists()


def test_one_of_two_docs_files_gaining_a_different_line_is_kept(tmp_path):
    """The file-by-file comparison is no weaker (133): two docs files, the index row's context
    moved, and the other file gains a line in the rebase; kept."""
    r, root = landed_repo(tmp_path)
    wfile(r, "docs/issues/README.md", INDEX)
    wfile(r, "docs/issues/211-x.md", "# 211\n\n**Status:** open\n")
    git(r, "commit", "-qm", "index")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "-b", "topic")
    wfile(r, "docs/issues/211-x.md", "# 211\n\n**Status:** fixed\n")
    wfile(r, "docs/issues/README.md", "r209\nr210\nr211 fixed\nr212\nr213\n")
    git(r, "commit", "-qm", "docs: 211 fixed")
    sha = git(r, "rev-parse", "HEAD")
    d = gate_tree(r, root, sha)
    git(r, "checkout", "-q", "main")
    wfile(r, "docs/issues/README.md", "r209\nr210\nr211 open\nr212\nr213\nr214\n")
    git(r, "commit", "-qm", "docs: 214 filed")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "topic")
    git(r, "rebase", "-q", "main")
    wfile(r, "docs/issues/211-x.md", "# 211\n\n**Status:** fixed\n\nA line the gate never saw.\n")
    git(r, "commit", "-q", "--amend", "--no-edit")
    git(r, "push", "-q", "origin", "topic:main")
    git(r, "checkout", "-q", "main")
    git(r, "pull", "-q", "--ff-only", "origin", "main")
    git(r, "branch", "-q", "-D", "topic")
    assert "A line the gate never saw." in git(r, "show", "origin/main:docs/issues/211-x.md")
    p = clean(r, root, sha, "dry_run:=true")
    assert p.returncode == 1 and "kept" in p.stdout, p.stdout + p.stderr
    p = clean(r, root, sha)
    assert p.returncode == 1 and d.exists() and git(r, "tag", "-l") == ""


def test_a_docs_line_changed_in_the_rebase_is_kept(tmp_path):
    r, root, sha, d = docs_context_gate(
        tmp_path, amend=take_both_rows("r209\nr210\nr211 fixed, reworded\nr212\nr213\nr214\n"))
    assert "r211 fixed, reworded" in git(r, "show", "origin/main:docs/issues/README.md")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "kept" in p.stdout, p.stdout + p.stderr
    assert d.exists() and git(r, "tag", "-l") == ""


def test_a_code_hunk_whose_context_moved_is_kept(tmp_path):
    r, root, sha, d = docs_context_gate(
        tmp_path, main_index=INDEX, main_code="a = 1\nb = 2\nc = 30\nd = 4\n",
        resolve=lambda r: wfile(r, "src/code.py", "a = 1\nb = 20\nc = 30\nd = 4\n"))
    assert git(r, "show", "origin/main:src/code.py") == "a = 1\nb = 20\nc = 30\nd = 4"
    base = git(r, "merge-base", sha, "origin/main")
    assert git(r, "cherry", "origin/main", sha, base).count("+") >= 1   # the code commit moved
    p = clean(r, root, sha)
    assert p.returncode == 1 and "kept" in p.stdout, p.stdout + p.stderr
    assert d.exists()


def test_two_counterparts_with_the_same_subject_are_kept(tmp_path):
    r, root, sha, d = docs_context_gate(
        tmp_path, resolve=take_both_rows("r209\nr210\nr211 fixed\nr212\nr213\nr214\n"))
    msg = git(r, "log", "-1", "--format=%s", "origin/main")
    date = git(r, "log", "-1", "--format=%ad", "--date=raw", "origin/main")
    wfile(r, "other.txt", "x\n")
    subprocess.run(["git", "-C", str(r), "commit", "-qm", msg], check=True,
                   env=dict(ENV, GIT_AUTHOR_DATE=date))
    git(r, "push", "-q", "origin", "main")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "kept" in p.stdout, p.stdout + p.stderr
    assert d.exists()


def test_a_dry_run_reports_and_removes_nothing(tmp_path):
    r, root, sha, d = docs_context_gate(
        tmp_path, resolve=take_both_rows("r209\nr210\nr211 fixed\nr212\nr213\nr214\n"))
    p = clean(r, root, sha, "dry_run:=true")
    assert p.returncode == 0, p.stdout + p.stderr
    assert "dry run: would tag" in p.stdout and "would remove" in p.stdout
    assert d.exists() and git(r, "tag", "-l") == ""


# --- gate_clean.sh after an interrupted checkout, and --dir (issue 191's fifth follow-up) ----

def git_f(r, *a):
    """git with file:// submodules allowed (a test's local origins)."""
    return git(r, "-c", "protocol.file.allow=always", *a)


def repo_with_submodule(tmp_path):
    """A superproject on a bare origin pinning one submodule (two files) on its own origin."""
    sub_origin = tmp_path / "sub.git"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(sub_origin)], check=True)
    s = tmp_path / "subwork"
    subprocess.run(["git", "clone", "-q", str(sub_origin), str(s)], check=True,
                   capture_output=True)
    git(s, "checkout", "-q", "-b", "main")
    commit(s, "one.txt", "1\n")
    commit(s, "two.txt", "2\n")
    git(s, "push", "-q", "origin", "main")
    r, root = landed_repo(tmp_path)
    git_f(r, "submodule", "add", "-q", str(sub_origin), "sub")
    git(r, "commit", "-qm", "sub")
    git(r, "push", "-q", "origin", "main")
    return r, root, git(r, "rev-parse", "HEAD")


def sub_gate(r, root, sha, name=None):
    d = root / (name or f"gate-{sha[:8]}")
    git(r, "worktree", "add", "-q", "--detach", str(d), sha)
    git_f(d, "submodule", "update", "-q", "--init", "--recursive")
    return d


def test_gate_clean_removes_a_gate_whose_submodule_checkout_was_cut_short(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha)
    (d / "sub" / "one.txt").unlink()
    (d / "sub" / "two.txt").unlink()                   # a clone stopped before its checkout
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    pin = git(r, "ls-tree", sha, "sub").split()[2]
    assert f"sub: an interrupted checkout at {pin[:8]}, 2 files missing" in p.stdout
    assert not d.exists()


def test_gate_clean_keeps_a_submodule_with_an_edit(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha)
    (d / "sub" / "one.txt").unlink()
    (d / "sub" / "two.txt").write_text("edited\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "sub/two.txt: a tracked change ( M): kept" in p.stdout
    assert d.exists()


def test_gate_clean_keeps_a_submodule_at_another_commit(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha)
    commit(d / "sub", "three.txt", "3\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "not its pin" in p.stdout and d.exists()


def test_gate_clean_keeps_a_superprojects_own_change(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha)
    (d / "a.txt").write_text("changed\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "a.txt: a tracked change ( M): kept" in p.stdout
    assert d.exists()


def test_gate_clean_dir_removes_a_custom_named_gate(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha, name=f"gate-{sha[:8]}-2")
    assert clean(r, root, sha).returncode == 1          # not at the default path
    p = clean(r, root, sha, f"dir:={d}")
    assert p.returncode == 0, p.stdout + p.stderr
    assert not d.exists()


def test_gate_clean_dir_refuses_a_worktree_at_another_commit(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    first = git(r, "rev-parse", "HEAD~1")
    d = sub_gate(r, root, first, name="gate-other")
    p = clean(r, root, sha, f"dir:={d}")
    assert p.returncode == 1 and f"not {sha}: refused" in p.stdout and d.exists()


def test_gate_clean_dir_refuses_a_directory_that_is_no_worktree(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    stray = tmp_path / "stray"
    stray.mkdir()
    (stray / "keep.txt").write_text("mine\n")
    p = clean(r, root, sha, f"dir:={stray}")
    assert p.returncode == 1 and "is not a worktree of this repository: refused" in p.stdout
    assert (stray / "keep.txt").read_text() == "mine\n"


# --- a pipe into grep -q under pipefail (issue 242) ------------------------------------------

def padded_git(tmp_path):
    """A `git` whose `worktree list --porcelain` prints the real list, then 2 MB more: a reader
    that stops at its match leaves it writing, and it dies of SIGPIPE (141)."""
    import shutil
    real = shutil.which("git")
    b = tmp_path / "bin"
    b.mkdir()
    (b / "git").write_text(f"""#!/bin/bash
if [ "$1 $2 $3" = "worktree list --porcelain" ]; then
    "{real}" "$@" || exit
    yes "worktree /nonexistent/padding" | head -c 2000000
    exit $?
fi
exec "{real}" "$@"
""")
    (b / "git").chmod(0o755)
    return b


def test_gate_clean_dir_finds_its_worktree_in_a_long_list(tmp_path):
    """The match comes first and git is still writing when grep -q exits; under pipefail the
    pipe then failed with git's 141 and gate_clean refused a registered worktree."""
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha, name=f"gate-{sha[:8]}-2")
    env = dict(ENV, SCENSIM_GATE_ROOT=str(root),
               PATH=f"{padded_git(tmp_path)}:{os.environ['PATH']}")
    p = subprocess.run(["bash", str(CLEAN), sha, f"dir:={d}"], cwd=r, capture_output=True,
                       text=True, env=env)
    assert "is not a worktree of this repository" not in p.stdout, p.stdout + p.stderr
    assert p.returncode == 0, p.stdout + p.stderr
    assert not d.exists()


def under_pipefail():
    """The shell scripts under scripts/ that set pipefail, and stack_up.bash, which carla_up.sh
    and isaac_up.sh source after setting it."""
    here = Path(__file__).resolve().parent
    out = [f for f in sorted(here.rglob("*.sh")) + sorted(here.rglob("*.bash"))
           if "pipefail" in f.read_text()]
    return out + [here / "stack_up.bash"]


def test_no_pipe_into_an_early_exit_reader_under_pipefail():
    """`cmd | grep -q`, `| grep -m`, `| head` stop reading early; under pipefail the writer's
    SIGPIPE becomes the pipe's status (issue 242). Search a captured string instead, or read to
    the end (`sed -n 1p`). A pipe whose status is thrown away with `|| true` is left alone."""
    import re
    early = re.compile(r"(?<!\|)\|(?!\|)\s*(grep\b[^|]*\s-[A-Za-z]*[qm]|head\b)")
    found = []
    for f in under_pipefail():
        for n, line in enumerate(f.read_text().splitlines(), 1):
            code = line.split(" #", 1)[0]
            if code.lstrip().startswith("#") or "|| true" in code or "<(" in code:
                continue
            if early.search(code):
                found.append(f"{f.name}:{n}: {code.strip()}")
    assert not found, "\n".join(found)


# --- gate_clean.sh: a gate stopped early, and an unlanded gate (issue 191's sixth follow-up) --

def bare_with(tmp_path, name, files, sub=None):
    """A bare origin `name`.git whose main holds `files` (and `sub`, an origin, at deps/inner)."""
    origin = tmp_path / f"{name}.git"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(origin)], check=True)
    w = tmp_path / f"{name}work"
    subprocess.run(["git", "clone", "-q", str(origin), str(w)], check=True, capture_output=True)
    git(w, "checkout", "-q", "-b", "main")
    for f in files:
        commit(w, f, f + "\n")
    if sub:
        git_f(w, "submodule", "add", "-q", str(sub), "deps/inner")
        git(w, "commit", "-qm", "inner")
    git(w, "push", "-q", "origin", "main")
    return origin, w


def repo_with_nested(tmp_path):
    """A superproject pinning `mid`, which pins its own submodule deps/inner (as acb does)."""
    inner, _ = bare_with(tmp_path, "inner", ["x.txt"])
    mid, _ = bare_with(tmp_path, "mid", [".envrc", "m.txt"], sub=inner)
    r, root = landed_repo(tmp_path)
    git_f(r, "submodule", "add", "-q", str(mid), "mid")
    git(r, "commit", "-qm", "mid")
    git(r, "push", "-q", "origin", "main")
    return r, root, git(r, "rev-parse", "HEAD")


def empty_index(sub, *gone):
    """A checkout stopped after its clone wrote HEAD: no index, and `gone` not on disk."""
    (Path(git(sub, "rev-parse", "--absolute-git-dir")) / "index").unlink()
    for f in gone:
        (sub / f).unlink()


def test_gate_clean_removes_a_nested_submodule_whose_checkout_was_cut_short(tmp_path):
    r, root, sha = repo_with_nested(tmp_path)
    d = sub_gate(r, root, sha)
    empty_index(d / "mid", ".envrc", "m.txt")
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    pin = git(r, "ls-tree", sha, "mid").split()[2]
    assert f"mid: an interrupted checkout at {pin[:8]}" in p.stdout
    assert not d.exists()


def test_gate_clean_keeps_a_nested_submodule_with_an_edit(tmp_path):
    r, root, sha = repo_with_nested(tmp_path)
    d = sub_gate(r, root, sha)
    (d / "mid" / "m.txt").write_text("edited\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "mid/m.txt: a tracked change ( M): kept" in p.stdout
    assert d.exists()


def test_gate_clean_removes_a_submodule_left_on_its_clones_branch(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    s = tmp_path / "subwork"
    commit(s, "three.txt", "3\n")                    # the origin moves on past the pin
    git(s, "push", "-q", "origin", "main")
    d = sub_gate(r, root, sha)
    git_f(d / "sub", "fetch", "-q", "origin")
    git(d / "sub", "checkout", "-q", "origin/main")   # where a clone stands before its pin
    p = clean(r, root, sha)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "sub: an interrupted checkout" in p.stdout and "on origin" in p.stdout
    assert not d.exists()


def test_gate_clean_still_keeps_a_submodule_at_a_local_commit(tmp_path):
    r, root, sha = repo_with_submodule(tmp_path)
    d = sub_gate(r, root, sha)
    commit(d / "sub", "three.txt", "3\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "not its pin" in p.stdout and d.exists()


def unlanded_gate(tmp_path, keep_branch):
    r, root = landed_repo(tmp_path)
    git(r, "checkout", "-q", "-b", "topic")
    sha = commit(r, "b.txt", "b\n")
    git(r, "checkout", "-q", "main")
    if not keep_branch:
        git(r, "branch", "-q", "-D", "topic")
    return r, root, sha, gate_tree(r, root, sha)


def test_gate_clean_unlanded_removes_a_gate_whose_sha_a_branch_keeps(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    p = clean(r, root, sha, "unlanded:=true")
    assert p.returncode == 0, p.stdout + p.stderr
    assert "refs/heads/topic" in p.stdout and not d.exists()
    assert git(r, "tag", "-l") == ""


def test_gate_clean_unlanded_keeps_a_gate_whose_sha_only_it_holds(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=False)
    p = clean(r, root, sha, "unlanded:=true")
    assert p.returncode == 1 and "no local branch or tag" in p.stdout and d.exists()


def test_gate_clean_without_unlanded_names_the_flag(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    p = clean(r, root, sha)
    assert p.returncode == 1 and "unlanded:=true" in p.stdout and d.exists()


def test_gate_clean_keeps_a_branch_head_submodule_with_an_untracked_file(tmp_path):
    # 133's condition (a): on its clone's branch, only deletions count as interrupted
    r, root, sha = repo_with_submodule(tmp_path)
    s = tmp_path / "subwork"
    commit(s, "three.txt", "3\n")
    git(s, "push", "-q", "origin", "main")
    d = sub_gate(r, root, sha)
    git_f(d / "sub", "fetch", "-q", "origin")
    git(d / "sub", "checkout", "-q", "origin/main")
    (d / "sub" / "one.txt").unlink()
    (d / "sub" / "mine.txt").write_text("someone's\n")
    p = clean(r, root, sha)
    assert p.returncode == 1 and "sub/mine.txt: untracked: kept" in p.stdout and d.exists()


def test_gate_clean_unlanded_does_not_count_a_gate_tag(tmp_path):
    # 133's condition (c): gate-clean's own gate/* tags never make an unlanded SHA safe
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=False)
    git(r, "tag", f"gate/gate-{sha[:8]}", sha)
    p = clean(r, root, sha, "unlanded:=true")
    assert p.returncode == 1 and "no local branch or tag" in p.stdout and d.exists()


# --- gate-clean's arguments by name, through the recipe (issue 191's seventh follow-up) -----

JUSTFILE = Path(__file__).resolve().parent.parent / "justfile"


def just_clean(r, root, sha, *args):
    """`just gate-clean` as a user types it, run against the test's repository."""
    return subprocess.run(["just", "--justfile", str(JUSTFILE), "--working-directory", str(r),
                           "gate-clean", sha, *args], cwd=r, capture_output=True, text=True,
                          env=dict(ENV, SCENSIM_GATE_ROOT=str(root)))


def test_recipe_unlanded_by_name_removes_the_gate(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    p = just_clean(r, root, sha, "unlanded:=true")
    assert p.returncode == 0, p.stdout + p.stderr
    assert "kept by refs/heads/topic" in p.stdout and not d.exists()


def test_recipe_notag_by_name_tags_nothing(tmp_path):
    r, root, sha, d = rebased_gate(tmp_path)
    p = just_clean(r, root, sha, "notag:=true")
    assert p.returncode == 1, p.stdout + p.stderr
    assert "notag:=true" in p.stdout and d.exists() and git(r, "tag", "-l") == ""


def refused(r, root, sha, d, arg, *want):
    p = clean(r, root, sha, arg)
    assert p.returncode == 2, p.stdout + p.stderr
    for w in want:
        assert w in p.stdout + p.stderr, p.stdout + p.stderr
    assert d.exists() and git(r, "tag", "-l") == ""


def test_a_bare_name_value_is_refused_naming_the_form(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    refused(r, root, sha, d, "unlanded=true", "unlanded:=true")


def test_an_old_flag_is_refused_naming_its_new_form(tmp_path):
    r, root, sha, d = rebased_gate(tmp_path)
    refused(r, root, sha, d, "--notag", "notag:=true")


def test_an_unknown_name_is_refused(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    refused(r, root, sha, d, "foo:=1", "unknown argument 'foo:=1'", "unlanded:=")


def test_a_bad_value_is_refused(tmp_path):
    r, root, sha, d = rebased_gate(tmp_path)
    refused(r, root, sha, d, "notag:=yes", "notag:=true or notag:=false")


def test_an_empty_dir_is_refused(tmp_path):
    r, root, sha, d = unlanded_gate(tmp_path, keep_branch=True)
    refused(r, root, sha, d, "dir:=", "dir:= needs a path")


def test_the_sampler_suite_runs_without_the_user_site():
    """`just test`, which the gate runs: the sampler's claim tests import the system's scipy,
    which a numpy 2 in ~/.local breaks at import ("numpy.dtype size changed"; T6's claimtest,
    host 243's gate of 2026-12-02), so the suite runs with PYTHONNOUSERSITE=1, as the batch's
    and the agent's do; test_record runs again with the user site, where a
    jsonschema >= 4 checks the record's schema (the system's 3.2 skips that)."""
    import re
    text = (GATE.parent.parent / "justfile").read_text()
    lines = [ln.strip() for ln in text.splitlines()]
    suite = [ln for ln in lines if re.search(r"pytest .*src/scensim_sampler/test$", ln)]
    assert suite and all(ln.startswith("PYTHONNOUSERSITE=1 ") for ln in suite), suite
    again = [ln for ln in lines if ln.endswith("src/scensim_sampler/test/test_record.py")]
    assert again and not any("PYTHONNOUSERSITE" in ln for ln in again), again


# --- #88: the host's BLAS multiplies right, or the gate fails before it builds ---------------

def test_a_wrong_blas_fails_the_gate_before_any_step(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, blas="echo 'OpenBLAS core: Cooperlake in /stub'; "
                                         "echo 'result: WRONG'; exit 1")
    assert p.returncode == 1
    last = (d / "gate.txt").read_text()
    assert last.startswith("gate FAILED ") and " at blas: " in last, last
    assert "Cooperlake" in last and "result: WRONG" in last, last
    assert "stub env:" not in (d / "gate.log").read_text()     # no step ran


def test_the_blas_check_runs_in_the_clean_environment_with_the_hosts_coretype(tmp_path):
    """OPENBLAS_CORETYPE is a host setting (a host whose kernel is wrong pins one): carried."""
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"OPENBLAS_CORETYPE": "Haswell"},
                blas="echo \"OpenBLAS core: ${OPENBLAS_CORETYPE:-unset} in /stub\"; "
                     "echo \"path $PATH\"; echo 'result: ok'")
    assert p.returncode == 0, p.stderr
    line = p.stdout.strip().splitlines()[-1]
    assert "; blas ok (Haswell); " in line and "OPENBLAS_CORETYPE" in line, line
    log = (d / "gate.log").read_text()
    assert "path " + os.path.expanduser("~") + "/.cargo/bin:" in log     # env -i's PATH


def test_a_host_without_openblas_passes_the_blas_step_and_says_so(tmp_path):
    """118's system numpy runs the reference BLAS: no OpenBLAS core to name, and that is fine."""
    r, stub = repo(tmp_path)
    p, _ = gate(r, stub, tmp_path, blas="echo 'BLAS: not OpenBLAS (libblas.so.3)'; "
                                         "echo 'result: ok'")
    assert p.returncode == 0, p.stderr
    assert "; blas ok (not OpenBLAS); " in p.stdout.strip().splitlines()[-1]


# --- issue #154: the live own-world tests need pyzmq, and a gate never skips them ------------

def test_a_gate_without_scensim_test_pydeps_is_refused_naming_it_and_the_pip_command(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"SCENSIM_TEST_PYDEPS": None})
    assert p.returncode == 2, p.stderr
    assert "at pydeps:" in p.stderr and "SCENSIM_TEST_PYDEPS" in p.stderr, p.stderr
    assert "just setup-test-deps" in p.stderr, p.stderr
    assert not d.exists()


def test_a_scensim_test_pydeps_that_is_missing_or_lacks_pyzmq_is_refused(tmp_path):
    r, stub = repo(tmp_path)
    for i, bad in enumerate((str(tmp_path / "nowhere"), pydeps(tmp_path, with_zmq=False))):
        p, d = gate(r, stub, tmp_path, dirname=f"g{i}", host={"SCENSIM_TEST_PYDEPS": bad})
        assert p.returncode == 2, (bad, p.stderr)
        assert "at pydeps:" in p.stderr and bad in p.stderr, p.stderr
        assert "just setup-test-deps" in p.stderr, p.stderr
        assert not d.exists()


def test_the_gate_carries_scensim_test_pydeps_and_requires_the_live_tests(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path)
    assert p.returncode == 0, p.stderr
    log = (d / "gate.log").read_text()
    assert f"stub live: SCENSIM_TEST_PYDEPS={pydeps(tmp_path)} SCENSIM_TEST_REQUIRE_LIVE=1" \
        in log, log
    assert "SCENSIM_TEST_PYDEPS" in p.stdout.strip().splitlines()[-1]


# --- #205: free space before a gate, the tree's size after it, the host's trees listed ---

def test_a_gate_root_disk_without_room_is_refused_before_anything_is_made(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"GATE_DF": df_stub(tmp_path, root_gb=40)})
    assert p.returncode == 2, p.stdout + p.stderr
    assert " at preflight: " in p.stderr and "40 GB free" in p.stderr
    assert "60" in p.stderr and "gate-clean list" in p.stderr
    assert not d.exists()


def test_a_tmp_disk_without_room_is_refused(tmp_path):
    r, stub = repo(tmp_path)
    tmp = tmp_path / "tmp"
    tmp.mkdir()
    p, d = gate(r, stub, tmp_path, host={"TMPDIR": str(tmp),
                                         "GATE_DF": df_stub(tmp_path, tmp_gb=3)})
    assert p.returncode == 2 and " at preflight: " in p.stderr, p.stderr
    assert str(tmp) in p.stderr and "3 GB free" in p.stderr and not d.exists()


def test_the_thresholds_are_host_settings(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, host={"GATE_DF": df_stub(tmp_path, root_gb=40),
                                         "GATE_MIN_FREE_GB": "30"})
    assert p.returncode == 0, p.stderr


def test_a_gate_with_room_logs_its_preflight_and_names_its_size(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path)
    assert p.returncode == 0, p.stderr
    log = (d / "gate.log").read_text()
    assert "preflight: " in log and "500 GB free" in log
    lines = (d / "gate.txt").read_text().splitlines()
    assert lines[0].startswith("gate ok ")
    assert len(lines) == 2 and lines[1].startswith("size ") and lines[1].endswith(" GB")


def test_a_failed_gate_names_its_size_too(tmp_path):
    r, stub = repo(tmp_path)
    p, d = gate(r, stub, tmp_path, STUB_FAIL="build")
    lines = (d / "gate.txt").read_text().splitlines()
    assert lines[0].startswith("gate FAILED ") and lines[1].startswith("size ")


def listed(r, root):
    p = subprocess.run(["bash", str(CLEAN), "list"], cwd=r, capture_output=True, text=True,
                       env=dict(ENV, SCENSIM_GATE_ROOT=str(root)))
    rows = {ln.split()[0]: ln for ln in p.stdout.splitlines() if ln.startswith("gate-")}
    return p, rows


def test_gate_clean_list_names_each_trees_result_age_size_and_whether_it_can_go(tmp_path):
    r, root = landed_repo(tmp_path)
    landed = commit(r, "b.txt", "b\n")
    git(r, "push", "-q", "origin", "main")
    git(r, "checkout", "-q", "-b", "topic")
    failed = commit(r, "c.txt", "c\n")
    pending = commit(r, "d.txt", "d\n")
    git(r, "checkout", "-q", "main")
    git(r, "checkout", "-q", "-b", "other")
    unknown = commit(r, "e.txt", "e\n")
    git(r, "checkout", "-q", "main")
    for sha, txt in ((landed, f"gate ok {landed} tree x"), (failed, f"gate FAILED {failed} at test: x"),
                     (pending, f"gate ok {pending} tree y"), (unknown, None)):
        d = gate_tree(r, root, sha)
        if txt:
            (d / "gate.txt").write_text(txt + "\nsize 1 GB\n")
    p, rows = listed(r, root)
    assert p.returncode == 0, p.stdout + p.stderr
    assert set(rows) == {f"gate-{s[:8]}" for s in (landed, failed, pending, unknown)}
    assert " ok " in rows[f"gate-{landed[:8]}"] and "removable" in rows[f"gate-{landed[:8]}"]
    assert " FAILED " in rows[f"gate-{failed[:8]}"] and "removable" in rows[f"gate-{failed[:8]}"]
    assert " ok " in rows[f"gate-{pending[:8]}"] and "kept" in rows[f"gate-{pending[:8]}"]
    assert " none " in rows[f"gate-{unknown[:8]}"] and "removable" in rows[f"gate-{unknown[:8]}"]
    for row in rows.values():
        assert re_age_size(row), row
    assert all((root / name).exists() for name in rows)       # a list removes nothing


def re_age_size(row):
    import re
    return re.search(r" \d+d +\S+ ", row) is not None


def test_gate_clean_list_on_an_empty_root_says_so(tmp_path):
    r, root = landed_repo(tmp_path)
    p, rows = listed(r, root)
    assert p.returncode == 0 and rows == {} and "no gate trees" in p.stdout
