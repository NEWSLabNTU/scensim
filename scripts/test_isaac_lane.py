"""Issue 186: scripts/isaac_lane.sh says loudly when the Isaac-Python lane does not run, and the
lane's suites import no pytest at the top level (Isaac's venv has none; issue 090's convention)."""
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LANE = ROOT / "scripts" / "isaac_lane.sh"
SUITES = ["src/scensim_isaac_world/test", "src/scensim_sampler/test", "src/scensim_batch/test"]
# What the lane puts first on isaac_env.sh's PYTHONPATH (issue 295): scensim's own packages the
# batch and sampler suites import, which isaac_env.sh (scensim_isaac_world's, unaware of this
# repository; roadmap 051) does not carry
LANE_PATH = [ROOT / "src" / "scensim", ROOT / "src" / "scensim_sampler"]


def run(tmp_path, isaac_root):
    env = {"HOME": os.environ.get("HOME", "/tmp"), "USER": os.environ.get("USER", "u"),
           "PATH": "/usr/bin:/bin"}
    if isaac_root is not None:
        env["ISAAC_ROOT"] = str(isaac_root)
    status = tmp_path / "status"
    p = subprocess.run(["bash", str(LANE), str(status)], cwd=ROOT, env=env,
                       capture_output=True, text=True, timeout=120)
    return p, status.read_text().strip()


def test_unset_isaac_root_is_not_run_loudly(tmp_path):
    p, status = run(tmp_path, None)
    assert p.returncode == 0
    assert status.startswith("NOT RUN: the Isaac-Python lane") and status.endswith("ISAAC_ROOT unset")
    assert "NOT RUN: the Isaac-Python lane" in p.stderr and "####" in p.stderr
    assert "issue 186" in p.stderr


def test_isaac_root_without_a_venv_names_the_path(tmp_path):
    p, status = run(tmp_path, tmp_path / "nowhere")
    assert p.returncode == 0
    assert status.endswith(f"ISAAC_ROOT={tmp_path / 'nowhere'}, no venv/bin/activate")
    assert str(tmp_path / "nowhere") in p.stderr


def test_an_install_that_does_not_work_fails_the_lane_not_skips_it(tmp_path):
    """A venv/bin/activate is there, so the lane runs; isaac_env.sh refuses the stub (no Isaac
    Sim in it), and the lane fails with FAILED in its status, not NOT RUN."""
    act = tmp_path / "isaac" / "venv" / "bin" / "activate"
    act.parent.mkdir(parents=True)
    act.write_text("")
    p, status = run(tmp_path, tmp_path / "isaac")
    assert p.returncode != 0
    assert status.startswith("FAILED: the Isaac-Python lane")
    assert "not an Isaac Sim install" in p.stdout + p.stderr


def test_the_lanes_suites_import_no_pytest_at_the_top_level():
    """Except behind a SkipTest guard (test_installed's `try: import pytest / except ImportError:
    raise unittest.SkipTest(...)`)."""
    bad = []
    for d in SUITES:
        for f in sorted((ROOT / d).glob("*.py")):
            text = f.read_text()
            for m in re.finditer(r"^(import pytest|from pytest import)", text, re.M):
                after = text[m.end():m.end() + 400]
                guarded = re.search(r"except ImportError:[^\n]*\n\s+raise unittest\.SkipTest", after)
                if not guarded:
                    bad.append(str(f.relative_to(ROOT)))
    assert bad == []


def _unguarded_pytest(text):
    """The file imports pytest at the top level outside a SkipTest guard."""
    for m in re.finditer(r"^(import pytest|from pytest import)", text, re.M):
        after = text[m.end():m.end() + 400]
        if not re.search(r"except ImportError:[^\n]*\n\s+raise unittest\.SkipTest", after):
            return True
    return False


def _sys_path_dirs(path):
    """The directories `path` puts on sys.path at its top level, and its own (unittest
    discover's start directory): its `sys.path.insert(0, X)` evaluated over the module-level
    names it assigns from `Path(__file__)` and `os.path` (HERE, SRC, SHELL, ...). An expression
    that does not evaluate so is left out."""
    import ast
    tree = ast.parse(path.read_text(), str(path))
    ns = {"Path": Path, "os": os, "__file__": str(path), "str": str}
    dirs = [path.parent]
    for node in tree.body:
        try:
            if isinstance(node, ast.Assign) and all(isinstance(t, ast.Name) for t in node.targets):
                v = eval(compile(ast.Expression(node.value), str(path), "eval"), ns)   # noqa: S307
                for t in node.targets:
                    ns[t.id] = v
            elif (isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
                  and ast.unparse(node.value.func) == "sys.path.insert"
                  and len(node.value.args) == 2):
                v = eval(compile(ast.Expression(node.value.args[1]), str(path), "eval"), ns)  # noqa: S307
                dirs.append(Path(os.path.normpath(str(v))))
        except Exception:   # noqa: BLE001 (not a path expression this rule can read)
            continue
    return dirs


def _test_module_imports(path, test_dirs=None):
    """The repository's modules `path` imports at any level, as files: each imported name's
    `<dir>/<name>.py` in the first of `path`'s sys.path directories that holds one (what a lane
    test reaches by putting a directory on sys.path)."""
    import ast
    names = set()
    for node in ast.walk(ast.parse(path.read_text(), str(path))):
        if isinstance(node, ast.Import):
            names.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names.add(node.module.split(".")[0])
    dirs = _sys_path_dirs(path) + LANE_PATH
    out = []
    for n in sorted(names):
        for d in dirs:
            f = d / f"{n}.py"
            if f.is_file() and f != path and ROOT in f.resolve().parents:
                out.append(f.resolve())
                break
    return out


def test_no_test_module_a_lane_test_imports_imports_pytest():
    """Issue 258: the rule above read only the lane's own files, and test_agreement_outcome
    reached pytest through scensim's test_truth (241's Isaac venv has no pytest; 139's and
    118's do, so only 241's gates saw it). Every repository module a lane test imports through
    its sys.path, transitively, is held to the same rule."""
    bad = []
    for d in SUITES:
        for start in sorted((ROOT / d).glob("*.py")):
            seen, todo = {start}, [(start, [start])]
            while todo:
                f, chain = todo.pop()
                for g in _test_module_imports(f):
                    if g in seen:
                        continue
                    seen.add(g)
                    if _unguarded_pytest(g.read_text()):
                        bad.append(" -> ".join(str(x.relative_to(ROOT)) for x in chain + [g]))
                    todo.append((g, chain + [g]))
    assert bad == []


def stub_install(root, record):
    """An install isaac_env.sh accepts (a venv/bin/activate, Isaac Sim's package directory)
    whose activate puts a fake python3 first: it records OMP_NUM_THREADS and MKL_NUM_THREADS to
    `record` and passes every suite with one test."""
    (root / "venv" / "lib" / "python3.12" / "site-packages" / "isaacsim").mkdir(parents=True)
    bin_ = root / "stubbin"
    bin_.mkdir()
    py = bin_ / "python3"
    py.write_text("#!/bin/bash\n"
                  f'echo "${{OMP_NUM_THREADS-unset}} ${{MKL_NUM_THREADS-unset}}" >> "{record}"\n'
                  f'echo "$PYTHONPATH" >> "{record}.pythonpath"\n'
                  'case "$*" in *unittest*) printf "Ran 1 test in 0.001s\\n\\nOK\\n" >&2 ;; esac\n')
    py.chmod(0o755)
    (root / "venv" / "bin").mkdir(parents=True)
    (root / "venv" / "bin" / "activate").write_text(f'export PATH="{bin_}:$PATH"\n')


def test_the_lane_passes_the_thread_cap_through_its_clean_environment(tmp_path):
    """Issue 188: `just test` caps OMP_NUM_THREADS and MKL_NUM_THREADS; the lane's env -i must
    keep them, or Isaac's Python runs one thread per core again."""
    record = tmp_path / "threads"
    stub_install(tmp_path / "isaac", record)
    env = {"HOME": os.environ.get("HOME", "/tmp"), "USER": os.environ.get("USER", "u"),
           "PATH": "/usr/bin:/bin", "ISAAC_ROOT": str(tmp_path / "isaac"),
           "OMP_NUM_THREADS": "3", "MKL_NUM_THREADS": "2"}
    status = tmp_path / "status"
    p = subprocess.run(["bash", str(LANE), str(status)], cwd=ROOT, env=env,
                       capture_output=True, text=True, timeout=120)
    assert p.returncode == 0, p.stdout + p.stderr
    assert status.read_text().startswith("Isaac-Python lane: ran (3 tests in 3 suites, OK)")
    lines = record.read_text().split("\n")
    assert [x for x in lines if x] == ["3 2"] * 4    # the numpy line and the three suites


def test_the_lane_puts_scensims_packages_before_isaac_envs_path_in_every_suite(tmp_path):
    """Issue 295: src/scensim and src/scensim_sampler came only from test modules' sys.path
    inserts, which leak across one discover process, so the batch suite passed or failed by
    discovery order. The lane now prepends them to isaac_env.sh's PYTHONPATH for every suite,
    and never replaces that path (the sampler suite's PYTHONPATH=src/scensim_sampler did,
    dropping aib and the world server shell)."""
    record = tmp_path / "threads"
    stub_install(tmp_path / "isaac", record)
    env = {"HOME": os.environ.get("HOME", "/tmp"), "USER": os.environ.get("USER", "u"),
           "PATH": "/usr/bin:/bin", "ISAAC_ROOT": str(tmp_path / "isaac")}
    status = tmp_path / "status"
    p = subprocess.run(["bash", str(LANE), str(status)], cwd=ROOT, env=env,
                       capture_output=True, text=True, timeout=120)
    assert p.returncode == 0, p.stdout + p.stderr
    paths = [x for x in Path(f"{record}.pythonpath").read_text().split("\n") if x]
    assert len(paths) == 4, paths        # the numpy line and the three suites
    head = ":".join(str(d) for d in LANE_PATH) + ":"
    aib = str(ROOT / "src" / "scensim_isaac_world" / "deps" / "autoware_isaac_bridge" / "src" / "aib")
    for pp in paths:
        assert pp.startswith(head), pp
        assert aib in pp.split(":"), pp


def test_no_batch_or_sampler_test_inserts_a_package_the_lane_provides():
    """Issue 295: with the lane carrying them, a batch or sampler test module that put
    src/scensim or src/scensim_sampler on sys.path itself would bring the order dependence
    back. Sibling (HERE) and other packages' inserts stay: single-file runs use them."""
    bad = []
    for d in ("src/scensim_sampler/test", "src/scensim_batch/test"):
        for f in sorted((ROOT / d).glob("*.py")):
            for x in _sys_path_dirs(f)[1:]:
                if x in LANE_PATH:
                    bad.append(f"{f.relative_to(ROOT)}: {x.relative_to(ROOT)}")
    assert bad == []


def test_the_gpu_tests_isaac_suite_carries_the_same_path():
    """Issue 295: gpu_test.sh's isaac suite (test_device.py, which imports test_core) runs in the
    same clean Isaac environment, so it prepends the same packages, with the lane's own line."""
    line = ('export PYTHONPATH="$PWD/src/scensim:$PWD/src/scensim_sampler'
            '${PYTHONPATH:+:$PYTHONPATH}"')
    assert line in LANE.read_text()
    assert line in (ROOT / "scripts" / "gpu_test.sh").read_text()


def test_test_device_finds_sim_vehicle_ecu_on_its_own():
    """Issue 283: gpu_test.sh's isaac suite discovers test_device.py alone (-p test_device.py),
    so no other module has put src/sim_vehicle_ecu on sys.path; test_device imported it before
    its own test_core import did, and every test skipped (ModuleNotFoundError), which
    gpu_test.sh then failed. Imported alone, in an isolated interpreter (-I: no PYTHONPATH, no
    user site), test_device's imports of sim_vehicle_ecu must succeed: its skip reason never
    names the module, and with torch importable its CPU tests run (HAVE_ECU)."""
    code = ("import sys, importlib.util\n"
            f"sys.path.insert(0, {str(ROOT / 'src' / 'scensim_batch' / 'test')!r})\n"
            "import test_device\n"
            "print(repr(test_device.WHY))\n"
            "print(test_device.HAVE_ECU, importlib.util.find_spec('torch') is not None)\n")
    p = subprocess.run(["python3", "-I", "-c", code], cwd="/", capture_output=True, text=True,
                       timeout=300)
    assert p.returncode == 0, p.stdout + p.stderr
    why, have = p.stdout.strip().splitlines()[-2:]
    assert "sim_vehicle_ecu" not in why, why
    have_ecu, have_torch = have.split()
    assert have_ecu == have_torch, p.stdout
