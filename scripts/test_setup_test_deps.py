"""`just setup-test-deps` (scripts/setup_test_deps.sh, #154): pyzmq, pinned, into
SCENSIM_TEST_PYDEPS by pip --target, and nothing system-wide or in ~/.local. A stub pip
(SETUP_TEST_DEPS_PIP) stands in for the network."""
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "setup_test_deps.sh"


def run(tmp_path, pydeps):
    log = tmp_path / "pip.args"
    stub = tmp_path / "pip"
    stub.write_text(f"#!/bin/bash\nprintf '%s\\n' \"$@\" > {log}\n"
                    "mkdir -p \"$3/zmq\" && : > \"$3/zmq/__init__.py\"\n")
    stub.chmod(0o755)
    env = {k: v for k, v in os.environ.items() if k != "SCENSIM_TEST_PYDEPS"}
    env["SETUP_TEST_DEPS_PIP"] = str(stub)
    if pydeps is not None:
        env["SCENSIM_TEST_PYDEPS"] = pydeps
    p = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True)
    return p, (log.read_text().split("\n")[:-1] if log.exists() else None)


def test_without_scensim_test_pydeps_it_refuses_naming_it(tmp_path):
    p, args = run(tmp_path, None)
    assert p.returncode == 2, p.stderr
    assert "SCENSIM_TEST_PYDEPS" in p.stderr and args is None


def test_it_installs_the_pinned_pyzmq_with_pip_target_only(tmp_path):
    d = tmp_path / "pydeps"
    p, args = run(tmp_path, str(d))
    assert p.returncode == 0, p.stderr
    assert args[:3] == ["install", "--target", str(d)], args
    assert "pyzmq==27.3.0" in args
    assert not any(a in ("--user", "--break-system-packages", "--prefix") for a in args), args
    assert "pyzmq 27.3.0" in p.stdout and str(d) in p.stdout


def test_the_recipe_runs_the_script_and_the_gate_names_the_recipe():
    just = (ROOT / "justfile").read_text()
    assert "\nsetup-test-deps:\n" in just and "scripts/setup_test_deps.sh" in just
    assert "just setup-test-deps" in (ROOT / "scripts" / "gate.sh").read_text()
