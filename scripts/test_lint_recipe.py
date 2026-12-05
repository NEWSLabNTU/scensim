"""CI's lint and the gate's are one recipe, `just lint` (#144).

A commit was gate ok and then failed CI's `pr (checks)` on an unused import (PR #143): the
checks job ran two ruff commands that neither the justfile nor scripts/gate.sh ran. Now the
checks job and the gate both run `just lint`, and the lint commands live only there:

    python3 -m pytest scripts/test_lint_recipe.py
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
CI = ROOT / ".github" / "workflows" / "ci.yml"

# What the checks job ran before #144, less `--output-format github` (RUFF_OUTPUT_FORMAT now)
BEFORE = [
    "ruff check --isolated --select E9,F63,F7,F82 .",
    "subs=$(git config -f .gitmodules --get-regexp '^submodule\\..*\\.path$' "
    "| awk '{print $2}' | paste -sd, -)",
    'test -n "$subs"',
    'ruff check --isolated --select F --extend-exclude "$subs" .',
]


def recipe(name):
    """The body of a justfile recipe, its lines dedented."""
    lines = (ROOT / "justfile").read_text().splitlines()
    start = next(i for i, l in enumerate(lines) if re.match(rf"^{name}( [^:]*)?:", l))
    body = []
    for line in lines[start + 1:]:
        if line and not line[0].isspace():
            break
        body.append(line.strip())
    return [l for l in body if l]


def checks_steps():
    jobs = yaml.safe_load(CI.read_text())["jobs"]
    pr = next(j for j in jobs.values() if "checks" in j.get("strategy", {}).get("matrix", {})
              .get("part", []))
    return [s for s in pr["steps"] if "checks" in str(s.get("if", ""))]


def test_the_lint_recipe_holds_every_command_the_checks_job_ran():
    body = recipe("lint")
    for command in BEFORE:
        assert command in body, f"`just lint` lacks: {command}"


def test_the_checks_job_runs_just_lint_and_no_ruff_of_its_own():
    runs = "\n".join(s.get("run", "") for s in checks_steps())
    assert re.search(r"^\s*just lint\s*$", runs, re.M), "the checks job does not run `just lint`"
    lint = next(s for s in checks_steps() if "just lint" in s.get("run", ""))
    assert lint.get("env", {}).get("RUFF_OUTPUT_FORMAT") == "github"
    # no lint command outside the recipe, in any job: one place, or they drift apart
    assert not re.search(r"\bruff check\b", CI.read_text()), "ci.yml runs ruff itself"


def test_the_gate_runs_just_lint():
    gate = (ROOT / "scripts" / "gate.sh").read_text()
    steps = re.search(r"^STEPS=\$\{GATE_STEPS:-([^}]*)\}", gate, re.M)
    assert steps and "lint" in steps[1].split(), "gate.sh's default steps leave out lint"
    assert not re.search(r"\bruff check\b", gate), "gate.sh runs ruff itself"


@pytest.mark.skipif(not (shutil.which("just") and shutil.which("ruff")), reason="needs just and ruff")
def test_just_lint_fails_on_an_unused_import_outside_the_submodules(tmp_path):
    (tmp_path / ".gitmodules").write_text('[submodule "sub"]\n\tpath = sub\n\turl = x\n')
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "theirs.py").write_text("import re\n")  # linted in its own repository
    (tmp_path / "ours.py").write_text("import os\n")

    def lint():
        return subprocess.run(["just", "--justfile", str(ROOT / "justfile"), "--working-directory",
                               str(tmp_path), "lint"], capture_output=True, text=True,
                              env={"PATH": "/usr/local/bin:/usr/bin:/bin:" + str(Path(shutil.which("ruff")).parent)
                                   + ":" + str(Path(shutil.which("just")).parent),
                                   "HOME": str(tmp_path)})

    bad = lint()
    assert bad.returncode != 0
    assert "ours.py" in bad.stdout + bad.stderr
    assert "theirs.py" not in bad.stdout + bad.stderr
    (tmp_path / "ours.py").write_text("import os\n\nprint(os.sep)\n")
    good = lint()
    assert good.returncode == 0, good.stdout + good.stderr
