"""#119's rule, across the workspace: a CI whose `pull_request` fires on `edited` or
`ready_for_review` starts two runs of one head, so it must not cancel a pull_request run in
progress (a cancelled run's red `CI` blocks the merge until rerun). The components' CI fires on
neither, so it may cancel; check_pins reads each pinned component's ci.yml, and this
repository's, and fails a CI that would break the rule."""
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import check_pins  # noqa: E402

CANCELS = "${{ github.event_name == 'pull_request' }}"
QUEUES = "${{ github.event_name == 'push' }}"


def ci(types, cancel):
    on = "  pull_request:\n" + (f"    types: [{', '.join(types)}]\n" if types else "")
    return (f"name: CI\non:\n{on}  merge_group:\nconcurrency:\n  group: ci\n"
            f"  cancel-in-progress: {cancel}\njobs: {{}}\n")


def test_the_rule():
    assert check_pins.ci_cancel_problem(ci([], CANCELS)) is None
    assert check_pins.ci_cancel_problem(ci(["opened", "synchronize"], CANCELS)) is None
    assert check_pins.ci_cancel_problem(ci(["edited", "ready_for_review"], QUEUES)) is None
    assert check_pins.ci_cancel_problem(ci(["opened", "edited"], CANCELS))
    assert check_pins.ci_cancel_problem(ci(["ready_for_review"], "true"))
    assert check_pins.ci_cancel_problem(ci(["edited"], "false")) is None


def git(cwd, *a):
    r = subprocess.run(["git", "-c", "protocol.file.allow=always", *a], cwd=cwd,
                       capture_output=True, text=True)
    assert r.returncode == 0, f"git {a}: {r.stderr}"


def repo(path, ci_text):
    path.mkdir(parents=True)
    git(path, "init", "-q", "-b", "main")
    git(path, "config", "user.email", "t@example.invalid")
    git(path, "config", "user.name", "t")
    (path / ".github" / "workflows").mkdir(parents=True)
    (path / ".github" / "workflows" / "ci.yml").write_text(ci_text)
    git(path, "add", "-A")
    git(path, "commit", "-q", "-m", "c")
    return path


def world(tmp_path, comp_ci):
    comp = repo(tmp_path / "comp", comp_ci)
    sup = repo(tmp_path / "super", ci(["opened", "edited"], QUEUES))
    git(sup, "submodule", "add", "-q", str(comp), "src/comp")
    git(sup, "commit", "-q", "-m", "s")
    return sup


def test_a_pinned_component_that_breaks_it_fails_by_name(tmp_path):
    _, bad = check_pins.check("HEAD", world(tmp_path, ci(["edited"], CANCELS)))
    assert len(bad) == 1 and "src/comp/.github/workflows/ci.yml" in bad[0] and "#119" in bad[0]


def test_components_as_they_are_pass(tmp_path):
    _, bad = check_pins.check("HEAD", world(tmp_path, ci([], CANCELS)))
    assert bad == []


def test_this_repository_s_own_ci_is_checked(tmp_path):
    sup = world(tmp_path, ci([], CANCELS))
    (sup / ".github" / "workflows" / "ci.yml").write_text(ci(["edited"], CANCELS))
    git(sup, "commit", "-q", "-am", "bad")
    _, bad = check_pins.check("HEAD", sup)
    assert len(bad) == 1 and bad[0].startswith(".github/workflows/ci.yml"), bad
