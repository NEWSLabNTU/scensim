"""#108: each component's scripts/blas_check.py is a byte-identical copy of scensim's (#88), so
the copies cannot drift: check_pins compares each pinned component's copy, at its pinned commit,
with this repository's at the same revision. A component without one yet passes (the copies
land repository by repository)."""
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import check_pins  # noqa: E402

GOOD = "print('the check')\n"


def git(cwd, *a):
    r = subprocess.run(["git", "-c", "protocol.file.allow=always", *a], cwd=cwd,
                       capture_output=True, text=True)
    assert r.returncode == 0, f"git {a}: {r.stderr}"
    return r.stdout.strip()


def repo(path):
    path.mkdir(parents=True)
    git(path, "init", "-q", "-b", "main")
    git(path, "config", "user.email", "t@example.invalid")
    git(path, "config", "user.name", "t")
    return path


def world(tmp_path, copy):
    """A superproject with scripts/blas_check.py pinning one component under src/, whose
    scripts/blas_check.py is `copy` (None: it has none)."""
    comp = repo(tmp_path / "comp")
    (comp / "README").write_text("c\n")
    if copy is not None:
        (comp / "scripts").mkdir()
        (comp / "scripts" / "blas_check.py").write_text(copy)
    git(comp, "add", "-A")
    git(comp, "commit", "-q", "-m", "c")
    sup = repo(tmp_path / "super")
    (sup / "scripts").mkdir()
    (sup / "scripts" / "blas_check.py").write_text(GOOD)
    git(sup, "submodule", "add", "-q", str(comp), "src/comp")
    git(sup, "add", "-A")
    git(sup, "commit", "-q", "-m", "s")
    return sup


def test_a_matching_copy_passes(tmp_path):
    _, bad = check_pins.check("HEAD", world(tmp_path, GOOD))
    assert bad == []


def test_a_component_without_a_copy_passes(tmp_path):
    _, bad = check_pins.check("HEAD", world(tmp_path, None))
    assert bad == []


def test_a_drifted_copy_fails_by_name(tmp_path):
    _, bad = check_pins.check("HEAD", world(tmp_path, GOOD + "# drifted\n"))
    assert len(bad) == 1
    assert "src/comp/scripts/blas_check.py" in bad[0] and "#108" in bad[0]
