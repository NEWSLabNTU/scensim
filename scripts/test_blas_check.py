"""scripts/blas_check.py (#88): the host's BLAS multiplies right, or the check exits 1.

OpenBLAS 0.3.20 (Ubuntu 22.04's) runs its Cooperlake kernel on some recent Intel CPUs, and
float64 matmul there is wrong; a hosted runner's Xeon 6973P-C was one. The check compares
numpy's (and torch's) products with np.einsum(optimize=False), which calls no BLAS."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import blas_check  # noqa: E402


def test_this_hosts_blas_multiplies_right(capsys):
    assert blas_check.main() == 0
    out = capsys.readouterr().out
    assert "numpy float64 matmul: ok" in out and "result: ok" in out
    assert "OpenBLAS core: " in out or "BLAS: not OpenBLAS (" in out     # 118: reference BLAS


def test_a_wrong_float64_product_fails_the_check(monkeypatch, capsys):
    real = np.matmul

    def wrong(a, b):          # as the Cooperlake kernel did: right shape, wrong numbers
        out = real(a, b)
        return out + 3.444 if out.dtype == np.float64 else out

    monkeypatch.setattr(blas_check.np, "matmul", wrong)
    assert blas_check.main() == 1
    out = capsys.readouterr().out
    assert "numpy float64 matmul: WRONG" in out and "numpy float32 matmul: ok" in out
    assert "result: WRONG" in out


def test_a_small_float32_rounding_is_not_wrong():
    rng = np.random.default_rng(0)
    assert blas_check.check("float32", lambda a, b: np.matmul(a, b), np.float32, rng)


def test_the_core_names_of_every_openblas_spelling_are_tried():
    """Ubuntu's OpenBLAS, the 64-bit-integer wheels' and scipy-openblas's prefixed names."""
    names = {f"{p}openblas_get_corename{s}" for p in blas_check.PREFIXES
             for s in blas_check.SUFFIXES}
    assert {"openblas_get_corename", "openblas_get_corename64_",
            "scipy_openblas_get_corename64_"} <= names


def test_ci_pins_the_kernel_and_checks_it_on_every_test_runner():
    """ci.yml: OPENBLAS_CORETYPE=Haswell for every job, and the check runs on each runner
    that runs tests, before them."""
    import yaml
    ci = yaml.safe_load((ROOT / ".github" / "workflows" / "ci.yml").read_text())
    assert ci["env"]["OPENBLAS_CORETYPE"] == "Haswell"
    for job in ("pr", "queue-pure", "queue-test"):
        steps = ci["jobs"][job]["steps"]
        names = [s.get("name", s.get("uses", "")) for s in steps]
        assert "BLAS check (#88)" in names, (job, names)
        i = names.index("BLAS check (#88)")
        assert "python3 -I scripts/blas_check.py" in steps[i]["run"], job
        later = " ".join(s.get("run", "") for s in steps[i + 1:])
        before = " ".join(s.get("run", "") for s in steps[:i])
        assert "pytest" in later or "just test" in later or "ci_unittest" in later, job
        assert "pytest" not in before and "ci_unittest" not in before, job


def test_a_blas_that_is_not_openblas_is_named_so(monkeypatch, capsys):
    """The reference BLAS (118's system numpy) has no core: no "OpenBLAS core" line, a BLAS one."""
    monkeypatch.setattr(blas_check, "openblas_cores", lambda paths: [])
    assert blas_check.main() == 0
    out = capsys.readouterr().out
    assert "OpenBLAS core:" not in out and "BLAS: not OpenBLAS (" in out
