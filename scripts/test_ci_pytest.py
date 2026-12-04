"""scripts/ci_pytest.py: a pytest suite less the tests .github/quarantine.txt names, as
scripts/ci_unittest.py does for a unittest one (#88: python-b's suites are pytest's).

The quarantine file names tests by pytest node id, `<dir>/<file>.py::<Class>::<method>` or
`<dir>/<file>.py::<function>`, one a line; a run over a directory reads only the lines under it.
"""
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

SUITE = textwrap.dedent("""\
    import unittest


    class Flaky(unittest.TestCase):
        def test_flips(self):
            raise AssertionError("the quarantined one")

        def test_holds(self):
            pass


    def test_a_function():
        assert True
    """)


@pytest.fixture
def tree(tmp_path, monkeypatch):
    """A repository root with one suite, tests/test_s.py, and a quarantine file."""
    (tmp_path / "tests").mkdir()
    (tmp_path / "tests" / "test_s.py").write_text(SUITE)
    (tmp_path / "other").mkdir()
    monkeypatch.chdir(tmp_path)
    q = tmp_path / "quarantine.txt"

    def run(lines, *extra):
        import ci_pytest
        q.write_text("# header\n" + "".join(f"{x}  # #88\n" for x in lines))
        return ci_pytest.main(["tests", "--quarantine", str(q), *extra])
    return run


def test_without_a_line_the_failing_test_fails_the_run(tree):
    assert tree([]) == 1


def test_a_quarantined_test_is_left_out_and_the_rest_run(tree, capsys):
    assert tree(["tests/test_s.py::Flaky::test_flips"]) == 0
    out = capsys.readouterr().out
    assert "1 quarantined test(s) left out" in out


def test_only_quarantined_runs_just_those(tree, capsys):
    assert tree(["tests/test_s.py::Flaky::test_flips"], "--only-quarantined") == 1
    out = capsys.readouterr().out
    assert "1 failed" in out and "passed" not in out


def test_only_quarantined_with_none_here_runs_nothing(tree, capsys):
    assert tree(["other/test_t.py::x"], "--only-quarantined") == 0
    assert "no quarantined tests in tests" in capsys.readouterr().out


def test_a_stale_line_fails_and_is_named(tree, capsys):
    assert tree(["tests/test_s.py::Flaky::test_gone"]) == 1
    assert "tests/test_s.py::Flaky::test_gone" in capsys.readouterr().out


def test_a_function_test_can_be_quarantined(tree):
    assert tree(["tests/test_s.py::Flaky::test_flips", "tests/test_s.py::test_a_function"]) == 0


def test_another_directorys_lines_are_not_this_runs(tree):
    assert tree(["tests/test_s.py::Flaky::test_flips", "other/test_t.py::T::test_x"]) == 0


def test_ci_unittest_reads_past_a_pytest_function_line(tmp_path):
    """One file for both runners: ci_unittest skips another directory's line before splitting
    it, so a two-part pytest id elsewhere does not break it."""
    import ci_unittest
    q = tmp_path / "q.txt"
    q.write_text("src/elsewhere/test_x.py::test_a_function  # #88\n")
    assert ci_unittest.quarantined(q, (tmp_path / "suite").resolve()) == []


def test_python_b_honours_the_quarantine_file():
    """ci.yml: python-b's pytest suites run through ci_pytest.py, and the report-only step runs
    the quarantined ones for python-b as for python-c."""
    ci = (ROOT / ".github" / "workflows" / "ci.yml").read_text()
    for d in ("src/scensim_sampler/test", "src/scensim_batch/test"):
        assert f"python3 scripts/ci_pytest.py {d}" in ci, d
        assert f"python3 scripts/ci_pytest.py {d} --only-quarantined" in ci, d
    assert "matrix.part == 'python-b' || matrix.part == 'python-c'" in ci


def test_the_quarantine_file_parses_for_both_runners():
    """Every line of the real file is a node id under an existing test file."""
    for raw in (ROOT / ".github" / "quarantine.txt").read_text().splitlines():
        line = raw.split("#", 1)[0].strip()
        if line:
            path, *rest = line.split("::")
            assert (ROOT / path).is_file() and rest, line


if __name__ == "__main__":
    sys.exit(subprocess.call([sys.executable, "-m", "pytest", "-q", __file__]))
