"""`just test`'s scripts lane collects its tests by glob (#81).

It ran one pytest over a hand-kept list of every scripts/test_*.py on one justfile line, so any two
PRs that each added a test conflicted in code, and a code conflict costs a PR its gate. Now
scripts/scripts_lane.py prints the lane's files: every `scripts/test_*.py` and
`scripts/*/test_*.py` but those it excludes by name, each for a reason (another lane runs it, or
it needs a live stack). The lane and CI's python-a both run what it prints."""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import scripts_lane  # noqa: E402


def every_test():
    return sorted(p.relative_to(ROOT).as_posix() for g in scripts_lane.GLOBS for p in ROOT.glob(g))


def test_every_test_under_scripts_is_run_by_the_lane_or_excluded_by_name():
    lane = scripts_lane.files(ROOT)
    assert lane, "the lane runs nothing"
    excluded = set(scripts_lane.EXCLUDED)
    assert not set(lane) & excluded, sorted(set(lane) & excluded)
    assert sorted(set(lane) | excluded) == every_test()


def test_each_exclusion_names_a_file_that_exists_and_says_why():
    for path, why in scripts_lane.EXCLUDED.items():
        assert (ROOT / path).is_file(), path
        assert why.strip(), path


def test_an_exclusion_run_by_another_lane_is_named_in_the_justfile():
    justfile = (ROOT / "justfile").read_text()
    for path, why in scripts_lane.EXCLUDED.items():
        if why.startswith("run by"):
            assert re.search(rf"python3 -m pytest [^\n]*{re.escape(path)}", justfile), path


def test_the_lane_and_ci_run_what_it_prints_and_keep_no_list():
    justfile = (ROOT / "justfile").read_text()
    ci = (ROOT / ".github/workflows/ci.yml").read_text()
    for name, text in (("justfile", justfile), ("ci.yml", ci)):
        assert "python3 scripts/scripts_lane.py" in text, name
        assert "test_ssv2_protos.py" not in text, f"{name} still lists the lane's tests"


def run(root):
    return subprocess.run([sys.executable, str(ROOT / "scripts/scripts_lane.py"), "--root", str(root)],
                          capture_output=True, text=True)


def test_the_command_prints_the_lane_and_fails_naming_the_glob_when_it_matches_nothing(tmp_path):
    r = run(ROOT)
    assert r.returncode == 0, r.stderr
    assert r.stdout.split() == scripts_lane.files(ROOT)
    (tmp_path / "scripts").mkdir()
    r = run(tmp_path)
    assert r.returncode != 0 and r.stdout == ""
    assert "scripts/test_*.py" in r.stderr, r.stderr


def test_an_exclusion_of_a_file_that_is_gone_fails_the_command(tmp_path):
    (tmp_path / "scripts").mkdir()
    (tmp_path / "scripts/test_a.py").write_text("")
    r = run(tmp_path)
    assert r.returncode != 0 and r.stdout == ""
    assert "excluded but missing" in r.stderr, r.stderr
