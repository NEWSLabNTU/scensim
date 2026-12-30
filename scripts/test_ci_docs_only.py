"""scripts/ci_docs_only.py: which merge-queue entries change only documentation (issue 272).

The queue lane skips its build and test jobs for such an entry, so the classifier must never call
a change docs-only when a test could see it: a document a test reads is not documentation here."""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import ci_docs_only  # noqa: E402


@pytest.mark.parametrize("paths", [
    ["docs/design/architecture.md"],
    ["docs/issues/270-x.md", "docs/issues/README.md"],
    ["README.md"],
    ["CLAUDE.md", "docs/roadmap/README.md"],
])
def test_documentation_alone_is_docs_only(paths):
    ok, why = ci_docs_only.classify(paths, ROOT)
    assert ok, why


@pytest.mark.parametrize("paths, named", [
    ([], "no change"),
    (["docs/design/a.md", "justfile"], "justfile"),
    (["src/scensim/README.md"], "src/scensim/README.md"),            # a package's, shipped
    (["src/colcon_scensim/README.md"], "src/colcon_scensim/README.md"),
    ([".github/workflows/ci.yml"], ".github/workflows/ci.yml"),
    ([".github/quarantine.txt"], ".github/quarantine.txt"),
    (["docs/design/x.png"], "docs/design/x.png"),                      # docs/, not a document
    (["src/autoware_carla_bridge"], "src/autoware_carla_bridge"),      # a pin
])
def test_anything_else_is_not(paths, named):
    ok, why = ci_docs_only.classify(paths, ROOT)
    assert not ok and named in why, why


@pytest.mark.parametrize("path, test", [
    ("docs/how-to/configure.md", "test_isaac_rate.py"),                # ROOT / "docs/..."
    ("docs/design/compilable-subset.md", "test_storyboard.py"),        # "docs" / "design" / ...
    (".github/pull_request_template.md", "test_pr_template.py"),
    (".github/ISSUE_TEMPLATE/measurement.md", "test_pr_template.py"),   # a directory it globs
])
def test_a_document_a_test_reads_is_not_docs_only(path, test):
    ok, why = ci_docs_only.classify([path], ROOT)
    assert not ok and test in why, why


def test_a_tests_scratch_tree_is_not_a_read_of_the_repositorys_docs():
    # test_check_docs builds tmp_path / "docs" / "issues": that reads no document of this tree
    read = ci_docs_only.read_by_tests(ROOT)
    assert not any(p in ("docs", "docs/issues") for p in read), sorted(read)


def test_a_read_split_over_lines_is_not_its_whole_directory(tmp_path):
    # issue 407: test_road_knob.py writes ``parents[3] / "docs" / "reference" /`` and the file
    # on the next line; the first line alone named docs/reference, and every document in it
    # counted as read
    (tmp_path / "docs" / "reference").mkdir(parents=True)
    for name in ("project-file.md", "results-and-logs.md"):
        (tmp_path / "docs" / "reference" / name).write_text("x\n")
    test = tmp_path / "src" / "pkg" / "test" / "test_knob.py"
    test.parent.mkdir(parents=True)
    test.write_text(
        'doc = (Path(__file__).resolve().parents[3] / "docs" / "reference" /\n'
        '       "project-file.md").read_text()\n')
    read = ci_docs_only.read_by_tests(tmp_path)
    assert read == {"docs/reference/project-file.md": "test_knob.py"}, read


def test_a_reference_document_no_test_reads_is_docs_only():
    ok, why = ci_docs_only.classify(["docs/reference/results-and-logs.md"], ROOT)
    assert ok, why


def test_the_command_reads_paths_and_writes_the_output_line():
    def run(text):
        return subprocess.run([sys.executable, str(ROOT / "scripts/ci_docs_only.py")], input=text,
                              capture_output=True, text=True, cwd=ROOT)
    r = run("docs/design/architecture.md\nREADME.md\n")
    assert r.returncode == 0 and r.stdout == "docs_only=true\n", r.stdout + r.stderr
    r = run("docs/design/architecture.md\njustfile\n")
    assert r.returncode == 0 and r.stdout == "docs_only=false\n" and "justfile" in r.stderr
