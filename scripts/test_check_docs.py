"""check_docs.py's issue index rule: every docs/issues/NNN-*.md has exactly one row in
docs/issues/README.md, and every row names a file that exists, under its own number (five
issues once went without a row and nothing said so)."""
import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("check_docs", HERE / "check_docs.py")
check_docs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check_docs)

HEAD = "# Issues\n\nOne file per defect.\n\n| # | Issue | Severity | Status |\n|---|---|---|---|\n"


def tree(tmp_path, issues, rows):
    (tmp_path / "README.md").write_text("# x\n")
    d = tmp_path / "docs" / "issues"
    d.mkdir(parents=True)
    for name in issues:
        (d / name).write_text(f"# {name[:3]}: x\n")
    (d / "README.md").write_text(HEAD + "".join(
        f"| [{num}]({target}) | what | low | open |\n" for num, target in rows))
    return tmp_path


def run(root, capsys):
    rc = check_docs.main(["--root", str(root)])
    return rc, capsys.readouterr().out


def test_an_index_with_a_row_for_every_issue_is_clean(tmp_path, capsys):
    root = tree(tmp_path, ["001-a.md", "002-b.md"], [("001", "001-a.md"), ("002", "002-b.md")])
    rc, out = run(root, capsys)
    assert rc == 0, out


def test_an_issue_without_a_row_is_named(tmp_path, capsys):
    root = tree(tmp_path, ["001-a.md", "002-b.md"], [("001", "001-a.md")])
    rc, out = run(root, capsys)
    assert rc == 1
    assert "docs/issues/README.md: no row for 002-b.md" in out


def test_a_row_whose_file_is_missing_is_named(tmp_path, capsys):
    root = tree(tmp_path, ["001-a.md"], [("001", "001-a.md"), ("003", "003-gone.md")])
    rc, out = run(root, capsys)
    assert rc == 1
    assert "docs/issues/README.md:8: row 003 names 003-gone.md, which is not in docs/issues" \
        in out


def test_an_issue_with_two_rows_is_named(tmp_path, capsys):
    root = tree(tmp_path, ["001-a.md"], [("001", "001-a.md"), ("001", "001-a.md")])
    rc, out = run(root, capsys)
    assert rc == 1
    assert "docs/issues/README.md: 2 rows for 001-a.md (lines 7, 8)" in out


def test_a_row_under_another_number_is_named(tmp_path, capsys):
    root = tree(tmp_path, ["001-a.md", "002-b.md"], [("001", "001-a.md"), ("004", "002-b.md")])
    rc, out = run(root, capsys)
    assert rc == 1
    assert "docs/issues/README.md:8: row 004 names 002-b.md, numbered 002" in out


def test_the_workspaces_own_index_is_whole(capsys):
    rc, out = run(HERE.parent, capsys)
    assert rc == 0, out
