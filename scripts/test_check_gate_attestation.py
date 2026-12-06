"""scripts/check_gate_attestation.py: the PR body's `gate ok <sha>` line attests the PR's own
change. The gated commit's change outside docs/ (its diff from its merge-base with the base
branch, as `git patch-id --stable`) must equal the PR head's. A rebase that applies cleanly
keeps it; one that resolved a conflict in code does not; a docs-only PR needs no line."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "check_gate_attestation.py"
sys.path.insert(0, str(ROOT / "scripts"))
import check_gate_attestation as att  # noqa: E402

TAIL = (" tree 0123abcd on newslab-118-server 2026-12-03T01:17:59+08:00: build test check "
        "clean; Isaac lane ran (1404 tests); colcon-cargo-ros2 0.5.5")


def line(sha):
    return f"gate ok {sha}{TAIL}"


class Repo:
    """main with code and docs; branches made from it."""

    def __init__(self, d):
        self.d = d
        self.git("init", "-q", "-b", "main")
        self.git("config", "user.email", "t@t")
        self.git("config", "user.name", "t")
        self.write("src/a.py", "".join(f"a{i} = {i}\n" for i in range(20)))
        self.write("src/b.py", "b = 1\n")
        self.write("docs/x.md", "x\n")
        self.git("add", "-A")
        self.git("commit", "-qm", "main")

    def git(self, *a):
        return subprocess.run(["git", "-C", str(self.d), *a], check=True, capture_output=True,
                              text=True).stdout.strip()

    def write(self, path, text):
        p = self.d / path
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)

    def commit(self, branch, files, msg="c", base=None):
        """A commit on branch (made from base, or main when new); main itself when
        branch is main."""
        if branch == "main":
            self.git("checkout", "-q", "main")
        elif base or branch not in self.git("branch", "--format=%(refname:short)").split():
            self.git("checkout", "-q", "-B", branch, base or "main")
        else:
            self.git("checkout", "-q", branch)
        for path, text in files.items():
            self.write(path, text)
        self.git("add", "-A")
        self.git("commit", "-qm", msg)
        sha = self.git("rev-parse", "HEAD")
        self.git("checkout", "-q", "main")
        return sha

    def check(self, head, body, *extra):
        f = self.d.parent / "body"
        f.write_text(body)
        return subprocess.run([sys.executable, str(SCRIPT), "--head", head, "--base", "main",
                               "--body-file", str(f), *extra], cwd=self.d, capture_output=True,
                              text=True, check=False)


@pytest.fixture
def repo(tmp_path):
    (tmp_path / "r").mkdir()
    return Repo(tmp_path / "r")


A_FIX = "".join(f"a{i} = {i}\n" for i in range(19)) + "a19 = 'fixed'\n"


def test_the_gated_commit_itself_attests(repo):
    head = repo.commit("pr", {"src/a.py": A_FIX})
    r = repo.check(head, "Fixes a19.\n\n" + line(head) + "\n")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "attested" in r.stdout and head[:8] in r.stdout


def test_a_clean_rebase_keeps_the_attestation(repo):
    """main moves (another file); the PR rebased onto it applies cleanly: same change."""
    gated = repo.commit("pr", {"src/a.py": A_FIX})
    repo.commit("main", {"src/b.py": "b = 2\n"})
    repo.git("checkout", "-q", "-b", "pr2", gated)
    repo.git("rebase", "-q", "main")
    head = repo.git("rev-parse", "HEAD")
    repo.git("checkout", "-q", "main")
    assert head != gated
    r = repo.check(head, line(gated))
    assert r.returncode == 0, r.stdout + r.stderr
    assert "attested" in r.stdout


def test_a_rebase_that_resolved_a_code_conflict_needs_a_re_gate(repo):
    """main changed the same line; the resolution is a different change."""
    gated = repo.commit("pr", {"src/a.py": A_FIX})
    repo.commit("main", {"src/a.py": A_FIX.replace("'fixed'", "'main'")})
    head = repo.commit("pr3", {"src/a.py": A_FIX.replace("'fixed'", "'fixed and main'")},
                       base="main")
    r = repo.check(head, line(gated))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "FAILED" in r.stdout and gated[:8] in r.stdout and "re-gate" in r.stdout


def test_a_docs_only_pr_needs_no_line(repo):
    head = repo.commit("docs", {"docs/x.md": "x, clearer\n"})
    r = repo.check(head, "Clearer docs.")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "docs only" in r.stdout


def test_a_docs_change_beside_the_gated_code_keeps_it(repo):
    """A docs commit added after the gate: the change outside docs/ is the same."""
    gated = repo.commit("pr", {"src/a.py": A_FIX})
    head = repo.commit("pr", {"docs/x.md": "x, and a19\n"})
    r = repo.check(head, line(gated))
    assert r.returncode == 0, r.stdout + r.stderr


def test_a_line_attesting_a_different_change_fails(repo):
    other = repo.commit("other", {"src/b.py": "b = 3\n"})
    head = repo.commit("pr", {"src/a.py": A_FIX})
    r = repo.check(head, line(other))
    assert r.returncode == 1
    assert "FAILED" in r.stdout and other[:8] in r.stdout


def test_no_line_fails_and_a_failed_gate_never_counts(repo):
    head = repo.commit("pr", {"src/a.py": A_FIX})
    for body in ("", "no gate yet", f"gate FAILED {head} at test: last line: x"):
        r = repo.check(head, body)
        assert r.returncode == 1 and "no `gate ok" in r.stdout, (body, r.stdout, r.stderr)


def test_a_draft_needs_no_line_yet(repo):
    head = repo.commit("pr", {"src/a.py": A_FIX})
    r = repo.check(head, "", "--draft")
    assert r.returncode == 0 and "not yet" in r.stdout and "marked ready" in r.stdout


def test_the_line_may_sit_in_a_code_span_or_block(repo):
    head = repo.commit("pr", {"src/a.py": A_FIX})
    for body in (f"`{line(head)}`", f"```\n{line(head)}\n```"):
        assert repo.check(head, body).returncode == 0, body


def test_a_gated_commit_not_here_is_named(repo):
    head = repo.commit("pr", {"src/a.py": A_FIX})
    r = repo.check(head, line("f" * 40))
    assert r.returncode == 1 and "f" * 8 in r.stdout and "not found" in r.stdout


def test_the_event_payload(repo):
    """On pull_request: body, head, base and draft from the event."""
    head = repo.commit("pr", {"src/a.py": A_FIX})
    ev = repo.d.parent / "event.json"
    for draft, body, rc in ((False, line(head), 0), (False, None, 1), (True, None, 0)):
        ev.write_text(json.dumps({"pull_request": {
            "body": body, "draft": draft, "head": {"sha": head}, "base": {"ref": "main"}}}))
        r = subprocess.run([sys.executable, str(SCRIPT), "--event", str(ev)], cwd=repo.d,
                           capture_output=True, text=True, check=False)
        assert r.returncode == rc, (draft, body, r.stdout, r.stderr)


def test_lines_parses_only_gate_ok():
    sha = "dc6676e9ea9fc84da4e6c2a47dfe4f26dc215146"
    assert att.lines(f"x\n{line(sha)}\ngate FAILED {sha} at build: y") == [sha]



# --- #116: since #109 the line names its driver, and it must be the gated commit ----------
# A gated commit whose scripts/gate.sh writes the driver field (#109's code) must have a line
# with it; a commit branched before #109 runs its own gate.sh, which cannot, and needs none.

GATE_109 = 'line="gate ok $sha ...; $device; driver $driver; colcon-cargo-ros2 ..."\n'
GATE_OLD = 'line="gate ok $sha ...; $device; colcon-cargo-ros2 ..."\n'
TODAY = "2026-12-04T17:10:00+08:00"


def line_at(sha, driver=None, time=TODAY):
    """A gate line, with a driver field (#109's gate.sh) or without (an older one)."""
    field = "" if driver is None else f" driver {driver};"
    return (f"gate ok {sha} tree 0123abcd on newslab-118-server {time}: build test check "
            f"clean; blas ok (not OpenBLAS); Isaac lane ran (1447 tests); cpu-only;{field} "
            "colcon-cargo-ros2 0.5.5")


@pytest.fixture
def repo109(repo):
    """main has #109: its gate.sh writes the driver field."""
    repo.commit("main", {"scripts/gate.sh": GATE_109}, "109")
    return repo


def test_a_line_whose_driver_is_the_gated_commit_attests(repo109):
    head = repo109.commit("pr", {"src/a.py": A_FIX})
    r = repo109.check(head, line_at(head, head[:8]))
    assert r.returncode == 0, r.stdout + r.stderr
    assert "attested" in r.stdout


def test_a_line_from_another_driver_is_refused(repo109):
    head = repo109.commit("pr", {"src/a.py": A_FIX})
    r = repo109.check(head, line_at(head, "df58a3c9"))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "driver df58a3c9" in r.stdout and head[:8] in r.stdout


def test_an_edited_driver_is_refused(repo109):
    head = repo109.commit("pr", {"src/a.py": A_FIX})
    r = repo109.check(head, line_at(head, f"{head[:8]}+edited"))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "+edited" in r.stdout


def test_no_driver_from_a_commit_whose_gate_writes_one_is_refused(repo109):
    """A stale driver from before #109 gated a commit that has #109."""
    head = repo109.commit("pr", {"src/a.py": A_FIX})
    r = repo109.check(head, line_at(head))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "no driver" in r.stdout


def test_a_branch_from_before_109_gated_today_needs_no_driver(repo):
    """133's case: a PR branched before #109 runs its own gate.sh, which writes no driver,
    and its gate is dated after #109 landed."""
    repo.commit("main", {"scripts/gate.sh": GATE_OLD}, "before 109")
    head = repo.commit("pr", {"src/a.py": A_FIX})
    repo.commit("main", {"scripts/gate.sh": GATE_109}, "109")
    r = repo.check(head, line_at(head))
    assert r.returncode == 0, r.stdout + r.stderr
    assert "attested" in r.stdout


def test_a_driver_line_for_a_commit_from_before_109_must_still_name_it(repo):
    """A newer gate.sh than the commit's ran: the line has a driver, and not the commit."""
    head = repo.commit("pr", {"src/a.py": A_FIX})
    r = repo.check(head, line_at(head, "53e332d0"))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "driver 53e332d0" in r.stdout


def test_a_refused_driver_on_a_draft_is_reported_not_required(repo109):
    head = repo109.commit("pr", {"src/a.py": A_FIX})
    r = repo109.check(head, line_at(head, "df58a3c9"), "--draft")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "not yet" in r.stdout and "driver df58a3c9" in r.stdout


def test_this_repos_gate_writes_what_the_check_looks_for():
    """If gate.sh's line changes shape, the check must change with it, or it waves every
    driverless line through."""
    assert att.DRIVER_CODE in (ROOT / "scripts" / "gate.sh").read_text()


# --- #210: one classifier with the queue lane (scripts/ci_docs_only.py) ---

def test_a_top_level_markdown_only_pr_needs_no_line(repo):
    """README.md (#206's one table row) is documentation to the queue lane: no gate either."""
    head = repo.commit("readme", {"README.md": "# r\n\na row\n"})
    r = repo.check(head, "A row in the README.")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "docs only" in r.stdout


def test_a_template_only_pr_needs_no_line(repo):
    head = repo.commit("tmpl", {".github/pull_request_template.md": "Gate line here.\n",
                                ".github/ISSUE_TEMPLATE/bug.md": "What broke?\n"})
    r = repo.check(head, "Templates.")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "docs only" in r.stdout


def test_a_readme_change_beside_the_gated_code_keeps_it(repo):
    gated = repo.commit("pr", {"src/a.py": A_FIX})
    head = repo.commit("pr", {"README.md": "# r\n\nmentions a19\n"})
    r = repo.check(head, line(gated))
    assert r.returncode == 0, r.stdout + r.stderr
    assert "attested" in r.stdout


def test_a_document_a_test_reads_needs_a_gate(repo):
    """docs/ files a test reads are not docs-only to the queue lane (ci_docs_only), so here
    either: changing one alone needs a line, and the line must be for that change."""
    repo.write("src/pkg/test/test_doc.py",
               'from pathlib import Path\nROOT = Path(__file__).parents[3]\n'
               'TEXT = (ROOT / "docs/read.md").read_text()\n')
    repo.write("docs/read.md", "v1\n")
    repo.git("add", "-A")
    repo.git("commit", "-qm", "a test reads docs/read.md")
    head = repo.commit("readdoc", {"docs/read.md": "v2\n"})
    r = repo.check(head, "Only a document.")
    assert r.returncode == 1, r.stdout + r.stderr
    assert "docs only" not in r.stdout
    other = repo.commit("other", {"docs/read.md": "v3\n"})
    r = repo.check(head, line(other))
    assert r.returncode == 1, "a gate of another version of the read document attests nothing"
    r = repo.check(head, line(head))
    assert r.returncode == 0, r.stdout + r.stderr


def test_a_package_readme_is_code(repo):
    """A package's README ships: not documentation (ci_docs_only)."""
    head = repo.commit("pkg", {"src/pkg/README.md": "usage\n"})
    r = repo.check(head, "A package README.")
    assert r.returncode == 1, r.stdout + r.stderr
