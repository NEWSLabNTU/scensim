"""The GitHub templates (docs/design/pr-workflow-and-github-issues.md): the pull request template's
"Local gate" placeholder is not a gate line to the attestation check, and the line an author
pastes in its place is; the issue templates carry the design's kinds as labels."""
import re
from pathlib import Path

import check_gate_attestation as att

ROOT = Path(__file__).resolve().parents[1]
PR = ROOT / ".github" / "pull_request_template.md"
ISSUES = ROOT / ".github" / "ISSUE_TEMPLATE"
PLACEHOLDER = re.compile(r"^gate ok <40-hex sha> .*$", re.M)
SHA = "5fa4102404b9cdc1c464bf54def757c215e0781f"
GATE_OK = (f"gate ok {SHA} tree 3dbb6ea6 on newslab-server243 2026-12-03T10:01:29+08:00: build "
           "test check clean; Isaac lane ran (1416 tests); carried ISAAC_ROOT")


def test_the_template_as_shipped_names_no_gated_commit():
    assert att.lines(PR.read_text()) == []
    assert len(PLACEHOLDER.findall(PR.read_text())) == 1


def test_the_pasted_gate_line_is_read_from_the_fenced_block():
    body = PLACEHOLDER.sub(GATE_OK, PR.read_text())
    assert att.lines(body) == [SHA]


def test_a_failed_gate_line_in_its_place_names_nothing():
    failed = f"gate FAILED {SHA} at test: `just test` exited non-zero"
    assert att.lines(PLACEHOLDER.sub(failed, PR.read_text())) == []


def test_the_issue_line_and_the_decision_section_are_there():
    text = PR.read_text()
    assert re.search(r"^part of #$", text, re.M)
    assert "## User decision needed" in text and "S-needs-ruling" in text


def front_matter(path):
    m = re.match(r"^---\n(.*?)\n---\n", path.read_text(), re.S)
    assert m, path
    return dict(re.match(r"^(\w+):\s*(.*)$", ln).groups() for ln in m.group(1).splitlines())


def test_each_issue_template_is_one_of_the_designs_kinds():
    kinds = {p.stem: front_matter(p)["labels"] for p in ISSUES.glob("*.md")}
    assert kinds == {"bug": "C-bug", "measurement": "C-measurement", "tracking": "C-tracking"}


def test_the_measurement_template_asks_for_predictions_before_the_run_with_a_sha256():
    text = (ISSUES / "measurement.md").read_text()
    assert "before the first run" in text and "sha256" in text
