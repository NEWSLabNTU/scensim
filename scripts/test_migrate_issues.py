"""Rollout step 4 of docs/design/pr-workflow-and-github-issues.md: the migration planner's dry run.

scripts/migrate_issues.py reads docs/issues/README.md, the open issue docs and the active roadmap
phases, and prints every label and issue it would create on GitHub, with the count. These tests
run it on a small fixture tree; the expectations come from the design (open ones only, `doc-NNN`
links, the four label families, one C-tracking issue per active phase) and from the fixture."""
import importlib.util
import json
import socket
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("migrate_issues", HERE / "migrate_issues.py")
mi = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mi)

README = """# Issues

| # | Issue | Severity | Status |
|---|---|---|---|
| [001](001-soil-rebuild.md) | soil leaks | low | fixed |
| [005](005-isaac-gpu.md) | Isaac loses the GPU rendering a town | high | open |
| [014](014-not-one.md) | a thing that was fine | low | not a defect |
| [038](038-rough-road.md) | the rough road is not detected by the ESC | medium | partly fixed (ecu `15827bf`; rough-road detection open) |
| [063](063-isaac-61.md) | Isaac 6.1's lidar | low | known limitation (Isaac 6.1) |
| [127](127-a-record.md) | the batch's speed, measured | low | open (a record) |
| [172](172-parked.md) | a parked one | medium | open; parked |
| [203](203-wheel-rock.md) | a wheel over a rock leaves no contact record | medium | open (route A on branches; live runs held) |
| [240](240-stale.md) | stale seats evidence | low | diagnosed 2026-12-02: not a batch fault |
| [252](252-by-design.md) | the world server runs in the ego domain | low | diagnosed 2026-12-02: by design |
| [253](253-closed.md) | closed one | medium | closed (superseded by 254) |
| [224](224-explained.md) | explained one | low | explained (steps 1-2) |
| [017](017-ndt.md) | NDT loses the ego | medium | open (laps held to 28 m/s) |
| [190](190-brakes.md) | Autoware brakes softly for a pedestrian darting into its lane | high | open |
| [125](125-sweep.md) | sweep moves a rock less | to judge | open |
"""

DOCS = {
    "005-isaac-gpu.md": "# 005: Isaac Sim 6.1 loses the GPU rendering a SimReady CARLA town\n\nbody\n",
    "038-rough-road.md": "# 038: the ESC does not see a rough road\n",
    "063-isaac-61.md": "# 063: Isaac 6.1's lidar intensity\n",
    "127-a-record.md": "# 127: the batch executor's speed\n",
    "172-parked.md": "# 172: a parked one\n",
    "203-wheel-rock.md": "# 203: a wheel that rolls over a rock leaves no contact record\n",
    "017-ndt.md": "# 017: NDT loses the ego\n",
    "190-brakes.md": "# 190: Autoware brakes softly\n",
    "125-sweep.md": "# 125: sweep moves a rock less\n",
}

ROADMAP = """# Roadmap

## Research tracks (consolidated 2026-11-18)

- [084: Track A, Cooperation Between Automated Vehicles](084-track-cooperation.md) — 074, 078
- [086: Track C, Road and Terrain Physics](086-track-road-physics.md) — 047, 052, 066

## Simulator backends

- [050: The Model 3's Box](050-model3-box.md) — **complete** (2026-10-23): done
- [054: Sliding on Mud](054-sliding.md) — **done** (2026-10-26): each surface
- [048: The Vehicle Layer](048-vehicle-side-profile.md) — superseded by 051 (2026-10-23)
- [083: CARLA 1.0](083-carla-1-0.md) - **started** (2026-11-18), after 080-082
- [091: A RoboRacer Indoor Twin](091-roboracer.md) - **on hold** (2026-12-02, user)
- [092: Scenario to World, and Sampling](092-sampling.md) - **design accepted** (2026-11-20)
- [095: Isaac Sim 6.2](095-isaac-sim-6-2.md) - **done** (2026-11-21): every host
- [066: Small-Scale Road Physics](066-small.md) - **in progress** (2026-10-31): R0 done
- [029: Prebuilt Releases](029-prebuilt.md) — **folded into 070** (2026-11-02)
- [031: Maps for Scenarios](031-maps.md) — **deferred 2026-10-13**
- [090: A Third-Party Simulator](090-third-party.md) - **parked** (2026-11-19, user: not now)
"""

PHASES = {
    "084-track-cooperation.md": "# 084: Track A\n\n## Step 1: the protocol\n\n## Step 2: the study\n",
    "086-track-road-physics.md": "# 086: Track C\n\ntext\n",
    "083-carla-1-0.md": "# 083: CARLA 1.0\n\n### Step 4: the world server\n",
    "091-roboracer.md": "# 091: RoboRacer\n",
    "092-sampling.md": "# 092: Sampling\n",
}


@pytest.fixture
def tree(tmp_path):
    issues = tmp_path / "docs" / "issues"
    roadmap = tmp_path / "docs" / "roadmap"
    issues.mkdir(parents=True)
    roadmap.mkdir(parents=True)
    (issues / "README.md").write_text(README)
    for name, text in DOCS.items():
        (issues / name).write_text(text)
    (roadmap / "README.md").write_text(ROADMAP)
    for name, text in PHASES.items():
        (roadmap / name).write_text(text)
    (tmp_path / "scripts").mkdir()
    (tmp_path / "scripts" / "gh_labels.yaml").write_text((HERE / "gh_labels.yaml").read_text())
    return tmp_path


def issues_of(plan):
    return {i["doc"]: i for i in plan["issues"]}


def test_only_open_issues_are_planned(tree):
    """Fixed, closed, not a defect, diagnosed and explained stay files only (design, Migration);
    open, partly fixed, a known limitation, a record and parked ones move."""
    got = sorted(issues_of(mi.plan(tree)))
    assert got == ["doc-005", "doc-017", "doc-038", "doc-063", "doc-125", "doc-127", "doc-172",
                   "doc-190", "doc-203"]


def test_an_issue_names_its_doc_and_links_its_file(tree):
    i = issues_of(mi.plan(tree))["doc-203"]
    assert i["title"] == "doc-203: a wheel that rolls over a rock leaves no contact record"
    assert "docs/issues/203-wheel-rock.md" in i["body"]
    assert "doc-203" in i["body"]
    assert "open (route A on branches; live runs held)" in i["body"]


def test_priority_is_the_severity(tree):
    i = issues_of(mi.plan(tree))
    assert "P-high" in i["doc-005"]["labels"]
    assert "P-medium" in i["doc-203"]["labels"]
    assert "P-low" in i["doc-127"]["labels"]


def test_kind_and_hold_from_the_status(tree):
    i = issues_of(mi.plan(tree))
    assert "C-limitation" in i["doc-063"]["labels"]
    assert "C-measurement" in i["doc-127"]["labels"]
    assert "C-bug" in i["doc-203"]["labels"]
    assert "S-parked" in i["doc-172"]["labels"]
    assert "S-held" in i["doc-203"]["labels"]
    assert not any(l.startswith("S-") for l in i["doc-005"]["labels"])


def test_words_that_only_look_like_a_label_do_not_make_one(tree):
    """"held to 28 m/s" is a speed, not a hold; a car's lane is not a test lane; a severity still
    "to judge" gives no priority."""
    i = issues_of(mi.plan(tree))
    assert not any(l.startswith("S-") for l in i["doc-017"]["labels"])
    assert "A-ci" not in i["doc-190"]["labels"]
    assert not any(l.startswith("P-") for l in i["doc-125"]["labels"])


def test_an_issue_without_a_severity_waits_for_a_ruling(tree):
    """A severity still "to judge" gets no P- label but S-needs-ruling: the user ranks it."""
    i = issues_of(mi.plan(tree))
    assert "S-needs-ruling" in i["doc-125"]["labels"]
    assert "S-needs-ruling" not in i["doc-203"]["labels"]


def test_every_label_used_is_in_the_label_file(tree):
    p = mi.plan(tree)
    known = {l["name"] for l in p["labels"]}
    used = {l for i in p["issues"] for l in i["labels"]}
    assert used <= known
    assert {"A-isaac", "C-tracking", "S-needs-ruling", "P-high"} <= known
    assert len(known) == 15 + 7 + 4 + 3


def test_one_tracking_issue_per_active_phase(tree):
    """Research tracks are live; a phase whose status is done, complete or superseded is not."""
    phases = {i["doc"]: i for i in mi.plan(tree)["phases"]}
    assert sorted(phases) == ["roadmap-083", "roadmap-084", "roadmap-086", "roadmap-091",
                              "roadmap-092"]
    for i in phases.values():
        assert "C-tracking" in i["labels"]
    # a phase on hold by the user waits for a resource or a decision of theirs: S-held
    assert "S-held" in phases["roadmap-091"]["labels"]
    assert "S-parked" not in phases["roadmap-091"]["labels"]


def test_a_phase_a_track_names_is_the_tracks_item_not_its_own_issue(tree):
    """The roadmap README: a research track's document is its plan and status; the phases it
    names keep their documents as history. So 066 (named by 086) gets no tracking issue."""
    phases = {i["doc"] for i in mi.plan(tree)["phases"]}
    assert "roadmap-066" not in phases and "roadmap-086" in phases


def test_folded_deferred_and_parked_phases_get_no_tracking_issue(tree):
    phases = {i["doc"] for i in mi.plan(tree)["phases"]}
    assert not phases & {"roadmap-029", "roadmap-031", "roadmap-090"}


def test_a_phase_lists_its_steps_as_boxes(tree):
    phases = {i["doc"]: i for i in mi.plan(tree)["phases"]}
    body = phases["roadmap-084"]["body"]
    assert "- [ ] Step 1: the protocol" in body
    assert "- [ ] Step 2: the study" in body
    assert "docs/roadmap/084-track-cooperation.md" in body
    assert "- [ ] Step 4: the world server" in phases["roadmap-083"]["body"]


def test_the_dry_run_prints_every_creation_and_the_count(tree, capsys):
    assert mi.main(["--root", str(tree)]) == 0
    out = capsys.readouterr().out
    assert "labels: 29" in out
    assert "issues: 9" in out
    assert "without a priority: doc-125" in out
    assert "phases: 5" in out
    assert "doc-203: a wheel that rolls over a rock leaves no contact record" in out
    assert "dry run: nothing created" in out


def test_the_dry_run_opens_no_connection(tree, monkeypatch):
    def refuse(*a, **k):
        raise AssertionError("the dry run opened a connection")
    monkeypatch.setattr(socket, "create_connection", refuse)
    monkeypatch.setattr(socket.socket, "connect", refuse)
    monkeypatch.setattr(subprocess, "run", refuse)
    monkeypatch.setattr(subprocess, "Popen", refuse)
    assert mi.main(["--root", str(tree)]) == 0


class FakeGitHub:
    """The repository as the creating run sees it: its labels and issues, and a creation that
    fails on demand (the n-th call, counting from 1)."""

    def __init__(self, labels=(), issues=None, fail_at=None):
        self.label_names = set(labels)
        self.issue_titles = dict(issues or {})
        self.calls = []
        self.fail_at = fail_at
        self.next = 100

    def _call(self, what):
        self.calls.append(what)
        if self.fail_at is not None and len(self.calls) == self.fail_at:
            raise RuntimeError("API refused")

    def labels(self):
        return set(self.label_names)

    def issues(self):
        return dict(self.issue_titles)

    def create_label(self, label):
        self._call(("label", label["name"]))
        self.label_names.add(label["name"])
        return f"https://github.com/o/r/labels/{label['name']}"

    def create_issue(self, title, body, labels):
        self._call(("issue", title))
        n = self.next
        self.next += 1
        url = f"https://github.com/o/r/issues/{n}"
        self.issue_titles[title] = (n, url)
        return n, url


def log_of(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_the_creating_run_logs_one_line_per_creation(tree, tmp_path):
    """Labels first (the issues use them), then the issues, then the phases; each line names
    its kind, old id, GitHub number and URL, and the time."""
    gh = FakeGitHub()
    log = tmp_path / "cutover.jsonl"
    p = mi.plan(tree)
    mi.create(p, gh, log)
    lines = log_of(log)
    assert len(lines) == 29 + 9 + 5
    assert [rec["kind"] for rec in lines] == ["label"] * 29 + ["issue"] * 9 + ["phase"] * 5
    issue = next(rec for rec in lines if rec["old"] == "doc-203")
    assert issue["number"] == gh.issue_titles[
        "doc-203: a wheel that rolls over a rock leaves no contact record"][0]
    assert issue["url"].endswith(f"/issues/{issue['number']}")
    assert {rec["old"] for rec in lines if rec["kind"] == "phase"} == {
        "phase-083", "phase-084", "phase-086", "phase-091", "phase-092"}
    label = lines[0]
    assert label["old"] == "A-bridge" and label["number"] is None
    assert all(rec["time"] for rec in lines)


def test_a_run_that_dies_leaves_exactly_what_it_created(tree, tmp_path):
    gh = FakeGitHub(fail_at=32)
    log = tmp_path / "cutover.jsonl"
    with pytest.raises(RuntimeError):
        mi.create(mi.plan(tree), gh, log)
    lines = log_of(log)
    assert len(lines) == 31
    assert len(gh.calls) == 32


def test_a_rerun_creates_only_what_is_missing(tree, tmp_path):
    """Idempotent by title: a rerun after a death creates nothing twice, and finishes the log."""
    gh = FakeGitHub(fail_at=32)
    log = tmp_path / "cutover.jsonl"
    with pytest.raises(RuntimeError):
        mi.create(mi.plan(tree), gh, log)
    gh.fail_at = None
    gh.calls.clear()
    mi.create(mi.plan(tree), gh, log)
    lines = log_of(log)
    assert len(lines) == 43
    assert len({(rec["kind"], rec["old"]) for rec in lines}) == 43
    assert len(gh.calls) == 43 - 31


def test_what_github_has_but_the_log_lacks_is_logged_not_created(tree, tmp_path):
    """A creation whose API call succeeded but whose line was never written (the run died
    between them) is found by its title and logged from GitHub."""
    title = "doc-203: a wheel that rolls over a rock leaves no contact record"
    gh = FakeGitHub(labels=["A-isaac"], issues={title: (7, "https://github.com/o/r/issues/7")})
    log = tmp_path / "cutover.jsonl"
    mi.create(mi.plan(tree), gh, log)
    lines = log_of(log)
    assert len(lines) == 43
    assert ("issue", title) not in gh.calls and ("label", "A-isaac") not in gh.calls
    issue = next(rec for rec in lines if rec["old"] == "doc-203")
    assert issue["number"] == 7 and issue["found"] is True


def test_create_needs_a_log_and_a_repo(tree):
    with pytest.raises(SystemExit):
        mi.main(["--root", str(tree), "--create"])


def test_the_issue_number_is_read_from_its_url():
    assert mi.number_of("https://github.com/NEWSLabNTU/scensim/issues/42\n") == 42


def test_the_real_tree_plans_without_error():
    root = HERE.parent
    p = mi.plan(root)
    assert p["issues"] and p["phases"]
    assert all(i["title"].startswith("doc-") for i in p["issues"])
