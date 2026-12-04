"""#130: the cooperation research (roadmaps 074, 078, 084) lives in NEWSLabNTU/2026-coop-czp
(private) since 2026-12-04, with its history; scensim keeps no part of it and no dependency on
it. Its old issue documents stay here as history (docs/issues), and the docs name the new
repository; no code, recipe, workflow or project file here names a moved path."""
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

MOVED = ["scripts/coop", "src/czp", "src/coop_pilots", "scenarios/coop",
         "scenarios/projects/c2b", "scenarios/projects/s5", "scenarios/projects/e2",
         "scenarios/t3-references/c2b", "scenarios/t3-references/s5",
         "scenarios/t3-references/e2", "scripts/test_coop_pilots_dir.py",
         "scripts/test_crossing_aw_score.py", "scripts/test_czp_rows_check.py",
         "docs/roadmap/074-cooperation-study.md", "docs/roadmap/078-conflict-zone-protocol.md",
         "docs/roadmap/084-track-cooperation.md", "docs/design/conflict-zone-protocol.md",
         "docs/design/cooperative-driving.md", "docs/design/survey-multi-vehicle-cooperation.md"]
# what names a moved part in code: its paths, its packages, its recipes
NAMES = r"scripts/coop|src/czp|coop_pilots|scenarios/coop|projects/(c2b|s5|e2)\b|" \
        r"t3-references/(c2b|s5|e2)|test_coop_pilots_dir|test_crossing_aw_score|" \
        r"test_czp_rows_check|coop-atlas|(?<!coop-)\bczp\b|carla-coop-scenario-maps"   # not the new repository's name


def test_the_moved_paths_are_gone():
    assert [p for p in MOVED if (ROOT / p).exists()] == []


def test_no_code_names_a_moved_part():
    out = subprocess.run(
        ["git", "grep", "-nIP", NAMES, "--", ".", ":!docs", ":!*.md", ":!scripts/test_coop_moved.py",
         ":!scripts/test_migrate_issues.py", ":!src/scensim_launch/test/test_vehicle_agent_hook.py"],
        cwd=ROOT, capture_output=True, text=True).stdout
    assert out == "", out
