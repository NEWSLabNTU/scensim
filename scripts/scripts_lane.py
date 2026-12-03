#!/usr/bin/env python3
"""The test files of `just test`'s scripts lane, one a line (#81).

Every ``scripts/test_*.py`` and ``scripts/*/test_*.py`` but those excluded below by name, each
for a reason. A new test under scripts/ is in the lane with no line to edit; one that must not
run there is added to EXCLUDED, and scripts/test_scripts_lane.py checks that every test file is
either run or excluded, and that each exclusion names a file that exists. The justfile's scripts
lane and CI's python-a both run what this prints. It fails, printing nothing, when the globs match
nothing or an exclusion names a file that is gone."""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GLOBS = ("scripts/test_*.py", "scripts/*/test_*.py")
EXCLUDED = {
    # the user-site lane: they import the CARLA client, installed with pip --user (issue 260)
    "scripts/test_coop_pilots_dir.py": "run by the user-site lane (the CARLA client)",
    "scripts/test_crossing_aw_score.py": "run by the user-site lane (the CARLA client)",
    "scripts/test_world_conformance.py": "run by its own lane, against a running world server",
    "scripts/test_scenario_vehicle.py": "run by the vehicles lane",
    "scripts/test_catalog_scenarios.py": "run by the vehicles lane",
    "scripts/test_phase1.py": "a live ZMQ client of a running bridge, run by hand",
    "scripts/test_phase2.py": "needs a running bridge and stack, run by hand",
}


def files(root: Path = ROOT) -> list:
    found = sorted({p.relative_to(root).as_posix() for g in GLOBS for p in root.glob(g)})
    return [f for f in found if f not in EXCLUDED]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--root", type=Path, default=ROOT)
    root = ap.parse_args(argv).root
    lane = files(root)
    if not lane:
        print(f"scripts lane: {' and '.join(GLOBS)} match no test in {root}", file=sys.stderr)
        return 1
    missing = [p for p in EXCLUDED if not (root / p).is_file()]
    if missing:
        print(f"scripts lane: excluded but missing: {', '.join(missing)}", file=sys.stderr)
        return 1
    print("\n".join(lane))
    return 0


if __name__ == "__main__":
    sys.exit(main())
