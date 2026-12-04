#!/usr/bin/env python3
"""`python3 -m pytest -q <dir>`, less the tests a quarantine file names (CI's PR lane, as
scripts/ci_unittest.py for unittest suites; docs/design/pr-workflow-and-github-issues.md: a
flaky test is quarantined, with an issue).

    ci_pytest.py <dir> [--quarantine <file>] [--only-quarantined]

The file names tests by pytest node id from the repository's root, `<dir>/<file>.py::<Class>::
<method>` or `<dir>/<file>.py::<function>`, one a line, `#` comments; lines under other
directories are not this run's. Without --only-quarantined: the suite less those tests, which
must each be collected (a stale line fails). With it: only those tests. Exit 0 when the tests
run pass, 1 otherwise.
"""
import argparse
import subprocess
import sys
from pathlib import Path

PYTEST = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider"]


def quarantined(qfile, top: Path) -> list:
    out = []
    for line in Path(qfile).read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        path = Path(line.split("::", 1)[0]).resolve()
        if top == path.parent or top in path.parents:
            out.append(line)
    return out


def collected(d: str) -> set:
    p = subprocess.run([*PYTEST, "--collect-only", d], capture_output=True, text=True)
    return {ln.strip() for ln in p.stdout.splitlines() if "::" in ln}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dir")
    ap.add_argument("--quarantine", default=".github/quarantine.txt")
    ap.add_argument("--only-quarantined", action="store_true")
    a = ap.parse_args(argv)
    names = quarantined(a.quarantine, Path(a.dir).resolve())
    if a.only_quarantined:
        if not names:
            print("no quarantined tests in", a.dir, flush=True)
            return 0
        argv = [*PYTEST, *names]
    else:
        stale = [n for n in names if n not in collected(a.dir)]
        if stale:
            print("quarantined tests not found (remove their lines):", *stale, sep="\n  ",
                  flush=True)
            return 1
        print(f"{len(names)} quarantined test(s) left out", flush=True)
        argv = [*PYTEST, a.dir, *(x for n in names for x in ("--deselect", n))]
    p = subprocess.run(argv, capture_output=True, text=True)
    print(p.stdout, end="", flush=True)
    print(p.stderr, end="", file=sys.stderr, flush=True)
    return 0 if p.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
