#!/usr/bin/env python3
"""`python3 -m unittest discover -s <dir>`, less the tests a quarantine file names (CI's PR lane,
docs/design/pr-workflow-and-github-issues.md: a flaky test is quarantined, with an issue).

    ci_unittest.py <dir> [--quarantine <file>] [--only-quarantined]

The file names tests as `<dir>/<module>.py::<Class>::<method>`, one a line, `#` comments; lines
under other directories are not this run's. Without --only-quarantined: the suite less those
tests, which must each exist (a stale line fails). With it: only those tests. Exit 0 when the
tests run pass, 1 otherwise.
"""
import argparse
import sys
import unittest
from pathlib import Path


def quarantined(qfile, top):
    out = []
    for line in Path(qfile).read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        p = Path(line.split("::", 1)[0])
        if p.parent.resolve() != top:
            continue        # another directory's line, perhaps a pytest function's (#88)
        path, cls, meth = line.split("::")
        out.append(f"{p.stem}.{cls}.{meth}")
    return out


def flat(suite):
    for t in suite:
        if isinstance(t, unittest.TestSuite):
            yield from flat(t)
        else:
            yield t


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dir")
    ap.add_argument("--quarantine", default=".github/quarantine.txt")
    ap.add_argument("--only-quarantined", action="store_true")
    a = ap.parse_args(argv)
    top = Path(a.dir).resolve()
    names = quarantined(a.quarantine, top)
    sys.path.insert(0, str(top))
    loader = unittest.TestLoader()
    if a.only_quarantined:
        if not names:
            print("no quarantined tests in", a.dir)
            return 0
        suite = loader.loadTestsFromNames(names)
    else:
        tests = list(flat(loader.discover(str(top), top_level_dir=str(top))))
        ids = {t.id() for t in tests}
        stale = [n for n in names if n not in ids]
        if stale:
            print("quarantined tests not found (remove their lines):", *stale, sep="\n  ")
            return 1
        suite = unittest.TestSuite(t for t in tests if t.id() not in names)
        print(f"{len(names)} quarantined test(s) left out, {suite.countTestCases()} run")
    r = unittest.TextTestRunner(verbosity=1).run(suite)
    return 0 if r.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
