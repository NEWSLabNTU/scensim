#!/usr/bin/env python3
"""Does a merge-queue entry change only documentation? (issue 272)

Reads the changed paths, one a line, on stdin (``git diff --name-only <base> <head>``), writes
``docs_only=true`` or ``docs_only=false`` (a GITHUB_OUTPUT line) on stdout and why on stderr.
CI's queue lane skips its build and test jobs for a docs-only entry: there is nothing to build,
and no test can see the change.

Documentation is a ``.md`` file under ``docs/``, a top-level ``.md`` file, or a GitHub issue or PR
template, but never one a test reads: test_isaac_rate checks docs/how-to/configure.md against the
code, test_pr_template the templates. Those are read from the tests themselves (a path written
from the repository's root in the line that names it, ``ROOT / "docs/..."`` or ``HERE.parents[2] /
"docs" / "a" / "b.md"``, a line ending in ``/`` running on into the next (issue 407); a scratch
tree built on ``tmp_path``, a test's own scratch repository and a docstring are not reads of this
one), so a new such test needs no list kept here. Anything else,
a package's README included (it ships), is not documentation; no change at all is not docs-only.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TEMPLATES = (".github/ISSUE_TEMPLATE/", ".github/pull_request_template.md")
TEST_GLOBS = ("scripts/**/test_*.py", "src/**/test/**/*.py", "src/**/test_*.py",
              "scenarios/**/test_*.py")
SKIP = ("/deps/", "src/scenario_simulator_v2/")
# this classifier's own tests name documents as inputs, not to read them
OWN_TEST = "scripts/test_ci_docs_only.py"
# "docs/a/b.md" or ".github/x": a literal path from the root
_LITERAL = re.compile(r"""["']((?:docs|\.github)(?:/[^"'\s]*)?)["']""")
# "docs" / "a" / "b.md": a path joined from literals
_JOINED = re.compile(r"""["'](docs|\.github)["']((?:\s*/\s*["'][^"']+["'])*)""")
_PART = re.compile(r"""["']([^"']+)["']""")
# a path of this repository: written from its root in the same line (ROOT / "docs/...",
# HERE.parents[2] / "docs" / ..., Path(__file__)...); a test's scratch repository
# (wfile(r, "docs/issues/README.md")) or a docstring naming a document is not a read
_ANCHOR = re.compile(r"\b[A-Z_]*(?:ROOT|REPO|HERE|TOP)\b|__file__|\.parents?\b")


def _statements(text: str):
    """The text's lines, with a line that ends in the path operator ``/`` joined to the next
    (issue 407): ``parents[3] / "docs" / "reference" /`` then ``"project-file.md"`` is one
    path, not the directory docs/reference."""
    held = ""
    for line in text.splitlines():
        line = held + line
        if line.rstrip().endswith("/"):
            held = line.rstrip() + " "
            continue
        held = ""
        yield line
    if held:
        yield held


def read_by_tests(root: Path = ROOT) -> dict:
    """The repository's documents and directories under docs/ or .github/ that a test names:
    path -> the first test file naming it. Only paths that exist."""
    found = {}
    files = sorted({p for g in TEST_GLOBS for p in root.glob(g)})
    for f in files:
        rel = f.relative_to(root).as_posix()
        if rel == OWN_TEST or any(s in f"/{rel}" for s in SKIP):
            continue
        try:
            text = f.read_text(errors="replace")
        except OSError:
            continue
        for line in _statements(text):
            if "tmp_path" in line or "tmpdir" in line or not _ANCHOR.search(line):
                continue
            paths = [m.group(1) for m in _LITERAL.finditer(line)]
            for m in _JOINED.finditer(line):
                paths.append("/".join([m.group(1)] + _PART.findall(m.group(2))))
            for p in paths:
                p = p.rstrip("/")
                if p in ("docs", ".github") or not (root / p).exists():
                    continue
                found.setdefault(p, f.name)
    return found


def _documentation(path: str) -> bool:
    if path.startswith("docs/"):
        return path.endswith(".md")
    if path.startswith(TEMPLATES[0]) or path == TEMPLATES[1]:
        return True
    return "/" not in path and path.endswith(".md")


def unread_documentation(path: str, read: dict) -> bool:
    """Whether ``path`` is documentation no test reads (``read``: ``read_by_tests``'s map), the
    one rule for both lanes: the queue's docs-only skip here and the PR lane's gate attestation
    (scripts/check_gate_attestation.py, #210)."""
    return _documentation(path) and not any(path == r or path.startswith(r + "/") for r in read)


def classify(paths, root: Path = ROOT):
    """(docs_only, why) for the changed ``paths``."""
    paths = [p.strip() for p in paths if p.strip()]
    if not paths:
        return False, "no change"
    other = [p for p in paths if not _documentation(p)]
    if other:
        return False, f"not documentation: {', '.join(other[:5])}" + (
            f" and {len(other) - 5} more" if len(other) > 5 else "")
    read = read_by_tests(root)
    seen = []
    for p in paths:
        for r, test in read.items():
            if p == r or p.startswith(r + "/"):
                seen.append(f"{p} (read by {test})")
                break
    if seen:
        return False, f"a document a test reads: {', '.join(seen)}"
    return True, f"{len(paths)} document(s), none read by a test"


def main() -> int:
    ok, why = classify(sys.stdin.read().splitlines())
    print(f"docs_only={'true' if ok else 'false'}")
    print(f"docs-only: {'yes' if ok else 'no'} ({why})", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
