#!/usr/bin/env python3
"""Every package.xml colcon would read parses as XML, and colcon sees its package with the
build type it declares.

colcon does not fail on a package.xml it cannot parse: it takes the package for whatever else
it finds there (a setup.py: a plain Python package), builds it, and leaves it out of the ament
index, so `ros2 run <pkg>` says "Package not found" and nothing in a build says why. Seen
2026-11-21: a comment holding `--` (not allowed in an XML comment) in scensim's package.xml,
from 2b0f78a7 to ad246294 on scensim main; the build and `just test` passed throughout.
Checks src/, skipping the deps/ copies (COLCON_IGNORE) and the build trees. With colcon on
PATH, `colcon list --base-paths src` must list each such package as ros.<its build_type>: a
package it demoted (to `python`, say) fails.

No package depends on a rosdep pip key (`*-pip`), in any dependency type (issue 264): rosdep
resolves one with `pip install`, unpinned, into the system Python the apt stack runs on, where
any new release can break it. scensim's python3-huggingface-hub-pip brought anyio 4, whose
pytest plugin needs pytest 7, and every pytest that loaded plugins failed under jammy's 6.2.5.
A Python dependency is an apt key, or optional (imported when present). The one exception,
by package and key, is ALLOWED_PIP's: SSv2's scenario_test_runner (our fork, not this
repository's code) depends on yamale, pure Python with no pytest plugin, which `just setup`
installs as the user.

    check_package_xml.py [--root <repo>] [--no-colcon]
"""
import argparse
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEP_TAG = re.compile(r"^(depend|(build|buildtool|build_export|buildtool_export|exec|test|doc)_depend)$")


ALLOWED_PIP = {("scenario_test_runner", "python3-yamale-pip")}


def pip_keys(xml_text):
    """The rosdep pip keys a package.xml depends on, in order."""
    root = ET.fromstring(xml_text)
    return [e.text.strip() for e in root if DEP_TAG.match(e.tag) and e.text
            and e.text.strip().endswith("-pip")]


def ignored_under(p: Path, top: Path) -> bool:
    for parent in p.parents:
        if parent == top:
            return False
        if (parent / "COLCON_IGNORE").exists() or parent.name in ("build", "install", "log"):
            return True
    return False


def colcon_types(declared, root):
    """What colcon makes of each package that declares a build type, against what it declares."""
    if shutil.which("colcon") is None:
        print("package.xml: colcon not on PATH, build types not checked", file=sys.stderr)
        return []
    r = subprocess.run(["colcon", "list", "--base-paths", "src"], cwd=root, text=True,
                       capture_output=True, timeout=300)
    if r.returncode != 0:
        return [f"colcon list failed: {r.stderr.strip()[-300:]}"]
    seen = {}
    for line in r.stdout.splitlines():
        parts = line.split("\t")
        if len(parts) == 3:
            seen[parts[1]] = parts[2].strip("()")
    out = []
    for path, (name, build_type) in sorted(declared.items()):
        if not build_type:
            continue
        got = seen.get(path)
        if got is None:
            out.append(f"{path}: {name} declares {build_type}, and colcon does not list it")
        elif got != f"ros.{build_type}":
            out.append(f"{path}: {name} declares {build_type}, colcon takes it for {got} (a "
                       f"package.xml colcon could not read; it leaves the ament index)")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--root", type=Path, default=ROOT)
    ap.add_argument("--no-colcon", action="store_true", help="skip the colcon build-type check")
    a = ap.parse_args(argv)
    top = a.root.resolve()
    bad, n, declared = [], 0, {}
    for p in sorted((top / "src").rglob("package.xml")):
        if ignored_under(p, top):
            continue
        n += 1
        rel = p.relative_to(top)
        try:
            root = ET.parse(p).getroot()
        except ET.ParseError as e:
            bad.append(f"{rel}: {e}")
            continue
        if root.tag != "package" or root.findtext("name") is None:
            bad.append(f"{rel}: no <package> with a <name>")
            continue
        declared[p.parent.relative_to(top).as_posix()] = (
            root.findtext("name"), root.findtext("export/build_type"))
        for key in pip_keys(p.read_text()):
            if (root.findtext("name"), key) in ALLOWED_PIP:
                continue
            bad.append(f"{rel}: {root.findtext('name')} depends on the rosdep pip key {key}: "
                       "rosdep pip-installs it unpinned into the system Python (issue 264); "
                       "use an apt key, or make it optional")
    if not a.no_colcon:
        bad += colcon_types(declared, top)
    for b in bad:
        print(b)
    print(f"package.xml: {n} checked, {len(bad)} refused", file=sys.stderr)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
