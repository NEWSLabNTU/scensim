#!/bin/bash
# The CI image's build context (Dockerfile): every package.xml colcon would build in this
# checkout (submodules included, each component's deps/ and COLCON_IGNORE'd trees left out, as
# colcon leaves them), under packages/, and autoware_keys.txt, the autoware_* and tier4_* keys
# they name that no workspace package provides: the Autoware 1.5.0 packages the image installs.
#
#     .github/ci/package_xmls.sh <context dir>
set -euo pipefail
out=${1:?usage: package_xmls.sh <context dir>}
top=$(git rev-parse --show-toplevel)
mkdir -p "$out/packages"
cp "$top/.github/ci/Dockerfile" "$out/"
python3 - "$top" "$out" <<'PY'
import shutil, sys, xml.etree.ElementTree as ET
from pathlib import Path
top, out = Path(sys.argv[1]), Path(sys.argv[2])
def ignored(d):
    return any((p / "COLCON_IGNORE").exists() for p in [d, *d.parents] if top in [p, *p.parents])
found, names, keys = [], set(), set()
for f in sorted((top / "src").rglob("package.xml")):
    rel = f.relative_to(top)
    if "deps" in rel.parts or ignored(f.parent):
        continue
    root = ET.parse(f).getroot()
    names.add(root.findtext("name"))
    keys |= {d.text.strip() for d in root if d.tag.endswith("depend") and d.text}
    found.append(rel)
    dst = out / "packages" / rel
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(f, dst)
aw = sorted(k for k in keys - names if k.startswith(("autoware_", "tier4_")))
(out / "autoware_keys.txt").write_text(
    "# autoware_*/tier4_* keys of the workspace's package.xml files (package_xmls.sh)\n"
    + "".join(k + "\n" for k in aw))
print(f"package_xmls: {len(found)} packages, {len(aw)} Autoware keys")
PY
