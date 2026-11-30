"""Isaac's default physics rate as scensim names it (60 Hz; issue 196 tried 40 and reverted
it). Pure: the world
server's own value is read from its source, not imported (scensim does not run Isaac)."""
import re
from pathlib import Path

from scensim import component

ROOT = Path(__file__).resolve().parents[3]


def test_the_component_budget_falls_back_to_the_world_servers_default():
    src = (ROOT / "src/scensim_isaac_world/scensim_isaac_world/world_server.py").read_text()
    hz = float(re.search(r"^PHYSICS_HZ = ([0-9.]+)", src, re.M).group(1))
    assert component.ISAAC_PHYSICS_HZ == hz == 60.0


def test_the_docs_and_the_justfile_name_it():
    want = f"{component.ISAAC_PHYSICS_HZ:g}"
    assert f"[physics_hz:={want}]" in (ROOT / "justfile").read_text()
    assert f"| `physics_hz` | the physics rate (default {want}) |" in (
        ROOT / "docs/how-to/configure.md").read_text()
    assert f"# the physics rate, Hz (default {want})" in (
        ROOT / "docs/reference/project-file.md").read_text()
