"""scensim #134: the testing-framework studies live in NEWSLabNTU/2026-scensim-testing-studies
(private), a scensim user project; scensim keeps none of them and no code of its own reads them.
The tests that used their files as fixtures read minimal copies under their test data dirs."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MOVED = ("gap_campaign", "k12_commanded_free", "k13_platoon", "k219_speed_dimension",
         "k23_speed_profile", "k24_rows", "k24_agreement", "k9_cs3", "k9_cs3_isaac", "k9f_zones",
         "speed_ladder", "leadbrake_rl")
SCRIPTS = ("scripts/sim_compare", "scripts/gap_live.py", "scripts/gap_campaign.py",
           "scripts/gap_exploit.py", "scripts/gap_search.py", "scripts/gap_genome.py")


def _code_strings(tree):
    """The string constants of a module that are not docstrings: what code builds paths from."""
    import ast
    docs = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                docs.add(id(body[0].value))
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docs:
            yield node


def test_the_studies_are_not_in_scensim():
    left = [f"scenarios/projects/{n}" for n in MOVED if (ROOT / "scenarios" / "projects" / n).exists()]
    left += [p for p in SCRIPTS if (ROOT / p).exists()]
    assert left == [], "moved to 2026-scensim-testing-studies (#134), still here"


def test_no_scensim_code_reads_a_moved_project():
    """A path joined as `... / "projects" / "<moved>"`, or a string naming projects/<moved>, in
    code (docstrings and comments may name the studies' repository; the tests' fixture copies
    take the projects' names under their data dirs)."""
    import ast
    hits = []
    for f in sorted((ROOT / "src").rglob("*.py")):
        if "/deps/" in str(f) or "scenario_simulator_v2" in str(f) or f.name == Path(__file__).name:
            continue
        try:
            tree = ast.parse(f.read_text(errors="replace"))
        except SyntaxError:
            continue
        for c in _code_strings(tree):
            if any(f"projects/{n}" in c.value for n in MOVED):
                hits.append(f"{f.relative_to(ROOT)}:{c.lineno}")
        for node in ast.walk(tree):     # ... / "projects" / "<moved>"
            if (isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div)
                    and isinstance(node.right, ast.Constant) and node.right.value in MOVED
                    and isinstance(node.left, ast.BinOp)
                    and isinstance(node.left.right, ast.Constant)
                    and node.left.right.value == "projects"):
                hits.append(f"{f.relative_to(ROOT)}:{node.lineno}")
    assert hits == [], hits
