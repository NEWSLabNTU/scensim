"""scripts/check_package_xml.py: every package.xml parses, and none depends on a rosdep pip key
(issue 264: rosdep pip-installs such a key, unpinned, into the system Python the workspace runs
on; scensim's python3-huggingface-hub-pip brought anyio 4, whose pytest plugin breaks jammy's
pytest 6.2.5 in every run that loads plugins)."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "check_package_xml.py"
sys.path.insert(0, str(ROOT / "scripts"))
import check_package_xml as cpx  # noqa: E402

XML = """<?xml version="1.0"?>
<package format="3">
  <name>{name}</name>
  <version>0.0.0</version>
  <description>d</description>
  <maintainer email="m@m">m</maintainer>
  <license>Apache-2.0</license>
  {deps}
  <export><build_type>ament_python</build_type></export>
</package>
"""


def tree(tmp_path, **packages):
    for name, deps in packages.items():
        d = tmp_path / "src" / name
        d.mkdir(parents=True)
        (d / "package.xml").write_text(XML.format(name=name, deps=deps))
    return tmp_path


def run(root):
    return subprocess.run([sys.executable, str(SCRIPT), "--root", str(root), "--no-colcon"],
                          capture_output=True, text=True, check=False)


def test_a_pip_key_is_refused_naming_the_package_the_key_and_the_issue(tmp_path):
    root = tree(tmp_path, a="<exec_depend>python3-yaml</exec_depend>",
                b="<exec_depend>python3-huggingface-hub-pip</exec_depend>")
    r = run(root)
    assert r.returncode == 1, r.stdout + r.stderr
    assert "src/b/package.xml" in r.stdout and "python3-huggingface-hub-pip" in r.stdout
    assert "264" in r.stdout and "src/a/" not in r.stdout


def test_ssv2s_yamale_is_the_one_exception_and_only_for_its_package(tmp_path):
    root = tree(tmp_path, scenario_test_runner="<depend>python3-yamale-pip</depend>")
    assert run(root).returncode == 0
    root = tree(tmp_path / "other", b="<depend>python3-yamale-pip</depend>")
    r = run(root)
    assert r.returncode == 1 and "python3-yamale-pip" in r.stdout


def test_every_dependency_type_counts(tmp_path):
    for tag in ("depend", "exec_depend", "test_depend", "build_depend"):
        assert cpx.pip_keys(f"<package><name>x</name><{tag}>python3-x-pip</{tag}></package>") \
            == ["python3-x-pip"], tag


def test_apt_keys_and_workspace_packages_pass(tmp_path):
    root = tree(tmp_path, a="<exec_depend>python3-yaml</exec_depend><depend>rclpy</depend>",
                b="<exec_depend>a</exec_depend>")
    r = run(root)
    assert r.returncode == 0, r.stdout + r.stderr


def test_the_workspace_has_no_pip_key():
    """With the submodules checked out (SSv2's package.xml files are under src/)."""
    r = subprocess.run([sys.executable, str(SCRIPT), "--no-colcon"], capture_output=True,
                       text=True, check=False)
    assert r.returncode == 0, r.stdout + r.stderr


def test_just_setup_pip_installs_no_huggingface_hub():
    """Issue 264's other road: `just setup` put huggingface_hub (and anyio) in ~/.local. It is
    optional; `scensim assets fetch` falls back to plain HTTPS without it."""
    import re
    text = (ROOT / "justfile").read_text()
    installs = [ln for ln in text.splitlines() if re.search(r"\bpip3? install\b", ln)
                and not ln.strip().startswith("#")]
    assert installs, "no pip install line found in the justfile"
    assert [ln for ln in installs if "huggingface" in ln] == []
