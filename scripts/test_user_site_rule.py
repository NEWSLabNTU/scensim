"""Issue 260: every Python test lane of `just test` runs without the user site
(PYTHONNOUSERSITE=1). A numpy 2 in ~/.local (pip --user) breaks the system's scipy and torch at
import ("numpy.dtype size changed", "_ARRAY_API not found"); the gate keeps HOME, so a lane with
the user site fails on every host that has one, whatever the code. A static check of the
justfile, so it fails on any host, with or without such a numpy."""
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# The runs that keep the user site, each for a reason:
# - test_record again, where a jsonschema >= 4 checks the record's schema (the system's 3.2
#   skips those tests), with pytest's plugins off as the scripts lane;
# - scensim_launch: play_launch is installed with pip --user by design, and its launcher tests
#   spawn ~/.local/bin/play_launch, which inherits the variable and cannot import itself without
#   the user site (10 tests skip, one fails). That lane must not import what a numpy 2 breaks:
#   test_the_lanes_with_the_user_site_import_no_scipy_or_torch;
# - the scripts tests that import the CARLA client (arena, crossing_aw), also pip --user: without
#   the user site they skip (14 tests).
WITH_USER_SITE = ("PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q "
                  "src/scensim_sampler/test/test_record.py",
                  "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/scensim_launch/test",
                  "python3 -m pytest -q scripts/test_coop_pilots_dir.py scripts/test_crossing_aw_score.py")
# What a numpy 2 in ~/.local breaks: compiled modules built against the system's numpy 1.x.
# numpy itself is fine either way (scensim_launch's svl_to_carla imports it).
BROKEN_BY_A_USER_NUMPY = ("scipy", "torch")


def recipe(name):
    """The body of a justfile recipe: its indented lines after `name:`."""
    lines = (ROOT / "justfile").read_text().splitlines()
    for i, ln in enumerate(lines):
        if re.match(rf"{re.escape(name)}( [^:]*)?:( |$)", ln):
            body = []
            for b in lines[i + 1:]:
                if b and not b.startswith((" ", "\t")):
                    break
                body.append(b)
            return "\n".join(body)
    raise AssertionError(f"no recipe {name}")


def commands(body):
    """The recipe's commands, a backslash-continued command joined into one line, comments out."""
    out, cur = [], ""
    for ln in body.splitlines():
        s = ln.strip()
        if not cur and (not s or s.startswith("#")):
            continue
        cur += (" " if cur else "") + s.rstrip("\\").strip()
        if not s.endswith("\\"):
            out.append(cur)
            cur = ""
    return out


def lanes(body):
    return [c for c in commands(body) if re.search(r"python3 -m (pytest|unittest)\b", c)]


def test_every_python_test_lane_runs_without_the_user_site():
    found = lanes(recipe("test"))
    assert len(found) >= 10, found   # the recipe was read, not an empty match
    with_user_site = [c for c in found if "PYTHONNOUSERSITE=1" not in c
                      and not any(c.endswith(w) for w in WITH_USER_SITE)]
    assert with_user_site == [], "\n".join(with_user_site)


def test_the_lanes_with_the_user_site_are_the_named_ones():
    found = [c for c in lanes(recipe("test")) if "PYTHONNOUSERSITE=1" not in c]
    assert [c for c in found if any(c.endswith(w) for w in WITH_USER_SITE)] == found


ASSIGN = re.compile(r"^([A-Z_][A-Z0-9_]*)=(\S*)$")


def heavy_imports(lane, heavy, cwd=ROOT, env=None):
    """Collect `lane`'s tests in a fresh python3 exactly as the lane runs them, and return
    (pytest's exit code, the `heavy` modules then imported, what it said). As the lane: its own
    variables (`NAME=value` before the command) on top of the environment without the two the
    other lanes set, and pytest's own arguments, so the probe cannot diverge from the lane."""
    words = lane.split()
    assigned = {}
    while words and ASSIGN.match(words[0]):
        name, value = ASSIGN.match(words.pop(0)).groups()
        assigned[name] = value
    assert words[:3] == ["python3", "-m", "pytest"], lane
    args = ["--collect-only", "-p", "no:cacheprovider", *words[3:]]
    probe = ("import sys, pytest\n"
             f"rc = pytest.main({args!r})\n"
             "heavy = sorted({m.split('.')[0] for m in sys.modules} & set(sys.argv[1:]))\n"
             "print('HEAVY', heavy)\n"
             "sys.exit(int(rc))\n")
    env = {k: v for k, v in (os.environ if env is None else env).items()
           if k not in ("PYTHONNOUSERSITE", "PYTEST_DISABLE_PLUGIN_AUTOLOAD")}
    env.update(assigned)
    r = subprocess.run(["python3", "-c", probe, *heavy], cwd=cwd, env=env,
                       capture_output=True, text=True)
    found = re.search(r"^HEAVY \[(.*)\]$", r.stdout, re.M)
    names = [n.strip(" '") for n in found.group(1).split(",") if n.strip()] if found else []
    return r.returncode, names, r.stdout[-1500:] + r.stderr[-1500:]


def test_the_lanes_with_the_user_site_load_no_pytest_plugins():
    """Issue 264: ~/.local can hold a pytest plugin (huggingface_hub's anyio, from `just setup`
    on older checkouts) that jammy's pytest 6.2.5 cannot load, and every run that autoloads
    plugins then dies before collecting. A lane that keeps the user site turns autoload off; a
    plugin it needs it loads by name (`-p <module>`)."""
    found = [c for c in lanes(recipe("test")) if "PYTHONNOUSERSITE=1" not in c]
    assert found, "no user-site lane found"
    assert [c for c in found if "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1" not in c] == []


def test_the_lanes_with_the_user_site_import_no_scipy_or_torch():
    """Collecting a lane that keeps the user site imports none of what a numpy 2 there breaks,
    so the exception cannot hide issue 260's failure again. Each lane as `just test` writes it."""
    found = [c for c in lanes(recipe("test")) if "PYTHONNOUSERSITE=1" not in c]
    assert len(found) == len(WITH_USER_SITE), found
    for lane in found:
        rc, heavy, said = heavy_imports(lane, BROKEN_BY_A_USER_NUMPY)
        assert (rc, heavy) == (0, []), f"{lane}:\n{said}"


def _fixture_lane(tmp_path, autoload_off):
    """A lane collecting one light test, with an autoloaded pytest plugin (an entry point, as
    ROS's launch_testing is) that imports `fakeheavy`, a stand-in for scipy."""
    plugs = tmp_path / "plugs"
    (plugs / "heavyplug-0.dist-info").mkdir(parents=True)
    (plugs / "heavyplug-0.dist-info" / "METADATA").write_text(
        "Metadata-Version: 2.1\nName: heavyplug\nVersion: 0\n")
    (plugs / "heavyplug-0.dist-info" / "entry_points.txt").write_text(
        "[pytest11]\nheavyplug = heavyplug\n")
    (plugs / "heavyplug.py").write_text("import fakeheavy  # noqa: F401\n")
    (plugs / "fakeheavy.py").write_text("")
    (tmp_path / "test_light.py").write_text("def test_ok():\n    pass\n")
    prefix = "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 " if autoload_off else ""
    env = dict(os.environ, PYTHONPATH=str(plugs))
    return f"{prefix}python3 -m pytest -q {tmp_path / 'test_light.py'}", env


def test_the_probe_runs_a_lane_with_plugins_off_as_the_lane_does(tmp_path):
    """A lane that turns pytest's plugin autoload off never loads the plugin, so it never imports
    what the plugin imports: the probe must not report it (it did, dropping the variable)."""
    lane, env = _fixture_lane(tmp_path, autoload_off=True)
    assert heavy_imports(lane, ("fakeheavy",), cwd=tmp_path, env=env)[:2] == (0, [])


def test_the_probe_sees_what_an_autoloaded_plugin_imports(tmp_path):
    lane, env = _fixture_lane(tmp_path, autoload_off=False)
    assert heavy_imports(lane, ("fakeheavy",), cwd=tmp_path, env=env)[:2] == (0, ["fakeheavy"])


def test_the_check_reads_a_lane_split_over_lines():
    body = ("    # a comment: python3 -m pytest -q x\n"
            "    (cd x && PYTHONNOUSERSITE=1 \\\n        python3 -m pytest -q a)\n"
            "    python3 -m pytest -q \\\n        src/b/test\n")
    got = lanes(body)
    assert len(got) == 2 and "PYTHONNOUSERSITE=1" in got[0] and got[1].endswith("src/b/test")
