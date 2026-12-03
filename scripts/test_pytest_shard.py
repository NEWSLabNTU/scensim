"""scripts/pytest_shard.py: every test in exactly one shard, and `just test`'s shard:= argument."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
# the plugin by its own name from scripts/, not as scripts.pytest_shard: a regular package named
# `scripts` (ROS Humble's on newslab-server-118) hides this repository's scripts/ (issue 270)
sys.path.insert(0, str(ROOT / "scripts"))
from pytest_shard import parse, pick  # noqa: E402


@pytest.mark.parametrize("n", [1, 2, 3, 4, 7])
def test_the_shards_partition_the_tests_in_order(n):
    items = list(range(23))
    shards = [pick(items, i, n)[0] for i in range(1, n + 1)]
    assert sorted(x for s in shards for x in s) == items
    assert all(s == sorted(s) for s in shards)
    assert max(map(len, shards)) - min(map(len, shards)) <= 1


@pytest.mark.parametrize("bad", ["0/3", "4/3", "1", "a/b", "", "1/0"])
def test_a_shard_that_is_not_i_of_n_is_refused(bad):
    with pytest.raises(pytest.UsageError):
        parse(bad)


def run(tmp_path, *args):
    (tmp_path / "test_some.py").write_text(
        "import pytest\n@pytest.mark.parametrize('k', range(10))\ndef test_k(k):\n    pass\n")
    # a regular package named `scripts` ahead on the path, as ROS Humble's on newslab-server-118
    # (/opt/ros/humble/local/lib/python3.10/dist-packages/scripts, issue 270's gate): it hides
    # this repository's scripts/, a namespace package
    shadow = tmp_path / "shadow" / "scripts"
    shadow.mkdir(parents=True)
    (shadow / "__init__.py").write_text("")
    return subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider",
                           "-p", "pytest_shard", str(tmp_path / "test_some.py"), *args],
                          cwd=ROOT, env={"PATH": "/usr/bin:/bin", "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1",
                                         "PYTHONNOUSERSITE": "1",
                                         # as `just test shard:=` runs it
                                         "PYTHONPATH": f"{ROOT / 'scripts'}:{shadow.parent}"},
                          capture_output=True, text=True)


def test_pytest_runs_the_shard_and_deselects_the_rest(tmp_path):
    r = run(tmp_path, "--shard=2/3")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "3 passed, 7 deselected" in r.stdout, r.stdout


def test_without_shard_every_test_runs(tmp_path):
    r = run(tmp_path)
    assert r.returncode == 0 and "10 passed" in r.stdout, r.stdout


def recipe_args(*args):
    return subprocess.run(["just", "--justfile", str(ROOT / "justfile"), "--working-directory",
                           str(ROOT), "test", *args], capture_output=True, text=True,
                          # the caller's PATH, where `just` is (~/.cargo/bin on a lab host,
                          # /usr/local/bin in the CI image)
                          env={"PATH": os.environ["PATH"], "HOME": str(Path.home())})


@pytest.mark.parametrize("args, said", [
    (["only:=nosuch"], "no group 'nosuch'"),
    (["shard:=4/3"], "is not <i>/<n>"),
    (["fast:=true"], "unknown argument 'fast:=true'"),
])
def test_the_recipe_refuses_a_bad_argument_before_any_lane(args, said):
    r = recipe_args(*args)
    assert r.returncode == 2 and said in r.stderr, r.stderr
