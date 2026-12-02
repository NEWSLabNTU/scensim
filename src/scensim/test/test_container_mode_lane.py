"""Roadmap 096 item B's lane: a two-component container under play_launch, as a pilot's command
line gives it (launcher.container_flags), in each container mode.

What play_launch's own records show (0.41): `run_info.json` names the argv it ran and the runtime
config it read; under `--container-mode isolated` each composable runs in a process of its own,
logged at `load_node/<name>/{out,err}`, and under `observable` both load into the one container
process, so `load_node/<name>/` holds no process log. Skipped where play_launch or ROS's
`composition` demo is not installed."""
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

import pytest

from scensim import launcher

LAUNCH = """<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="lane_container"
                  namespace="">
    <composable_node pkg="composition" plugin="composition::Talker" name="talker"/>
    <composable_node pkg="composition" plugin="composition::Listener" name="listener"/>
  </node_container>
</launch>
"""
RUN_S = 12.0


def _child_env():
    """The environment a stack starts play_launch in: the user's site packages visible (a test
    run may hide them with PYTHONNOUSERSITE; play_launch installs there)."""
    env = dict(os.environ)
    env.pop("PYTHONNOUSERSITE", None)
    return env


# the real play_launch, found when the module loads: conftest's autouse play_launch_ok puts a
# fake one (it only answers --version) first on PATH for each test
REAL = shutil.which("play_launch")


def _available():
    if REAL is None:
        return "play_launch is not installed"
    try:
        subprocess.run([REAL, "--version"], env=_child_env(), check=True,
                       capture_output=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        return f"play_launch does not run here ({e})"
    prefixes = os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
    if not any((Path(p) / "share" / "composition").is_dir() for p in prefixes if p):
        return "ROS's composition demo is not on AMENT_PREFIX_PATH"
    return None


_WHY = _available()
pytestmark = pytest.mark.skipif(_WHY is not None, reason=str(_WHY))


def run_lane(tmp_path, mode, config=None):
    target = tmp_path / "two.launch.xml"
    target.write_text(LAUNCH)
    logs = tmp_path / f"log-{mode}"
    argv, env = launcher.argv("play_launch", [str(target)], {}, logs,
                              play_launch_flags=launcher.container_flags(mode, config))
    assert argv[0] == "play_launch"
    argv = [REAL] + argv[1:]
    env = {**_child_env(), **env, "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
           "ROS_DOMAIN_ID": "46"}
    console = open(tmp_path / f"console-{mode}.txt", "w")
    proc = subprocess.Popen(argv, env=env, cwd=tmp_path, stdout=console,
                            stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(RUN_S)
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=20)
    console.close()
    said = (tmp_path / f"console-{mode}.txt").read_text()[-2000:]
    runs = sorted(p for p in logs.iterdir() if p.is_dir() and p.name != "latest") \
        if logs.is_dir() else []
    assert runs, f"play_launch wrote no run under {logs}; it said:\n{said}"
    return runs[-1]


def test_observable_loads_both_into_one_container_and_reads_the_config(tmp_path):
    cfg = tmp_path / "pl.yaml"
    cfg.write_text("container_readiness: {}\n")
    run = run_lane(tmp_path, "observable", cfg)
    info = json.loads((run / "run_info.json").read_text())
    assert info["argv"][info["argv"].index("--container-mode") + 1] == "observable"
    assert "--composable-respawn" not in info["argv"]
    assert Path(info["config_path"]).resolve() == cfg.resolve()
    for name in ("talker", "listener"):
        assert not (run / "load_node" / name / "out").exists(), name   # no process of its own


def test_isolated_runs_each_composable_in_its_own_process(tmp_path):
    run = run_lane(tmp_path, "isolated")
    info = json.loads((run / "run_info.json").read_text())
    assert info["argv"][info["argv"].index("--container-mode") + 1] == "isolated"
    assert info["argv"][info["argv"].index("--composable-respawn") + 1] == "on-crash"
    for name in ("talker", "listener"):
        assert (run / "load_node" / name / "out").exists(), name
