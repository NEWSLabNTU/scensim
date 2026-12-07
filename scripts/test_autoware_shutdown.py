"""Opt-in planner plugin lifetime workaround, loaded as a pilot setup file."""
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
SETUP = ROOT / 'scripts/autoware_shutdown_setup.bash'


def run_setup(tmp_path, release='1.5.0', plugin=True, preload='', twice=False):
    prefix = tmp_path / 'autoware' / release
    library = prefix / 'lib/libautoware_mission_planner_universe_lanelet2_plugins.so'
    library.parent.mkdir(parents=True)
    if plugin:
        library.touch()
    env = {**os.environ, 'AMENT_PREFIX_PATH': str(prefix)}
    env.pop('LD_PRELOAD', None)
    # Set the pre-existing value inside the shell so the fixture's fake library
    # is never handed to the dynamic loader of a subprocess.
    body = 'export LD_PRELOAD="$2"; source "$1" || exit $?; '
    if twice:
        body += 'source "$1" || exit $?; '
    body += 'printf "%s" "$LD_PRELOAD"'
    result = subprocess.run(['bash', '-c', body, 'probe', str(SETUP), preload],
                            env=env, text=True, capture_output=True)
    return result, str(library)


def test_loads_plugin_and_reports_it(tmp_path):
    result, library = run_setup(tmp_path)
    assert result.returncode == 0
    assert result.stdout == library
    assert library in result.stderr


def test_preserves_preloads_and_repeated_sourcing_is_idempotent(tmp_path):
    result, library = run_setup(tmp_path, preload='/existing/one.so:/existing/two.so', twice=True)
    assert result.returncode == 0
    assert result.stdout == library + ':/existing/one.so:/existing/two.so'


def test_refuses_an_untested_release(tmp_path):
    result, _ = run_setup(tmp_path, release='2.1.0')
    assert result.returncode != 0
    assert 'requires Autoware 1.5.0' in result.stderr


def test_missing_plugin_is_reported_before_launch(tmp_path):
    result, _ = run_setup(tmp_path, plugin=False)
    assert result.returncode != 0
    assert 'cannot find' in result.stderr
