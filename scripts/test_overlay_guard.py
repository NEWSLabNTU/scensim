"""Issue 262: `just run`'s Autoware overlay guard (issue 235) applies only to a stack that
starts an Autoware. With `ego_launch:=none` the stack starts the world server, the bridge and the
relay only; the ego runs apart, under its own recipe's guard.

No ROS: scripts/just_lib.bash's `scensim_run_starts_autoware` per ego_launch, and the `run`
recipe's text, where the overlay is sourced only under it.

    python3 -m pytest scripts/test_overlay_guard.py
"""
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "scripts" / "just_lib.bash"


def starts(ego_launch):
    r = subprocess.run(["bash", "-c", f'source "{LIB}"; scensim_run_starts_autoware "$1"', "x",
                        ego_launch], capture_output=True, text=True)
    return r.returncode == 0


def test_no_ego_starts_no_autoware():
    assert starts("none") is False


def test_the_default_ego_and_any_other_launch_keep_the_guard():
    assert starts("") is True                                   # the default Autoware ego
    assert starts("my_pkg my_ego.launch.xml") is True           # may be an Autoware


def run_recipe():
    text = (ROOT / "justfile").read_text()
    m = re.search(r"^run \*args:\n(.*?)(?=^\S)", text, re.M | re.S)
    assert m, "no run recipe"
    return m.group(1)


def test_the_run_recipe_sources_the_overlay_only_when_an_autoware_starts():
    body = run_recipe()
    call = 'scensim_autoware_overlay_source "{{autoware_overlay_dir}}" "$autoware_overlay"'
    assert call in body
    before = body[:body.index(call)]
    guard = before.rfind('if scensim_run_starts_autoware "$ego_launch"')
    assert guard != -1, "the overlay is sourced for every stack (issue 262)"
    assert "\n    fi\n" not in before[guard:], "the guard's if ends before the overlay call"
