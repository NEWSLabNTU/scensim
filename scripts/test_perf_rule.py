"""Issue 237: time in tests. A wall-clock speed check is marked `perf`: `just test` leaves it out
and `just perf` runs it; SCENSIM_SLOW_CI, which skipped one such check, is retired and refused
by name, by `just test` and `just perf` too (the no-shims rule)."""
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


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


def test_slow_ci_is_refused_by_name():
    r = subprocess.run(["bash", "-c", f". {ROOT}/scripts/just_lib.bash; scensim_reject_env"],
                       env={"PATH": "/usr/bin:/bin", "SCENSIM_SLOW_CI": "1"},
                       capture_output=True, text=True)
    assert r.returncode != 0 and "SCENSIM_SLOW_CI is no longer read" in r.stderr, r.stderr


def test_test_and_perf_refuse_retired_settings():
    for name in ("test", "perf"):
        assert "scensim_reject_env" in recipe(name), name


def test_test_leaves_perf_out_and_perf_runs_it():
    t, p = recipe("test"), recipe("perf")
    asv = [ln for ln in t.splitlines() if "src/autoware_sim_vehicle/test" in ln]
    assert asv and all('-m "not perf"' in ln for ln in asv), asv
    assert '-m perf' in p and "src/autoware_sim_vehicle/test" in p and "src/sim_vehicle_ecu/test" in p
