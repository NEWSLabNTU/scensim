"""Issue 236: which Autoware an autoware pilot ran, the fix overlay or stock packages, recorded
in the run's provenance and named in a claim's system under test. Four runs in issue 235 crashed
in stock Autoware's pose_instability_detector (issue 027) while their provenance looked like any
other's."""
import os
import subprocess
from pathlib import Path

from scensim import autoware, claim

WS = Path(__file__).resolve().parents[3]
SCRIPT = WS / "scripts" / "autoware_overlay.bash"


def overlay_dir(tmp_path, built=True, rev="autoware_universe@f2026 "):
    d = tmp_path / "overlay"
    if built:
        (d / "install").mkdir(parents=True)
        (d / "install" / "local_setup.bash").write_text("")
        if rev is not None:
            (d / "install" / ".scensim_overlay_rev").write_text(rev)
    return d


def source_overlay(tmp_path, overlay_on="true", built=True, rev="autoware_universe@f2026 ",
                   mode=""):
    """scensim_autoware_overlay_source in a bash with no Autoware, under set -e as the
    recipes run it: (exit code, stderr)."""
    d = overlay_dir(tmp_path, built, rev)
    env = {k: v for k, v in os.environ.items() if k != "AMENT_PREFIX_PATH"}
    out = subprocess.run(["bash", "-c", f'set -e; source "{SCRIPT}"; '
                          f'scensim_autoware_overlay_source "{d}" {overlay_on} {mode}; '
                          'echo SOURCED >&2'],
                         capture_output=True, text=True, env=env, timeout=30)
    return out.returncode, out.stderr


def overlay_line(tmp_path, **kw):
    """The console line scensim_autoware_overlay_source prints when it sources."""
    rc, err = source_overlay(tmp_path, **kw)
    assert rc == 0 and "SOURCED" in err, err
    lines = [ln for ln in err.splitlines() if ln.startswith(autoware.OVERLAY_LINE)]
    assert len(lines) == 1, err
    return lines[0]


def test_not_built_is_refused(tmp_path):
    """Issue 235: stock Autoware's pose_instability_detector crashed 4 runs (issue 027) where
    the overlay was not built and the pilot only warned. Now it is refused, naming the fix;
    stock Autoware runs only when asked for."""
    rc, err = source_overlay(tmp_path, built=False)
    assert rc != 0 and "SOURCED" not in err
    assert "just build-autoware-overlay" in err and "autoware_overlay:=false" in err
    assert autoware.OVERLAY_LINE not in err


def test_unstamped_is_refused(tmp_path):
    """An overlay without .scensim_overlay_rev (241's scensim-i195) cannot be told from a
    stale one: refused, naming the rebuild."""
    rc, err = source_overlay(tmp_path, rev=None)
    assert rc != 0 and "SOURCED" not in err and "just build-autoware-overlay" in err


def test_not_built_but_turned_off_is_stock(tmp_path):
    assert autoware.parse_overlay_line(
        overlay_line(tmp_path, built=False, overlay_on="false")) == \
        {"state": "stock", "detail": "autoware_overlay:=false"}


def test_the_precheck_s_warn_mode_still_sources(tmp_path):
    """_require-ego-stack sources the overlay only for its own ROS tools; the ego it checks was
    refused or not when it started, so the precheck warns instead of refusing."""
    rc, err = source_overlay(tmp_path, built=False, mode="warn")
    assert rc == 0 and "SOURCED" in err and "WARNING" in err


def test_turned_off_is_stock(tmp_path):
    assert autoware.parse_overlay_line(overlay_line(tmp_path, overlay_on="false")) == \
        {"state": "stock", "detail": "autoware_overlay:=false"}


def test_built_names_its_revision(tmp_path):
    got = autoware.parse_overlay_line(overlay_line(tmp_path))
    assert got == {"state": "overlay", "detail": "autoware_universe@f2026"}


def test_built_without_its_stamp_in_warn_mode_says_so(tmp_path):
    """241's scensim-i195 overlay (built 2026-11-27 11:09) has no .scensim_overlay_rev."""
    got = autoware.parse_overlay_line(overlay_line(tmp_path, rev=None, mode="warn"))
    assert got == {"state": "overlay", "detail": "unstamped"}


def test_the_project_stack_s_pilot_is_not_started_on_a_refusal(tmp_path):
    """autoware_env.bash (an autoware pilot of a project stack) has no set -e: a refused overlay
    must still end it before the pilot's command runs."""
    env_sh = WS / "src/scensim/scensim/autoware_env.bash"
    setup = tmp_path / "setup.bash"
    setup.write_text("")
    env = {k: v for k, v in os.environ.items() if k != "AMENT_PREFIX_PATH"}
    for on, built, ran in (("true", False, False), ("false", False, True), ("true", True, True)):
        d = tmp_path / f"o-{on}-{built}"
        if built:
            (d / "install").mkdir(parents=True)
            (d / "install" / "local_setup.bash").write_text("")
            (d / "install" / ".scensim_overlay_rev").write_text("a@1 ")
        out = subprocess.run(["bash", str(env_sh), str(WS), str(setup), str(d), on, "", "",
                              # Autoware's data directory an empty one: the host's cached
                              # engines are not this test's (#114)
                              "--", "echo", "PILOT_RAN", f"data_path:={tmp_path / 'data'}"],
                             capture_output=True, text=True,
                             env=env, timeout=60)
        assert ("PILOT_RAN" in out.stdout) == ran, (on, built, out.stdout, out.stderr[-600:])
        if not ran:
            assert out.returncode != 0 and "just build-autoware-overlay" in out.stderr


def test_every_recipe_that_sources_the_overlay_stops_on_a_refusal():
    """Each justfile call runs under set -e (a refusal ends the recipe) and passes the recipe's
    autoware_overlay argument, except the scenario precheck, which warns."""
    import re
    text = (WS / "justfile").read_text()
    recipes = re.split(r"\n(?=[A-Za-z_@][A-Za-z0-9_-]*(?: [^\n]*)?:(?: |\n))", text)
    calls = 0
    for r in recipes:
        for m in re.finditer(r"scensim_autoware_overlay_source (\S+) (\S+)(?: (\S+))?", r):
            calls += 1
            name = r.split(":", 1)[0].split()[0]
            assert re.search(r"^\s*set -e", r, re.M), name
            if name == "_require-ego-stack":
                assert m.group(3) == "warn", name
            else:
                assert m.group(2) == '"$autoware_overlay"', (name, m.group(0))
    assert calls >= 5


def test_the_console_s_last_line_wins(tmp_path):
    """A respawned pilot sources again; what it runs now is the last line."""
    c = tmp_path / "console.log"
    c.write_text("noise\n" + autoware.OVERLAY_LINE + " stock (not built)\nmore\n"
                 + autoware.OVERLAY_LINE + " overlay a@1\n")
    assert autoware.overlay_state(c) == {"state": "overlay", "detail": "a@1"}
    c.write_text("a console from before issue 236\n")
    assert autoware.overlay_state(c) is None
    assert autoware.overlay_state(tmp_path / "missing.log") is None


def test_a_run_records_each_autoware_pilots_state(tmp_path):
    from scensim import run
    proc = tmp_path / "proc"
    (proc / "pilot-ego").mkdir(parents=True)
    (proc / "pilot-ego" / "console.log").write_text(autoware.OVERLAY_LINE + " stock (not built)\n")
    rec = {"proc": str(proc)}
    pilots = [{"entity": "ego", "kind": "autoware"}, {"entity": "lead", "kind": "carla_basic"}]
    assert run.autoware_overlays(rec, pilots, tmp_path / "logs") == \
        {"ego": {"state": "stock", "detail": "not built"}}


def test_the_system_under_test_names_it():
    prov = {"swb": "abc", "simulator": "carla", "carla": {"version": "0.9.16"},
            "autoware_overlay": {"ego": {"state": "stock", "detail": "not built"}}}
    sut = claim.system_under_test({"pilots": {"ego": {"kind": "autoware"}}, "provenance": prov},
                                  {})
    assert sut["pilot"]["autoware_overlay"] == {"state": "stock", "detail": "not built"}
    prov["autoware_overlay"]["ego"] = {"state": "overlay", "detail": "a@1"}
    other = claim.system_under_test({"pilots": {"ego": {"kind": "autoware"}}, "provenance": prov},
                                    {})
    assert claim.same_system(sut, other) == ["pilot"]
