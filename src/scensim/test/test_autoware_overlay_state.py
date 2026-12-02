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


def overlay_line(tmp_path, overlay_on="true", built=True, rev="autoware_universe@f2026 "):
    """The console line scensim_autoware_overlay_source prints, in a bash with no Autoware."""
    d = tmp_path / "overlay"
    if built:
        (d / "install").mkdir(parents=True)
        (d / "install" / "local_setup.bash").write_text("")
        if rev is not None:
            (d / "install" / ".scensim_overlay_rev").write_text(rev)
    env = {k: v for k, v in os.environ.items() if k != "AMENT_PREFIX_PATH"}
    out = subprocess.run(["bash", "-c", f'source "{SCRIPT}"; '
                          f'scensim_autoware_overlay_source "{d}" {overlay_on}'],
                         capture_output=True, text=True, env=env, timeout=30)
    lines = [ln for ln in out.stderr.splitlines() if ln.startswith(autoware.OVERLAY_LINE)]
    assert len(lines) == 1, out.stderr
    return lines[0]


def test_not_built_is_stock(tmp_path):
    assert autoware.parse_overlay_line(overlay_line(tmp_path, built=False)) == \
        {"state": "stock", "detail": "not built"}


def test_turned_off_is_stock(tmp_path):
    assert autoware.parse_overlay_line(overlay_line(tmp_path, overlay_on="false")) == \
        {"state": "stock", "detail": "autoware_overlay:=false"}


def test_built_names_its_revision(tmp_path):
    got = autoware.parse_overlay_line(overlay_line(tmp_path))
    assert got == {"state": "overlay", "detail": "autoware_universe@f2026"}


def test_built_without_its_stamp_says_so(tmp_path):
    """241's scensim-i195 overlay (built 2026-11-27 11:09) has no .scensim_overlay_rev."""
    got = autoware.parse_overlay_line(overlay_line(tmp_path, rev=None))
    assert got == {"state": "overlay", "detail": "unstamped"}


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
