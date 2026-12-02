"""Roadmap 096, item C: parts of an autoware pilot the stack does not start (`external:`).

`external: [driver]` (the split: the stack starts acb_bridge and the agent, Autoware runs
elsewhere) or `external: [vehicle_side, driver]` (the whole ego outside). The pilot stays kind
autoware, so G34 holds and the system is still declared. Readiness is the agent's registration
plus ego_ready. `describe:` is optional (the user's decision, 2026-12-02): a run without it is
recorded as undescribed, and a claim refuses it. The stack never starts an outside part, at an
episode change either: it only waits for readiness."""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from scensim import claim, project, stack
from scensim import run as runmod

AUTOWARE_LAUNCH = (Path(__file__).resolve().parents[2] / "scensim_launch" / "launch" / "pilots"
                   / "autoware.launch.xml")


# --- testbench check -------------------------------------------------------------------------

def check(p, sim="carla"):
    return [f"{f.what} {f.fix or ''}" for f in project._check_pilot("ego", p, sim)]


def test_external_on_an_autoware_pilot():
    assert check({"kind": "autoware", "external": ["driver"]}) == []
    assert check({"kind": "autoware", "external": ["vehicle_side", "driver"],
                  "describe": ["describe-ego", "--json"]}) == []


def test_external_on_another_kind_is_refused():
    (m,) = check({"kind": "launch", "launch": "p f.launch.py", "external": ["driver"]})
    assert "external" in m


def test_external_parts_are_checked():
    (m,) = check({"kind": "autoware", "external": ["planner"]})
    assert "planner" in m and "vehicle_side" in m and "driver" in m
    (m,) = check({"kind": "autoware", "external": ["vehicle_side"]})
    assert "driver" in m        # a stack-started Autoware on an outside vehicle side: no
    (m,) = check({"kind": "autoware", "external": "driver"})
    assert "list" in m


def test_describe_needs_external_and_an_argument_list():
    (m,) = check({"kind": "autoware", "describe": ["d"]})
    assert "external" in m
    (m,) = check({"kind": "autoware", "external": ["driver"], "describe": "d --json"})
    assert "list" in m


# --- what the stack starts --------------------------------------------------------------------

def rec(tmp_path):
    return {"pilots_dir": str(tmp_path), "pilot_contract": {"map_path": "/m"},
            "autoware_env": None, "launcher": "play_launch"}


def test_an_external_driver_starts_the_vehicle_side_and_agent_only(tmp_path):
    p = {"entity": "ego", "kind": "autoware", "overlays": None, "external": ["driver"]}
    argv = stack.pilot_argv(rec(tmp_path), p, {"entity": "ego", "kind": "autoware",
                                               "external": ["driver"]}, tmp_path / "log")
    words = [w for w in argv if ":=" in w]
    assert "driver:=false" in words
    assert not any(w.startswith(("external:=", "describe:=")) for w in words)


def test_a_wholly_external_pilot_starts_nothing(tmp_path):
    ext = ["vehicle_side", "driver"]
    p = {"entity": "ego", "kind": "autoware", "overlays": None, "external": ext}
    assert stack.pilot_argv(rec(tmp_path), p, {"entity": "ego", "kind": "autoware",
                                               "external": ext}, tmp_path / "log") is None


def test_the_autoware_launch_skips_autoware_without_its_driver():
    """pilots/autoware.launch.xml: `driver` (default true) gates both Autoware includes; the
    vehicle side and the agent do not depend on it."""
    root = ET.parse(AUTOWARE_LAUNCH).getroot()
    args = {a.get("name"): a.get("default") for a in root.iter("arg") if a.get("default")}
    assert args.get("driver") == "true"
    for g in root.findall("group"):
        inc = [i.get("file") for i in g.iter("include")]
        if any("autoware_sim_profile" in (f or "") or f == "$(var autoware_launch)"
               for f in inc):
            assert "$(var driver)" in (g.get("if") or ""), g.get("if")
    tops = [i.get("file") for i in root.findall("include")]
    assert any("vehicle_side" in f for f in tops) and any("vehicle_agent" in f for f in tops)


# --- readiness ---------------------------------------------------------------------------------

def test_external_readiness_is_registration_and_ego_ready():
    cmd = stack.ready_command({"kind": "autoware", "external": ["driver"]}, "ego",
                              "tcp://localhost:5560")
    assert cmd == [sys.executable, "-m", "scensim.stack", "external-ready", "--relay",
                   "tcp://localhost:5560", "ego"]
    # a stack-started Autoware keeps ego_ready alone, as before
    assert stack.ready_command({"kind": "autoware"}, "ego", "tcp://x:1") == stack.EGO_READY


def test_external_ready_waits_for_the_agent_then_ego_ready(monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(stack, "is_registered", lambda relay, e: False)
    monkeypatch.setattr(stack.subprocess, "call", lambda argv, **kw: calls.append(argv) or 0)
    assert stack.main(["external-ready", "--relay", "tcp://h:1", "ego"]) == 1
    assert calls == [] and "not registered" in capsys.readouterr().out
    monkeypatch.setattr(stack, "is_registered", lambda relay, e: True)
    monkeypatch.setattr(stack.subprocess, "call", lambda argv, **kw: calls.append(argv) or 4)
    assert stack.main(["external-ready", "--relay", "tcp://h:1", "ego"]) == 4
    assert calls == [stack.EGO_READY]


# --- provenance and claims ----------------------------------------------------------------------

def pilots(describe=None, ext=("driver",)):
    spec = {"kind": "autoware", "external": list(ext)}
    if describe is not None:
        spec["describe"] = describe
    return [{"entity": "ego", "kind": "autoware", "spec": spec},
            {"entity": "lead", "kind": "simple", "spec": {"kind": "simple"}}]


def test_a_described_external_part(tmp_path):
    d = tmp_path / "describe.py"
    d.write_text("import json; print(json.dumps({'host': 'orin', 'autoware': '1.5.0'}))\n")
    got = runmod.external_provenance(pilots([sys.executable, str(d)]))
    assert got == {"ego": {"parts": ["driver"], "described": True,
                           "describe": {"host": "orin", "autoware": "1.5.0"}}}


def test_an_undescribed_external_part():
    got = runmod.external_provenance(pilots())
    assert got["ego"]["described"] is False and "describe" in got["ego"]["why"]
    assert runmod.external_provenance([pilots()[1]]) == {}


def test_a_describe_that_fails_is_undescribed(tmp_path):
    got = runmod.external_provenance(pilots([sys.executable, "-c", "raise SystemExit(2)"]))
    assert got["ego"]["described"] is False and "2" in got["ego"]["why"]
    got = runmod.external_provenance(pilots([sys.executable, "-c", "print('not json')"]))
    assert got["ego"]["described"] is False and "JSON" in got["ego"]["why"]


SPEC = """\
id: walker_night_p05
scenario: scenarios/projects/demo/scenarios/walker.xosc
requirements: [no_contact, ttc_min]
p0: 0.05
test: zero_failure
run_seed: 7
reason_table: {version: 1}
scales: {no_contact: 1.0, ttc_min: 1.5}
system:
  pilot: {kind: autoware, overlays: null, autoware_overlay: null, component: null}
  car: "%s"
  world: "carla-0.9.16:Town01:map:sha256:%s"
  simulator: {name: carla, version: 0.9.16}
  scensim: 98e2d00e
""" % ("a" * 64, "b" * 64)


def claim_run(tmp_path, external):
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC)
    s = claim.load_spec(p)
    sy = s.system
    result = {"verdict": "passed", "pilots": {"ego": {"kind": "autoware"}},
              "provenance": {"swb": sy["scensim"], "simulator": "carla",
                             "carla": {"version": "0.9.16"}}}
    if external is not None:
        result["provenance"]["external"] = external
    sample = {"car": {"spec_hash": sy["car"]}, "world": {"hash": sy["world"]}}
    return s, result, sample


def test_a_claim_refuses_an_undescribed_external_run(tmp_path):
    s, result, sample = claim_run(tmp_path, {"ego": {"parts": ["driver"], "described": False,
                                                     "why": "no describe:"}})
    with pytest.raises(claim.ClaimRefused, match="undescribed"):
        claim.check_system(s, result, sample)


def test_a_claim_counts_a_described_external_run(tmp_path):
    s, result, sample = claim_run(tmp_path, {"ego": {"parts": ["driver"], "described": True,
                                                     "describe": {"host": "orin"}}})
    assert claim.check_system(s, result, sample) == s.system
    s, result, sample = claim_run(tmp_path, None)
    assert claim.check_system(s, result, sample) == s.system
