"""Issue #385: a pilot's ``{param:x}`` takes the scenario's ParameterDeclaration default when the
run gives no value, and ``testbench check`` refuses a ``{param:x}`` the scenario does not
declare (no value, no default), so ``scensim run`` no longer refuses what check passed."""
from pathlib import Path

from scensim import project as P
from scensim import run as R
from scensim import stack

XOSC = """<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="1" date="2026-12-29" description="t" author="t"/>
  <ParameterDeclarations>
    <ParameterDeclaration name="commands" parameterType="string" value="commands/agree.json"/>
  </ParameterDeclarations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01"/></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego">
      <ObjectController><Controller name="agent"/></ObjectController>
    </ScenarioObject>
  </Entities>
  <Storyboard/>
</OpenSCENARIO>
"""


def _scenario(tmp_path: Path) -> P.Scenario:
    f = tmp_path / "scenarios" / "s.xosc"
    f.parent.mkdir(parents=True)
    f.write_text(XOSC)
    return P.read_scenario(f)


def _ctx(params):
    return {"seed": 0, "run_dir": "/r", "run_id": "id", "params": params}


ARG = ["replay_pilot", "--config", "{param:commands}.pilot.json"]


def test_read_scenario_keeps_the_declared_defaults(tmp_path):
    assert _scenario(tmp_path).parameters == {"commands": "commands/agree.json"}


def test_the_declared_default_fills_a_pilot_param(tmp_path):
    params = R.pilot_params(_scenario(tmp_path), {})
    assert stack.substitute(ARG, _ctx(params), "pilots.ego (ego)") == [
        "replay_pilot", "--config", "commands/agree.json.pilot.json"]


def test_a_given_param_overrides_the_default(tmp_path):
    params = R.pilot_params(_scenario(tmp_path), {"commands": "commands/other.json"})
    assert stack.substitute(ARG, _ctx(params), "pilots.ego (ego)")[-1] == \
        "commands/other.json.pilot.json"


def test_no_scenario_means_the_given_params_alone():
    assert R.pilot_params(None, {"a": 1}) == {"a": 1}


def _param_findings(tmp_path, run, lifetime="run"):
    sc = _scenario(tmp_path)
    settings = {"simulator": "carla",
                "pilots": {"ego": {"kind": "command", "run": run, "lifetime": lifetime}}}
    return [x for x in P.check_scenario(tmp_path, sc, settings) if "{param:" in x.what]


def test_check_passes_a_declared_param(tmp_path):
    assert _param_findings(tmp_path, ARG) == []


def test_check_refuses_an_undeclared_param(tmp_path):
    (f,) = _param_findings(tmp_path, ["replay_pilot", "{param:policy}"])
    assert f.refused and "pilots.ego" in f.what and "policy" in f.what
    assert "ParameterDeclaration" in f.fix
