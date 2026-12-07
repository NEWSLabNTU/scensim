"""A binding that reads a scenario's occluder (093 D2) is satisfied wherever bindings are checked:
`testbench check` (scensim.anchors.binding_problems) and `scensim run` (run.bind_anchors) merge
the scenario's own occluders (`scensim.occluder.<name>`) into the world's anchors, as the
sampler does, so the three agree."""
from pathlib import Path

import yaml

from scensim import anchors as SA
from scensim import run

CASES = Path(__file__).resolve().parents[2] / "scensim_sampler" / "examples" / "cases"


def _variant(tmp_path):
    """CS1 bound to anchors, with one more parameter bound straight to the occluder."""
    text = (CASES / "cs1_walker_dartout_anchored.xosc").read_text()
    text = text.replace(
        '<Property name="scensim.occluder.van_occl" value="cs1_lane:van"/>',
        '<Property name="scensim.occluder.van_occl" value="cs1_lane:van"/>\n      '
        '<Property name="scensim.anchor.van_end" value="van_occl.far_s(param:van_s)"/>', 1)
    text = text.replace(
        '<ParameterDeclaration name="van_s" parameterType="double" value="40"/>',
        '<ParameterDeclaration name="van_s" parameterType="double" value="40"/>\n    '
        '<ParameterDeclaration name="van_end" parameterType="double" value="0"/>', 1)
    p = tmp_path / "cs1_occl.xosc"
    p.write_text(text)
    return p


def _anchors():
    return yaml.safe_load((CASES / "cs1_anchors.yaml").read_text())


def test_testbench_check_satisfies_a_binding_to_the_scenarios_occluder(tmp_path):
    assert SA.binding_problems(_variant(tmp_path), _anchors()) == []


def test_a_run_binds_a_parameter_to_the_scenarios_occluder(tmp_path, monkeypatch):
    monkeypatch.setattr(run, "_anchors_for", lambda project, dist: _anchors())
    spec = run.RunSpec(_variant(tmp_path), {"van_s": 40.0, "walker_s": 42.0})
    run.bind_anchors(spec, tmp_path)
    # the van (5.2 m, its centre at its origin) stands at s 40: its far end 2.6 m on
    assert abs(spec.parameters["van_end"] - 42.6) < 1e-9
    assert spec.anchors["van_end"]["anchor"] == "van_occl.far_s(param:van_s)"
