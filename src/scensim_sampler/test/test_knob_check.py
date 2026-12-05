"""`scensim-sample knob-check` (scensim #156): the records of a search, or of an explore's cells,
whose spec gives a knob the scenario binds to a parameter, but whose values say otherwise: drawn
before #156, they were run at the parameter's default, not at the cell's knob."""
import io
import json
import sys
import tempfile
import textwrap
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import knobcheck  # noqa: E402
from scensim_sampler.cli import main  # noqa: E402

SCEN = """<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-12-05T00:00:00" author="t" description="t">
    <Properties>
      <Property name="scensim.category" value="R1.rear_end.lead_brakes"/>
      <Property name="scensim.cell_attributes" value="illumination"/>
      <Property name="scensim.knob.illumination" value="param:illumination"/>
    </Properties>
  </FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="ttc_entry" parameterType="double" value="2.6"/>
    <ParameterDeclaration name="illumination" parameterType="string" value="day"/>
  </ParameterDeclarations>
  <Entities><ScenarioObject name="ego"/></Entities>
  <Storyboard/>
</OpenSCENARIO>
"""


def search_dir(root, name, knobs, values, scenario="../s.xosc"):
    """A search's output directory as `scensim-sample search` leaves it: state.json naming the
    spec, and a generation's records."""
    d = root / name
    d.mkdir(parents=True)
    spec = {"search": 1, "id": name, "scenario": scenario, "model": "../m.yaml",
            "variables": ["ttc_entry"], "n": 2, "seed": 1}
    if knobs is not None:
        spec["knobs"] = knobs
    (d / "spec.yaml").write_text(json.dumps(spec))
    (d / "state.json").write_text(json.dumps({"state": 1, "id": name, "spec": "spec.yaml"}))
    recs = [{"record": 1, "id": f"r{i}", "values": v, "cell": {"illumination": "day"}}
            for i, v in enumerate(values)]
    (d / "g0.jsonl").write_text("".join(json.dumps(r) + "\n" for r in recs))
    return d


class KnobCheck(unittest.TestCase):
    def setUp(self):
        self.root = Path(tempfile.mkdtemp())
        (self.root / "s.xosc").write_text(SCEN)
        (self.root / "m.yaml").write_text(textwrap.dedent("""
            model: 1
            header: {name: t, dataset: invented, version: "1", licence: CC0}
            variables:
              - {name: ttc_entry, normal: {mean: 2.6, sd: 0.8}}
            """))

    def test_a_record_without_the_knobs_parameter_ran_at_the_default_and_is_listed(self):
        search_dir(self.root, "night", {"illumination": "night"},
                   [{"ttc_entry": 2.0}, {"ttc_entry": 2.1, "illumination": "night"}])
        [f] = knobcheck.check(self.root)
        self.assertEqual(f["dir"], str(self.root / "night"))
        self.assertEqual((f["records"], f["disagree"]), (2, 1))
        self.assertEqual(f["knobs"], {"illumination": "night"})
        self.assertEqual(f["ran_at"], {"illumination": {"day": 1}})
        self.assertEqual(f["status"], "disagree")

    def test_a_knob_equal_to_the_default_or_unbound_or_absent_disagrees_with_nothing(self):
        search_dir(self.root, "day", {"illumination": "day"}, [{"ttc_entry": 2.0}])
        search_dir(self.root, "unbound", {"limit": 13.9}, [{"ttc_entry": 2.0}])
        search_dir(self.root, "none", None, [{"ttc_entry": 2.0}])
        got = {Path(f["dir"]).name: f for f in knobcheck.check(self.root)}
        self.assertEqual({n: f["status"] for n, f in got.items()},
                         {"day": "ok", "unbound": "ok", "none": "ok"})
        self.assertEqual(sum(f["disagree"] for f in got.values()), 0)

    def test_a_spec_whose_scenario_is_gone_is_listed_as_unchecked(self):
        search_dir(self.root, "lost", {"illumination": "night"}, [{"ttc_entry": 2.0}],
                   scenario="../gone.xosc")
        [f] = knobcheck.check(self.root)
        self.assertEqual(f["status"], "unchecked")
        self.assertIn("gone.xosc", f["why"])

    def test_the_command_prints_one_line_per_search_and_exits_1_on_a_disagreement(self):
        search_dir(self.root, "night", {"illumination": "night"}, [{"ttc_entry": 2.0}])
        out = io.StringIO()
        with redirect_stdout(out):
            rc = main(["knob-check", str(self.root)])
        self.assertEqual(rc, 1)
        self.assertIn("disagree", out.getvalue())
        self.assertIn("1 of 1", out.getvalue())
        (self.root / "night" / "g0.jsonl").write_text(
            json.dumps({"record": 1, "values": {"illumination": "night"}}) + "\n")
        with redirect_stdout(io.StringIO()):
            self.assertEqual(main(["knob-check", str(self.root)]), 0)


if __name__ == "__main__":
    unittest.main()
