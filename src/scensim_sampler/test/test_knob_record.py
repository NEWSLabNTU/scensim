"""A knob given to the sampler for a knob the scenario binds to a parameter sets that parameter
in the record (scensim #156): the draws, the record's cell and the world agree. A knob given for
a parameter the model draws is refused, and so is a model's own knob default that differs from
the parameter's declared default when nothing else sets it."""
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import Sampler  # noqa: E402
from scensim_sampler.dist import SpecError  # noqa: E402

SCEN = """<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-12-05T00:00:00" author="t" description="t">
    <Properties>
      <Property name="scensim.category" value="R1.rear_end.lead_brakes"/>
      <Property name="scensim.cell_attributes" value="illumination"/>
      <Property name="scensim.knob.illumination" value="param:{param}"/>
    </Properties>
  </FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="ttc_entry" parameterType="double" value="2.6"/>
    <ParameterDeclaration name="{param}" parameterType="string" value="{default}"/>
  </ParameterDeclarations>
  <Entities><ScenarioObject name="ego"/></Entities>
  <Storyboard/>
</OpenSCENARIO>
"""
MODEL = """
model: 1
knobs: {knobs}
header: {{name: t, dataset: invented, version: "1", licence: CC0}}
variables:
  - {{name: ttc_entry, lognormal: {{mean: "2.6 * (0.85 if {reads} == 'night' else 1.0)", sd: 0.8}}}}
{extra}
"""


def sampler(knobs=None, model_knobs="{illumination: day}", default="day", param="illumination",
            reads="illumination", extra=""):
    d = Path(tempfile.mkdtemp())
    (d / "s.xosc").write_text(SCEN.format(param=param, default=default))
    (d / "m.yaml").write_text(textwrap.dedent(MODEL.format(knobs=model_knobs, reads=reads,
                                                           extra=extra)))
    return Sampler.from_file(d / "s.xosc", model=d / "m.yaml", knobs=knobs)


def mean_ttc(records):
    return sum(r["values"]["ttc_entry"] for r in records) / len(records)


class KnobSetsTheRecord(unittest.TestCase):
    def test_the_issues_measurement_a_night_knob_draws_and_records_night(self):
        recs = sampler(knobs={"illumination": "night"}).draw(n=4000, seed=1).records
        self.assertAlmostEqual(mean_ttc(recs), 2.6 * 0.85, delta=0.06)
        for r in recs:
            self.assertEqual(r["values"]["illumination"], "night")
            self.assertEqual(r["cell"], {"illumination": "night"})

    def test_without_a_knob_the_record_is_as_before(self):
        recs = sampler().draw(n=4000, seed=1).records
        self.assertAlmostEqual(mean_ttc(recs), 2.6, delta=0.06)
        for r in recs:
            self.assertNotIn("illumination", r["values"])
            self.assertEqual(r["cell"], {"illumination": "day"})

    def test_a_knob_bound_to_a_parameter_of_another_name_sets_that_parameter(self):
        for reads in ("illumination", "lamp"):
            recs = sampler(knobs={"illumination": "night"}, param="lamp", reads=reads,
                           model_knobs="{}").draw(n=2000, seed=2).records
            self.assertAlmostEqual(mean_ttc(recs), 2.6 * 0.85, delta=0.08, msg=reads)
            self.assertEqual({r["values"]["lamp"] for r in recs}, {"night"})
            self.assertEqual({r["cell"]["illumination"] for r in recs}, {"night"})

    def test_a_given_knob_beats_the_models_default_and_equal_to_the_scenarios_is_fine(self):
        # 118's cs1_illumination cells: the scenario's default is the cell's, the model's is not
        recs = sampler(knobs={"illumination": "night"}, default="night").draw(n=50,
                                                                              seed=3).records
        self.assertEqual({r["cell"]["illumination"] for r in recs}, {"night"})

    def test_a_knob_the_scenario_does_not_bind_changes_only_the_draws(self):
        recs = sampler(knobs={"limit": 13.9}, model_knobs="{illumination: day, limit: 10}"
                       ).draw(n=50, seed=4).records
        for r in recs:
            self.assertNotIn("limit", r["values"])
            self.assertEqual(r["cell"], {"illumination": "day"})

    def test_the_cells_mass_follows_the_knob(self):
        s = sampler(knobs={"illumination": "night"})
        self.assertEqual(s.cell_mass({"illumination": "night"}), (1.0, None))
        mass, why = s.cell_mass({"illumination": "day"})
        self.assertIsNone(mass)
        self.assertIn("every record has 'night'", why)


class Refusals(unittest.TestCase):
    def test_a_knob_given_for_a_parameter_the_model_draws_is_refused(self):
        extra = "  - {name: illumination, categorical: {day: 0.5, night: 0.5}}"
        with self.assertRaises(SpecError) as e:
            sampler(knobs={"illumination": "night"}, extra=extra)
        msg = str(e.exception)
        for part in ("illumination", "night", "drawn"):
            self.assertIn(part, msg)

    def test_a_models_knob_default_that_differs_from_the_parameters_is_refused(self):
        with self.assertRaises(SpecError) as e:
            sampler(model_knobs="{illumination: night}", default="day")
        msg = str(e.exception)
        for part in ("illumination", "night", "day"):
            self.assertIn(part, msg)

    def test_a_models_knob_default_is_fine_when_the_model_draws_the_parameter(self):
        extra = "  - {name: illumination, categorical: {day: 0.5, night: 0.5}}"
        recs = sampler(model_knobs="{illumination: night}", extra=extra).draw(n=200,
                                                                              seed=5).records
        self.assertEqual({r["cell"]["illumination"] for r in recs}, {"day", "night"})


if __name__ == "__main__":
    unittest.main()
