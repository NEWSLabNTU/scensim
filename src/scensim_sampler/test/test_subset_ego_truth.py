"""Issue 244: with the ego played back from the seats truth (`ego="truth"`, set only by
agreement_run --ego-from-truth), a binding that reaches only the ego's inputs (the pilot's map
variant, the illumination knob, TimeOfDay, pilot.* parameters) cannot change what the batch
simulates: it is played back, listed by name, not refused. A policy compile is unchanged."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from scensim_sampler import subset  # noqa: E402
from test_subset import scenario  # noqa: E402

PARAMS = ("<ParameterDeclaration name='pm' parameterType='string' value='current'/>"
          "<ParameterDeclaration name='light' parameterType='string' value='day'/>"
          "<ParameterDeclaration name='pilot.gain' parameterType='double' value='1'/>")
HEADER = ("<OpenSCENARIO><FileHeader><Properties>"
          "<Property name='scensim.pilot_map' value='param:pm'/>"
          "<Property name='scensim.knob.illumination' value='param:light'/>"
          "</Properties></FileHeader>")
TIME_OF_DAY = ("<GlobalAction><EnvironmentAction><Environment name='env'>"
               "<TimeOfDay animation='false' dateTime='2026-12-02T18:00:00'/>"
               "</Environment></EnvironmentAction></GlobalAction>")


def cs3_like(d, extra_header=""):
    p = scenario(d, params=PARAMS, init=TIME_OF_DAY)
    p.write_text(p.read_text().replace("<OpenSCENARIO>", HEADER, 1)
                 .replace("</Properties></FileHeader>", extra_header + "</Properties></FileHeader>", 1))
    return p


class EgoTruth(unittest.TestCase):
    def test_the_egos_inputs_are_played_back_by_name(self):
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(cs3_like(d), ego="truth")
        self.assertTrue(v.compiles, v.refusals)
        self.assertEqual(v.conditions, [])
        got = {x["binding"] for x in v.played_back}
        self.assertEqual(got, {"scensim.pilot_map", "knob illumination", "TimeOfDay",
                               "pilot.gain"})
        self.assertTrue(all(x["at"].startswith("/OpenSCENARIO") and x["why"]
                            for x in v.played_back), v.played_back)
        self.assertNotIn(subset.PILOT_PARAM, v.notes)

    def test_a_policy_compile_is_unchanged(self):
        """Refused, conditional or a policy input as before: the pilot's map variant is
        refused, illumination and TimeOfDay need a slot camera, pilot.* go to the policy."""
        with tempfile.TemporaryDirectory() as d:
            p = cs3_like(d)
            for ego in ("policy", "seats"):
                v = subset.check(p, ego=ego)
                self.assertEqual(v.played_back, [], ego)
                self.assertTrue(any(r["construct"].startswith("the pilot's map variant")
                                    and r["class"] == subset.SEATS for r in v.refusals), ego)
            v = subset.check(p)
        self.assertTrue(any(c.startswith("world knob illumination (bound to param:light)")
                            for c in v.conditions), v.conditions)
        self.assertTrue(any(c.startswith("TimeOfDay: a slot camera") for c in v.conditions),
                        v.conditions)
        self.assertIn(subset.PILOT_PARAM, v.notes)

    def test_a_world_knob_stays_the_worlds(self):
        """The works layout (issue 245) and any other world knob are not the ego's inputs."""
        works = "<Property name='scensim.knob.works' value='param:closure'/>"
        with tempfile.TemporaryDirectory() as d:
            p = cs3_like(d, extra_header=works)
            p.write_text(p.read_text().replace(
                "<ParameterDeclarations>", "<ParameterDeclarations><ParameterDeclaration "
                "name='closure' parameterType='string' value='closed'/>", 1))
            v = subset.check(p, ego="truth")
        self.assertTrue(any(c.startswith("world knob works") for c in v.conditions), v.conditions)
        self.assertNotIn("knob works", {x["binding"] for x in v.played_back})

    def test_a_world_dot_knob_parameter_is_played_back_too(self):
        params = "<ParameterDeclaration name='world.illumination' parameterType='string' value='day'/>"
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(scenario(d, params=params), ego="truth")
        self.assertEqual([x["binding"] for x in v.played_back], ["knob illumination"])
        self.assertEqual(v.conditions, [])

    def test_the_mode_is_named(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(subset.SubsetError, "policy, seats or truth"):
                subset.check(scenario(d), ego="replay")


if __name__ == "__main__":
    unittest.main()
