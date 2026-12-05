"""Scensim #53: a batch ego with no camera (`camera=False`, the batch's point mass) cannot see
the light. So the bindings whose only reader is a camera (the illumination knob, TimeOfDay) are
played back for it and named in the verdict, as for the ego played back from the seats truth
(issue 244), instead of needing a slot camera. An ego that may have a camera, the default, is
checked as before. Nothing else changes for a camera-less ego: the pilot's map variant is
still refused, pilot.* still go to the policy, and a world knob stays the world's."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from scensim_sampler import subset  # noqa: E402
from test_subset_ego_truth import cs3_like  # noqa: E402


class BlindEgo(unittest.TestCase):
    def test_the_camera_inputs_are_played_back_for_a_camera_less_ego(self):
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(cs3_like(d), camera=False)
        self.assertFalse(any(c.startswith("world knob illumination") or c.startswith("TimeOfDay")
                             for c in v.conditions), v.conditions)
        got = {x["binding"]: x for x in v.played_back}
        self.assertEqual(set(got), {"knob illumination", "TimeOfDay"})
        for x in got.values():
            self.assertTrue(x["at"].startswith("/OpenSCENARIO"), x)
            self.assertIn("no camera", x["why"])

    def test_the_rest_is_unchanged_for_a_camera_less_ego(self):
        """The pilot's map variant is refused, pilot.* go to the policy, a world knob such as
        a works layout keeps its condition: none of them is a camera's input."""
        works = "<Property name='scensim.knob.works' value='param:closure'/>"
        with tempfile.TemporaryDirectory() as d:
            p = cs3_like(d, extra_header=works)
            p.write_text(p.read_text().replace(
                "<ParameterDeclarations>", "<ParameterDeclarations><ParameterDeclaration "
                "name='closure' parameterType='string' value='closed'/>", 1))
            v = subset.check(p, camera=False)
        self.assertTrue(any(r["construct"].startswith("the pilot's map variant")
                            and r["class"] == subset.SEATS for r in v.refusals), v.refusals)
        self.assertIn(subset.PILOT_PARAM, v.notes)
        self.assertTrue(any(c.startswith("world knob works") for c in v.conditions), v.conditions)
        self.assertNotIn("knob works", {x["binding"] for x in v.played_back})

    def test_an_ego_that_may_have_a_camera_is_checked_as_before(self):
        with tempfile.TemporaryDirectory() as d:
            p = cs3_like(d)
            for v in (subset.check(p), subset.check(p, camera=True)):
                self.assertEqual(v.played_back, [])
                self.assertTrue(any(c.startswith("world knob illumination (bound to param:light)")
                                    for c in v.conditions), v.conditions)
                self.assertTrue(any(c.startswith("TimeOfDay: a slot camera")
                                    for c in v.conditions), v.conditions)

    def test_camera_false_is_for_a_batch_ego(self):
        """A seats ego is an autopilot with its own sensors: `camera=False` says nothing of it."""
        with tempfile.TemporaryDirectory() as d:
            p = cs3_like(d)
            with self.assertRaises(subset.SubsetError):
                subset.check(p, ego="seats", camera=False)


if __name__ == "__main__":
    unittest.main()
