"""Issue 245: a knob whose testbench values are prop layouts (`{layout: <name>}` or nothing) is
the batch's when the ego is played back from the seats truth: its props are boxes the verdict
reads, placed per slot. Classified by the testbench's declaration, not by the knob's name;
without the testbench the knob is refused as before. Under a batched policy it is refused by
name: the props have no rigid body for the policy's car to meet, and nothing a sensor sees."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from scensim_sampler import subset  # noqa: E402
from test_subset import scenario  # noqa: E402

WORKS = "<Property name='scensim.knob.works' value='param:closure'/>"
CLOSURE = "<ParameterDeclaration name='closure' parameterType='string' value='closed'/>"
LAYOUT_KNOBS = {"works": {"values": {"none": None, "closed": {"layout": "west_street_closed"}},
                          "default": "none"}}


def with_works(d, knob=WORKS, param=CLOSURE):
    p = scenario(d, params=param)
    p.write_text(p.read_text().replace(
        "<OpenSCENARIO>", "<OpenSCENARIO><FileHeader><Properties>" + knob
        + "</Properties></FileHeader>", 1))
    return p


def about(v, knob="works"):
    """The verdict's lines about the knob: (class, reason) of each."""
    rows = [(r["class"], r.get("reason", "")) for r in v.refusals
            if f"world knob {knob}" in r["construct"]]
    rows += [(subset.CONDITIONAL, c) for c in v.conditions if c.startswith(f"world knob {knob}")]
    return rows


class LayoutKnob(unittest.TestCase):
    def test_a_layout_knob_from_truth_is_the_batchs(self):
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(with_works(d), ego="truth", world_knobs=LAYOUT_KNOBS)
        self.assertTrue(v.compiles, v.refusals)
        self.assertEqual(about(v), [])
        self.assertEqual(v.conditions, [])

    def test_classified_by_the_testbench_not_the_name(self):
        """Any knob name: a `cones` knob of layouts is the batch's too."""
        knobs = {"cones": LAYOUT_KNOBS["works"]}
        prop = "<Property name='scensim.knob.cones' value='param:closure'/>"
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(with_works(d, knob=prop), ego="truth", world_knobs=knobs)
        self.assertTrue(v.compiles, v.refusals)
        self.assertEqual(about(v, "cones"), [])

    def test_without_the_testbench_it_is_refused_as_before(self):
        with tempfile.TemporaryDirectory() as d:
            p = with_works(d)
            for kw in ({}, {"world_knobs": None}, {"world_knobs": {}}):
                v = subset.check(p, ego="truth", **kw)
                self.assertTrue(any(c.startswith("world knob works") for c in v.conditions),
                                (kw, v.conditions))

    def test_a_knob_with_any_other_value_keeps_its_class(self):
        """A zone set or a profile beside the layout: not a prop layout, refused as before."""
        mixed = {"works": {"values": {"none": None, "closed": {"layout": "x"},
                                      "wet": {"zones": "y"}}}}
        with tempfile.TemporaryDirectory() as d:
            v = subset.check(with_works(d), ego="truth", world_knobs=mixed)
        self.assertTrue(any(c.startswith("world knob works") for c in v.conditions),
                        v.conditions)

    def test_under_a_batched_policy_it_is_refused_by_name(self):
        """No rigid body for the policy's car to meet, nothing a sensor sees: run it on
        seats."""
        with tempfile.TemporaryDirectory() as d:
            p = with_works(d)
            for ego in ("policy", "seats"):
                v = subset.check(p, ego=ego, world_knobs=LAYOUT_KNOBS)
                self.assertFalse(v.compiles, ego)
                rows = about(v)
                self.assertEqual(len(rows), 1, (ego, rows))
                cls, reason = rows[0]
                self.assertEqual(cls, subset.SEATS, ego)
                for word in ("physical contact", "sensor", "issue 245"):
                    self.assertIn(word, reason, ego)

    def test_a_world_dot_parameter_of_layouts_is_the_batchs_too(self):
        param = "<ParameterDeclaration name='world.works' parameterType='string' value='closed'/>"
        with tempfile.TemporaryDirectory() as d:
            p = with_works(d, knob="", param=param)
            v = subset.check(p, ego="truth", world_knobs=LAYOUT_KNOBS)
            self.assertTrue(v.compiles, v.refusals)
            self.assertEqual(about(v), [])
            v = subset.check(p, ego="truth")
            self.assertTrue(any(c.startswith("world knob works") for c in v.conditions))


if __name__ == "__main__":
    unittest.main()
