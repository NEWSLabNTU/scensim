"""Roadmap 092 K7, the exact P(cell) (sample-record.md section 9, 139's review 2026-12-02): the
sampler writes `cell_mass`, the base's exact probability of the record's cell, on a record drawn
with `normaliser` 1, or null with the first failing rule named; the coverage report then prints
the conditional P(failure | cell) = the plain joint / the mass beside the joint.

Expectations are worked by hand from the distributions (Phi the standard normal CDF)."""
import json
import math
import shutil
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import Sampler, check, record_id  # noqa: E402
from scensim_sampler import coverage as cov  # noqa: E402

CASES = Path(__file__).resolve().parents[1] / "examples" / "cases"
Z = 1.959963984540054
COND = "P(failure | cell) under the base (sample-record.md section 5)"
HEADER = "model: 1\nheader: {name: m, dataset: d, version: '1', licence: CC-BY-4.0}\n"
BANDS = 'band: \'"low" if speed < 1 else ("mid" if speed < 2 else "high")\''
PROPOSAL = """proposal: 1
name: tail
base: m.yaml
variables:
  - {name: speed, normal: {mean: 2.5, sd: 1}}
"""


def phi(x):
    return 0.5 * (1 + math.erf(x / math.sqrt(2)))


class Mass(unittest.TestCase):
    """The sampler's cell_mass, by hand."""

    def setUp(self):
        self.d = Dir(cells="kind,light,band", fixed="")

    def tearDown(self):
        self.d.close()

    def sampler(self, variables, derived=BANDS, extra="", proposal=PROPOSAL, scenario="s.xosc",
                **kw):
        self.d.write("m.yaml", HEADER + "variables:\n" + variables
                     + (f"derived: {{{derived}}}\n" if derived else "") + extra)
        q = self.d.write("q.yaml", proposal) if proposal else None
        return Sampler.from_file(self.d.path / scenario, model=self.d.path / "m.yaml",
                                 proposal=q, **kw)

    CATS = ("  - {name: kind, categorical: {car: 0.3, truck: 0.7}}\n"
            "  - {name: light, categorical: {day: 0.6, night: 0.4}}\n")

    def assert_null(self, s, cell, *words):
        m, why = s.cell_mass(cell)
        self.assertIsNone(m)
        for w in words:
            self.assertIn(w, why)

    def test_independent_categoricals_and_a_normal_interval(self):
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}}\n")
        m, why = s.cell_mass({"kind": "car", "light": "night", "band": "mid"})
        self.assertIsNone(why)
        self.assertAlmostEqual(m, 0.3 * 0.4 * (phi(2) - phi(1)), places=12)
        self.assertAlmostEqual(s.cell_mass({"kind": "truck", "light": "day", "band": "low"})[0],
                               0.7 * 0.6 * phi(1), places=12)

    def test_records_carry_their_own_cells_mass(self):
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}}\n")
        b = s.draw(n=50, seed=4)
        self.assertEqual(b.normaliser, 1)
        for r in b.records:
            self.assertAlmostEqual(r["cell_mass"], s.cell_mass(r["cell"])[0], places=12)
            self.assertEqual(check(r), [])

    def test_a_uniform_interval(self):
        s = self.sampler(self.CATS + "  - {name: speed, uniform: {low: 0, high: 10}}\n",
                         derived="band: '\"low\" if speed < 2.5 else \"high\"'",
                         proposal=PROPOSAL.replace("normal: {mean: 2.5, sd: 1}",
                                                   "uniform: {low: 0, high: 10}"))
        self.assertAlmostEqual(s.cell_mass({"kind": "car", "light": "day", "band": "low"})[0],
                               0.3 * 0.6 * 0.25, places=12)

    def test_an_interval_within_the_variables_own_range(self):
        # range [-1, 1.5]: mid = [1, 2) clipped to [1, 1.5], over the range's own mass
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}, "
                                     "range: [-1, 1.5]}\n",
                         proposal=PROPOSAL.replace("{mean: 2.5, sd: 1}}",
                                                   "{mean: 1, sd: 1}, range: [-1, 1.5]}"))
        m = s.cell_mass({"kind": "car", "light": "day", "band": "mid"})[0]
        self.assertAlmostEqual(m, 0.3 * 0.6 * (phi(1.5) - phi(1)) / (phi(1.5) - phi(-1)),
                               places=12)
        # high = [2, inf) lies outside the range: the base never draws that cell
        self.assert_null(s, {"kind": "car", "light": "day", "band": "high"}, "no mass")

    def test_a_lognormal_interval(self):
        # mean 2, sd 0.5 of the distribution itself: s2 = ln(1 + (0.5/2)^2), mu = ln 2 - s2/2
        s2 = math.log(1 + 0.0625)
        mu, sg = math.log(2) - s2 / 2, math.sqrt(s2)
        s = self.sampler(self.CATS + "  - {name: speed, lognormal: {mean: 2, sd: 0.5}}\n",
                         proposal=PROPOSAL.replace("normal: {mean: 2.5, sd: 1}",
                                                   "lognormal: {mean: 2.5, sd: 0.5}"))
        want = phi((math.log(2) - mu) / sg) - phi((math.log(1) - mu) / sg)
        self.assertAlmostEqual(s.cell_mass({"kind": "car", "light": "day", "band": "mid"})[0],
                               0.3 * 0.6 * want, places=12)

    def test_a_histogram_interval(self):
        # bins [0, 1) and [1, 3), weight 1 each: P(x < 2) = 0.5 + 0.5 (1 / 2) = 0.75
        s = self.sampler(self.CATS + "  - {name: speed, histogram: [[0, 1, 1], [1, 3, 1]]}\n",
                         derived="band: '\"low\" if speed < 2 else \"high\"'",
                         proposal=PROPOSAL.replace("normal: {mean: 2.5, sd: 1}",
                                                   "histogram: [[0, 1, 1], [1, 3, 3]]"))
        self.assertAlmostEqual(s.cell_mass({"kind": "truck", "light": "night", "band": "low"})[0],
                               0.7 * 0.4 * 0.75, places=12)

    def test_a_given_chain_is_enumerated(self):
        variables = ("  - {name: kind, categorical: {car: 0.3, truck: 0.7}}\n"
                     "  - name: light\n    given: kind\n    cases:\n"
                     "      car: {categorical: {day: 0.9, night: 0.1}}\n"
                     "      truck: {categorical: {day: 0.5, night: 0.5}}\n"
                     "  - {name: speed, normal: {mean: 0, sd: 1}}\n")
        s = self.sampler(variables)
        self.assertAlmostEqual(s.cell_mass({"kind": "car", "light": "night", "band": "low"})[0],
                               0.3 * 0.1 * phi(1), places=12)
        self.assertAlmostEqual(s.cell_mass({"kind": "truck", "light": "night", "band": "low"})[0],
                               0.7 * 0.5 * phi(1), places=12)

    def test_two_attributes_reading_one_categorical_are_not_a_product(self):
        # a and b both read kind: P(a = big, b = heavy) = P(truck) = 0.7, not 0.7 x 0.7; and
        # P(a = big, b = light) = 0, a cell the base never draws
        d2 = Dir(cells="a,b", fixed="")
        try:
            d2.write("m.yaml", HEADER + "variables:\n"
                     "  - {name: kind, categorical: {car: 0.3, truck: 0.7}}\n"
                     "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
                     "derived: {a: '\"big\" if kind == \"truck\" else \"small\"', "
                     "b: '\"heavy\" if kind == \"truck\" else \"light\"'}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            self.assertAlmostEqual(s.cell_mass({"a": "big", "b": "heavy"})[0], 0.7, places=12)
            m, why = s.cell_mass({"a": "big", "b": "light"})
            self.assertIsNone(m)
            self.assertIn("no mass", why)
        finally:
            d2.close()

    def test_a_poisson_value(self):
        d2 = Dir(cells="lanes", fixed="")
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: lanes, poisson: {mean: 2}}\n"
                     "  - {name: speed, normal: {mean: 0, sd: 1}}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            self.assertAlmostEqual(s.cell_mass({"lanes": 3})[0], math.exp(-2) * 8 / 6,
                                   places=12)
        finally:
            d2.close()

    def lanes2(self, wants):
        """Two cell attributes on one Poisson(2) parameter: lanes itself and a knob bound to it."""
        d2 = Dir(cells="lanes,lane_knob",
                 fixed='<Property name="scensim.knob.lane_knob" value="param:lanes"/>')
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: lanes, poisson: {mean: 2}}\n"
                     "  - {name: speed, normal: {mean: 0, sd: 1}}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            return s.cell_mass({"lanes": wants[0], "lane_knob": wants[1]})
        finally:
            d2.close()

    def test_two_attributes_on_one_poisson_variable_are_one_factor(self):
        # 139's review of 8a71502a: P(lanes = 3) = e^-2 2^3 / 3!, not its square
        m, why = self.lanes2((3, 3))
        self.assertAlmostEqual(m, math.exp(-2) * 8 / 6, places=12)
        m, why = self.lanes2((3, 4))
        self.assertIsNone(m)
        self.assertIn("no mass", why)

    def test_a_derived_value_of_no_drawn_variable_is_fixed(self):
        # it reads only the scenario's parameters' defaults (kind's "car" is not drawn here):
        # mass 1 when the cell has its value, no mass otherwise
        d2 = Dir(cells="tag", fixed="")
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: speed, normal: {mean: 0, sd: 1}}\n"
                     "derived: {tag: '\"c\" if kind == \"car\" else \"t\"'}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            self.assertEqual(s.cell_mass({"tag": "c"}), (1.0, None))
            m, why = s.cell_mass({"tag": "t"})
            self.assertIsNone(m)
            self.assertIn("no mass", why)
        finally:
            d2.close()

    def test_numbers_match_whatever_their_formatting(self):
        # a gap drawn as 1.0 and a cell written "1" (or 1) are the same value
        d2 = Dir(cells="gap", fixed="")
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: gap, categorical: {1.0: 0.25, "
                     "2.0: 0.75}}\n  - {name: speed, normal: {mean: 0, sd: 1}}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            for want in ("1", 1, 1.0):
                self.assertAlmostEqual(s.cell_mass({"gap": want})[0], 0.25, places=12)
        finally:
            d2.close()

    # null, naming the first failing rule and the attribute

    def test_a_constraint_is_null(self):
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}}\n",
                         extra="constraints: [\"speed < 5\"]\n")
        self.assert_null(s, {"kind": "car", "light": "day", "band": "low"}, "constraint")

    def test_an_expression_on_two_variables_is_null(self):
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
                                     "  - {name: gap, normal: {mean: 1, sd: 1}}\n",
                         derived="band: '\"low\" if speed < gap else \"high\"'")
        self.assert_null(s, {"kind": "car", "light": "day", "band": "low"}, "band",
                         "cell expression form not exact")

    def test_thresholds_out_of_order_are_null(self):
        s = self.sampler(self.CATS + "  - {name: speed, normal: {mean: 0, sd: 1}}\n",
                         derived='band: \'"low" if speed < 2 else ("mid" if speed < 1 else '
                                 '"high")\'')
        self.assert_null(s, {"kind": "car", "light": "day", "band": "low"},
                         "cell expression form not exact")

    def test_a_continuous_parameter_as_an_attribute_is_null(self):
        d2 = Dir(cells="speed", fixed="")
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: speed, normal: {mean: 0, sd: 1}}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            m, why = s.cell_mass({"speed": 0.3})
            self.assertIsNone(m)
            self.assertIn("speed", why)
            self.assertIn("continuous", why)
        finally:
            d2.close()

    def test_a_mixture_group_is_null(self):
        variables = ("  - {name: kind, categorical: {car: 0.3, truck: 0.7}}\n"
                     "  - {name: light, categorical: {day: 0.6, night: 0.4}}\n"
                     "  - names: [speed, gap]\n    mixture:\n"
                     "      - {weight: 1.0, mean: [0, 5], cov: [[1, 0], [0, 1]]}\n")
        s = self.sampler(variables, proposal=None)
        self.assert_null(s, {"kind": "car", "light": "day", "band": "low"}, "band", "mixture")

    def test_a_parameter_reading_a_continuous_variable_is_null(self):
        variables = (self.CATS + "  - {name: gap, normal: {mean: 0, sd: 1}}\n"
                     "  - {name: speed, normal: {mean: \"gap\", sd: 1}}\n")
        s = self.sampler(variables)
        self.assert_null(s, {"kind": "car", "light": "day", "band": "low"}, "speed",
                         "continuous")

    def test_too_many_categorical_ancestors_is_null(self):
        # five parameters of 10 values each and wet of 2, read by one derived value: 2 x 10^5
        d2 = Dir(cells="many", fixed="")
        try:
            ten = lambda name, f: "  - {name: %s, categorical: {%s}}\n" % (  # noqa: E731
                name, ", ".join(f"{f(j)}: 0.1" for j in range(10)))
            d2.write("m.yaml", HEADER + "variables:\n" + ten("kind", lambda j: f"k{j}")
                     + ten("surface", lambda j: f"k{j}") + ten("light", lambda j: f"l{j}")
                     + ten("lanes", lambda j: j) + ten("gap", lambda j: float(j))
                     + "  - {name: wet, categorical: {true: 0.5, false: 0.5}}\n"
                     "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
                     "derived: {many: '\"x\" if kind == surface and light != lanes and "
                     "gap >= 0 and wet else \"y\"'}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml")
            m, why = s.cell_mass({"many": "x"})
            self.assertIsNone(m)
            self.assertIn("too many categorical ancestors", why)
        finally:
            d2.close()

    def test_an_anchor_bound_attribute_is_null(self):
        d2 = Dir(cells="lanes", fixed='<Property name="scensim.anchor.lanes" value="a.lanelet"/>')
        try:
            d2.write("m.yaml", HEADER + "variables:\n  - {name: speed, normal: {mean: 0, sd: 1}}\n")
            d2.write("q.yaml", PROPOSAL)
            s = Sampler.from_file(d2.path / "s.xosc", model=d2.path / "m.yaml",
                                  proposal=d2.path / "q.yaml",
                                  anchors={"a": {"kind": "lane", "lanelet": 5}})
            m, why = s.cell_mass({"lanes": 5})
            self.assertIsNone(m)
            self.assertIn("anchor", why)
        finally:
            d2.close()


class Record(unittest.TestCase):
    def setUp(self):
        self.d = Dir(cells="kind,light,band", fixed="")
        self.d.write("m.yaml", HEADER + "variables:\n" + Mass.CATS
                     + "  - {name: speed, normal: {mean: 0, sd: 1}}\n" + f"derived: {{{BANDS}}}\n")
        self.d.write("q.yaml", PROPOSAL)

    def tearDown(self):
        self.d.close()

    def test_only_a_normalised_draw_carries_it_and_it_is_not_in_the_identity(self):
        b = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml",
                              proposal=self.d.path / "q.yaml").draw(n=3, seed=1)
        r = b.records[0]
        self.assertIn("cell_mass", r)
        self.assertEqual(record_id(r), record_id({k: v for k, v in r.items() if k != "cell_mass"}))
        base = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml").draw(
            n=3, seed=1)
        self.assertNotIn("cell_mass", base.records[0])

    def test_the_checker_takes_a_mass_in_0_1_or_null(self):
        r = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml",
                              proposal=self.d.path / "q.yaml").draw(n=1, seed=1).records[0]
        for bad in (0, 1.5, -0.1, True, "0.3"):
            self.assertTrue(any("cell_mass" in p for p in check(dict(r, cell_mass=bad))), bad)
        self.assertEqual(check(dict(r, cell_mass=None)), [])
        self.assertEqual(check({k: v for k, v in r.items() if k != "cell_mass"}), [])


def rec(log_weight, cell, mass):
    r = {"category": "R2.walker_crossing.dart_out", "cell": {"surface": cell},
         "proposal": {"id": "q", "sha256": "0" * 64}, "base": {"id": "m.yaml", "sha256": "1" * 64},
         "log_weight": log_weight, "weight": math.exp(log_weight), "normaliser": 1}
    if mass != "absent":
        r["cell_mass"] = mass
    return r


def out(failed, run):
    return {"failed": failed, "contact": False, "error": False, "seeds_not_applied": False,
            "run": run}


class Report(unittest.TestCase):
    def rows(self, items):
        return {r["cell"]["surface"]: r for r in cov.report(items)["layer3"]}

    def hand(self, m1=0.5, m2=0.5):
        # 139's case: base P(c1) = 0.5, proposal 0.875; 7 in c1 (w 4/7), 1 in c2 (w 4); f = 1
        return ([(rec(math.log(4 / 7), "c1", m1), out(True, str(i))) for i in range(7)]
                + [(rec(math.log(4.0), "c2", m2), out(True, "8"))])

    def test_the_conditional_is_the_joint_over_the_mass(self):
        r = self.rows(self.hand())
        for c in ("c1", "c2"):
            k = r[c]["conditional"]
            self.assertEqual(k["estimand"], COND)
            self.assertAlmostEqual(k["rate"], r[c]["rate"] / 0.5, places=12)
            self.assertAlmostEqual(k["rate"], 1.0, places=12)
            self.assertAlmostEqual(k["mass"], 0.5, places=12)

    def test_its_interval_is_the_joints_over_the_mass_clipped_at_1(self):
        r = self.rows(self.hand())
        lo, hi = r["c1"]["interval"]
        k = r["c1"]["conditional"]
        self.assertAlmostEqual(k["interval"][0], lo / 0.5, places=12)
        self.assertEqual(k["interval"][1], 1.0)          # (0.5 + 1.96/14) / 0.5 > 1
        self.assertIn("clipped at 1", k["interval_method"])

    def test_no_mass_on_one_record_gives_no_conditional_and_says_why(self):
        items = self.hand()
        items[0] = (rec(math.log(4 / 7), "c1", None), items[0][1])
        items[-1] = (rec(math.log(4.0), "c2", "absent"), items[-1][1])
        r = self.rows(items)
        for c in ("c1", "c2"):
            self.assertNotIn("conditional", r[c])
            self.assertIn("cell_mass", r[c]["conditional_note"])

    def test_two_masses_in_one_cell_are_refused_naming_it(self):
        items = self.hand()
        items[0] = (rec(math.log(4 / 7), "c1", 0.4), items[0][1])
        with self.assertRaisesRegex(cov.CoverageError, "c1"):
            cov.report(items)

    def test_issue_232s_simulation_recovers_the_conditional(self):
        """q(c) 0.8 against the base's 0.3: joint / mass recovers p = P(x > 2) in both cells,
        and agrees with the cell's self-normalised sum w f / sum w within their intervals (a
        sanity check, not an expectation source)."""
        rng = np.random.default_rng(2321)
        n = 20000
        x = rng.normal(2.5, 1.0, n)
        c = rng.random(n) < 0.8
        lw = (-0.5 * x ** 2) - (-0.5 * (x - 2.5) ** 2) + np.where(
            c, math.log(0.3 / 0.8), math.log(0.7 / 0.2))
        items = [(rec(float(w), "c" if ci else "not_c", 0.3 if ci else 0.7),
                  out(bool(xi > 2), str(i))) for i, (xi, ci, w) in enumerate(zip(x, c, lw))]
        p = 0.5 * math.erfc(2 / math.sqrt(2))
        r = self.rows(items)
        for cell in ("c", "not_c"):
            k = r[cell]["conditional"]
            self.assertLess(abs(k["rate"] - p), 0.15 * p, cell)
            m = np.array([ci == (cell == "c") for ci in c])
            w = np.exp(lw[m])
            sn = float((w * (x[m] > 2)).sum() / w.sum())
            self.assertLess(abs(sn - k["rate"]), 0.25 * p, cell)


if __name__ == "__main__":
    unittest.main()
