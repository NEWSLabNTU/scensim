"""What a search's rate estimates (issue 311; sample-record.md sections 9 and 10, 092 K11).

`search.draw_stage` writes `search.normaliser` = Z_q / Z_base, Z_base the acceptance of the
search's base: the full base under the spec's knobs and constraints, never conditioned on the
cell. So weight x normaliser is the exact ratio base / q, and the fresh stage's plain
mean(w normaliser f) estimates the joint P(failure and cell) under the base. The two estimands
differ only for a cell of base mass below 1, and a search admits none for sure: it draws one
cell (draw_stage refuses more), and a knob cannot fix a drawn parameter (scensim #156), so a
cell bound to a variable the defensive mixture can move is refused. The closed-form case below
(a categorical cell variable, P(wet) = 0.3, the conditional 1 / 0.3 times the joint) is refused
so. A cell with fixed attributes has base mass 1, and there the joint is the conditional too;
one a drawn variable sets passes only if every draw happens to land in it, and the joint is
still what is estimated.

The label is for reporting only: search never counts toward a claim (the testing framework's
standing decision), and the claim path reads no search or coverage output."""
import io
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import coverage as C, search as S  # noqa: E402
from test_search import HEADER, TAIL_MODEL, records, run, spec, tail_score  # noqa: E402

WET_MODEL = ("model: 1\n" + HEADER + "variables:\n"
             "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
             "  - {name: gap, normal: {mean: 0, sd: 1}}\n"
             "  - {name: surface, categorical: {dry: 0.7, wet: 0.3}}\n")


class TheCellHasBaseMassOne(unittest.TestCase):
    def test_a_cell_drawn_with_mass_0_3_is_refused_as_more_than_one_cell(self):
        """The closed-form case: surface is the cell attribute and the base draws it, wet with
        P = 0.3. Searched or not, the mixture draws both values, and the search refuses the
        generation, so no search estimates a cell of mass 0.3."""
        for variables in ("[speed, gap]", "[speed, gap, surface]"):
            with self.subTest(variables=variables):
                d = Dir(cells="surface", fixed="")
                d.write("m.yaml", WET_MODEL)
                d.write("spec.yaml", spec(4, n=200, variables=variables))
                with self.assertRaisesRegex(S.SearchError, "a search is one cell"):
                    S.init(d.path / "spec.yaml", d.path / "r")
                d.close()


class TheRateIsLabelledTheJoint(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = Dir()
        cls.d.write("m.yaml", TAIL_MODEL)
        cls.out, cls.st = run(cls.d, spec(3, n=300), tail_score)

    @classmethod
    def tearDownClass(cls):
        cls.d.close()

    def test_the_search_report_names_its_estimand(self):
        rep = S.report(self.out)
        self.assertTrue(rep["converged"])
        self.assertEqual(rep["estimand"], C.JOINT)
        self.assertIn("P(failure | cell)", rep["estimand_note"])     # equal at base mass 1
        self.assertIn("not claim evidence", rep["estimand_note"])

    def test_the_printed_report_says_it(self):
        buf = io.StringIO()
        S.print_report(S.report(self.out), buf)
        self.assertIn("estimand: P(failure and cell)", buf.getvalue())

    def test_coverages_fresh_stage_row_names_its_estimand(self):
        fresh = self.st["generations"][-1]
        self.assertEqual(fresh["stage"], "fresh")
        items = [(r, {"failed": tail_score(r) <= 0, "contact": False, "error": False,
                      "seeds_not_applied": False, "run": r["id"]})
                 for r in records(self.out / fresh["records"])]
        (cell,) = C.report(items)["layer3"]
        self.assertEqual(cell["estimand"], C.JOINT)


class TheFallbacksRateToo(unittest.TestCase):
    def test_a_fallback_rate_is_labelled_the_joint(self):
        """The plain Monte Carlo fallback draws from the same base, so its k / n estimates the
        same quantity."""
        from test_search_stall import plateau
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, _ = run(d, spec(7), plateau())
        st = S.next_step(out, None, fallback=("mc", 500))
        recs = records(out / st["generations"][-1]["records"])
        o = out / "fallback.out"
        o.write_text("".join(json.dumps({"record": r["id"], "outcome": {
            "score": 2.0 - (r["values"]["speed"] + r["values"]["gap"])}}) + "\n" for r in recs))
        S.next_step(out, o)
        rep = S.report(out)
        d.close()
        self.assertFalse(rep["converged"])
        self.assertIsNotNone(rep["estimate"])
        self.assertEqual(rep["estimand"], C.JOINT)


if __name__ == "__main__":
    unittest.main()
