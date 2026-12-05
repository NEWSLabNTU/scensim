"""Issue 162: a search whose level does not move stops as stalled, and a search that did not
converge presents no rate.

The level ties when it is within 1e-9 of the one before (the elite stays s <= gamma). A level
unmoved for 5 generations stops the search, "stalled at level gamma", and the fresh stage is
drawn as for the cap. Each fresh stage reports its failures' mean weight. A search stopped by
the cap or a stall, or whose failures' mean weight is at least 1 (its proposal finds failures no
more often than the base), is not converged: its report gives no rate, only the fresh stage's
estimate as a diagnostic, and offers a plain Monte Carlo fallback (`search next <dir> --fallback
mc N`), whose rate it then gives with an exact interval."""
import io
import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import search as S  # noqa: E402
from test_search import TAIL_MODEL, records, run, spec, tail_score  # noqa: E402


def plateau(until=None):
    """K11's van: every run that does not fail scores the same level, up to float noise (1e-12),
    so the elite carries nothing about failure. With `until`, generations from `until` on score
    by the tail instead, so the level leaves the plateau there."""
    def score(r):
        if until is not None and r["search"]["generation"] >= until:
            return tail_score(r)
        if tail_score(r) <= 0:
            return -1.0
        return 0.5 + 1e-12 * math.sin(1e3 * r["values"]["speed"])
    return score


def levels(st):
    return [g.get("level") for g in st["generations"] if g["stage"] == "cross_entropy"]


class Stall(unittest.TestCase):
    def test_a_plateau_stalls_after_5_unmoved_generations(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(7), plateau())
        d.close()
        lv = levels(st)
        self.assertEqual(len(lv), 6, lv)        # g0, then g1..g5 unmoved: the fresh stage is g6
        self.assertTrue(all(abs(x - lv[0]) <= 1e-9 for x in lv), lv)
        self.assertTrue(st["stop"].startswith("stalled at level 0.5"), st["stop"])
        self.assertIn("5 generations", st["stop"])
        self.assertEqual(st["generations"][-1]["stage"], "fresh")
        self.assertEqual(st["generations"][-1]["generation"], 6)

    def test_4_unmoved_generations_do_not_stall(self):
        """K11e held its level from g3 to g7, four unmoved generations, and reached the
        threshold at g8: 5 is the stall so that it passes."""
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(7), plateau(until=5))
        d.close()
        self.assertEqual(st["stop"], "the level reached the threshold", levels(st))

    def test_a_level_that_moves_by_more_than_1e_9_is_not_a_tie(self):
        self.assertFalse(S.unmoved([0.5, 0.5 + 2e-9, 0.5, 0.5, 0.5, 0.5]))
        self.assertTrue(S.unmoved([0.5, 0.5 + 5e-10, 0.5, 0.5, 0.5, 0.5 - 5e-10]))
        self.assertFalse(S.unmoved([0.5, 0.5, 0.5, 0.5, 0.5]))      # 4 unmoved


class Convergence(unittest.TestCase):
    def test_the_reasons(self):
        ok = {"failures": 225, "failure_mean_weight": 0.066}
        self.assertIsNone(S.not_converged("the level reached the threshold", ok))
        self.assertIsNone(S.not_converged("the level reached the threshold",
                                          {"failures": 0, "failure_mean_weight": None}))
        r = S.not_converged("the level reached the threshold",
                            {"failures": 4, "failure_mean_weight": 1.54})
        self.assertIn("mean weight 1.54", r)
        self.assertIn("no more often than the base", r)
        self.assertIn("the generation cap (20)", S.not_converged("the generation cap (20)", ok))
        self.assertIn("stalled", S.not_converged("stalled at level 0.5 (unmoved for 5 "
                                                 "generations)", ok))

    def test_the_estimate_carries_the_failures_mean_weight(self):
        e = S.plain_estimate([0.0, math.log(2.0), math.log(0.5), 0.0], 1.0,
                             [True, True, False, False], 0.0, cap=10.0)
        self.assertAlmostEqual(e["failure_mean_weight"], 1.5)
        e = S.plain_estimate([0.0, 0.0], 1.0, [False, False], 0.0, cap=10.0)
        self.assertIsNone(e["failure_mean_weight"])


class Report(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = Dir()
        cls.d.write("m.yaml", TAIL_MODEL)
        cls.out, cls.st = run(cls.d, spec(7), plateau())

    @classmethod
    def tearDownClass(cls):
        cls.d.close()

    def test_a_stalled_search_presents_no_rate(self):
        rep = S.report(self.out)
        self.assertFalse(rep["converged"])
        self.assertIn("stalled", rep["not_converged"])
        self.assertIsNone(rep["estimate"])
        self.assertIsNotNone(rep["diagnostic_estimate"])
        self.assertIn("failure_mean_weight", rep["diagnostic_estimate"])
        buf = io.StringIO()
        S.print_report(rep, buf)
        text = buf.getvalue()
        self.assertIn("not converged", text)
        self.assertIn("diagnostic", text)
        self.assertIn("--fallback mc", text)
        self.assertNotRegex(text, r"failures \d+ of \d+: rate")   # no rate line

    def test_a_converged_search_presents_its_rate(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(1), tail_score)
        rep = S.report(out)
        d.close()
        self.assertTrue(rep["converged"])
        self.assertIsNone(rep["not_converged"])
        self.assertEqual(rep["estimate"]["p"], st["estimate"]["p"])
        self.assertLess(rep["estimate"]["failure_mean_weight"], 1.0)


class Fallback(unittest.TestCase):
    def test_the_plain_monte_carlo_fallback_gives_the_rate(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(7), plateau())
        st = S.next_step(out, None, fallback=("mc", 3000))
        g = st["generations"][-1]
        self.assertEqual((g["stage"], st["phase"]), ("fallback_mc", "fallback"))
        recs = records(out / g["records"])
        self.assertEqual(len(recs), 3000)
        self.assertTrue(all(r["log_weight"] == 0.0 and r.get("proposal") is None for r in recs))
        o = out / "fallback.out"
        # a wide failure set, so that the count is not 0
        o.write_text("".join(json.dumps({"record": r["id"], "outcome": {
            "score": 2.0 - (r["values"]["speed"] + r["values"]["gap"])}}) + "\n" for r in recs))
        st = S.next_step(out, o)
        self.assertEqual(st["phase"], "done")
        rep = S.report(out)
        d.close()
        k = sum(2.0 - (r["values"]["speed"] + r["values"]["gap"]) <= 0 for r in recs)
        e = rep["estimate"]
        self.assertEqual((e["failures"], e["n"]), (k, 3000))
        self.assertEqual(e["p"], k / 3000)
        self.assertTrue(e["interval_exact"])
        self.assertIn("plain Monte Carlo", e["interval_method"])
        lo, hi = S.clopper_pearson(k, 3000, 0.025)
        self.assertEqual(e["interval"], [lo, hi])
        self.assertFalse(rep["converged"])            # the search did not; the rate is the MC's
        self.assertIsNotNone(rep["diagnostic_estimate"])

    def test_a_fallback_is_refused_before_the_end_and_for_a_converged_search(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(1), tail_score, until_done=False)
        with self.assertRaisesRegex(S.SearchError, "not done"):
            S.next_step(out, None, fallback=("mc", 100))
        out, st = run(d, spec(1), tail_score, name="run2")
        with self.assertRaisesRegex(S.SearchError, "converged"):
            S.next_step(out, None, fallback=("mc", 100))
        d.close()


class Explore(unittest.TestCase):
    def test_an_explore_cell_whose_search_stalled_has_no_conditional(self):
        import test_explore as TX
        from scensim_sampler import explore as X
        d = TX.write_dir()
        out, st = TX.explore(d, steps=21, score=lambda r: 0.5 + 1e-12 * math.sin(
            1e3 * r["values"]["speed"]))
        rep = X.report(out)
        d.close()
        done = [c for c in rep["cells"] if c["search"] and c["search"]["phase"] == "done"]
        self.assertTrue(done, [c["search"] for c in rep["cells"]])
        for c in done:
            self.assertFalse(c["search"]["converged"])
            self.assertIn("stalled", c["search"]["not_converged"])
            self.assertIsNone(c["conditional"])
            self.assertIsNotNone(c["search"]["diagnostic_estimate"])
            self.assertIn("did not converge", c["joint_why"])
            self.assertIn("--fallback mc", c["joint_why"])


class Cli(unittest.TestCase):
    def test_next_takes_the_fallback_or_outcomes_and_report_says_not_converged(self):
        from contextlib import redirect_stdout
        from scensim_sampler.cli import main
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(7, n=200), plateau())
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertEqual(main(["search", "report", str(out)]), 0)
        self.assertIn("not converged", buf.getvalue())
        with self.assertRaises(SystemExit):
            main(["search", "next", str(out)])
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertEqual(main(["search", "next", str(out), "--fallback", "mc", "50"]), 0)
        self.assertIn("fallback.jsonl", buf.getvalue())
        recs = records(out / "fallback.jsonl")
        o = out / "fb.out"
        o.write_text("".join(json.dumps({"record": r["id"], "outcome": {"score": 1.0}}) + "\n"
                             for r in recs))
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertEqual(main(["search", "next", str(out), "--outcomes", str(o)]), 0)
        d.close()
        self.assertIn("the plain Monte Carlo fallback: failures 0 of 50", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
