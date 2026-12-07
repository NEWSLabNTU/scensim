"""Issue 234 (the user's ruling, 2026-12-07): a run whose pilot read any ground truth is never an
evaluation. A batch search's rows carry the run's debug options (search_run: aeb_ttc on the
walker's true box until scensim issue 225). The search still steers on them, but its report,
and an explore's, say so: `debug: true`, the options seen, and a banner first in the printed
report, so a reader one step on (confirm's --ranking, a claim) can refuse it."""
import io
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import explore as X, search as S  # noqa: E402
import test_explore as TX  # noqa: E402
from test_search import TAIL_MODEL, records, spec, tail_score  # noqa: E402

MARK = ["aeb_ttc_truth_debug"]


def search(d, debug_every=1):
    """A search to its end; every `debug_every`-th row marked debug (0: none)."""
    d.write("m.yaml", TAIL_MODEL)
    d.write("spec.yaml", spec(3, n=400))
    out = d.path / "run"
    st = S.init(d.path / "spec.yaml", out)
    while st["phase"] != "done":
        g = st["generations"][-1]
        o = out / f"{g['records']}.out"
        rows = []
        for k, r in enumerate(records(out / g["records"])):
            oc = {"score": tail_score(r)}
            if debug_every and k % debug_every == 0:
                oc["debug"] = MARK
            rows.append(json.dumps({"record": r["id"], "outcome": oc}) + "\n")
        o.write_text("".join(rows))
        st = S.next_step(out, o)
    return out


class TheSearchReport(unittest.TestCase):
    def setUp(self):
        self.d = Dir()

    def tearDown(self):
        self.d.close()

    def test_debug_rows_still_steer_and_the_report_says_debug(self):
        out = search(self.d)
        rep = S.report(out)
        self.assertIs(rep["debug"], True)
        self.assertEqual(rep["debug_options"], MARK)
        buf = io.StringIO()
        S.print_report(rep, buf)
        first = buf.getvalue().splitlines()[0]
        self.assertIn("DEBUG", first)
        self.assertIn("not an evaluation", first)

    def test_one_debug_row_makes_the_search_debug(self):
        rep = S.report(search(self.d, debug_every=97))
        self.assertIs(rep["debug"], True)

    def test_a_clean_search_says_nothing(self):
        rep = S.report(search(self.d, debug_every=0))
        self.assertNotIn("debug", rep)
        buf = io.StringIO()
        S.print_report(rep, buf)
        self.assertNotIn("DEBUG", buf.getvalue())


class TheExploreReport(unittest.TestCase):
    def setUp(self):
        self.d = TX.write_dir()

    def tearDown(self):
        self.d.close()

    def test_a_cell_on_debug_rows_makes_the_report_debug(self):
        def marked(out, st, **kw):
            p = TX.outcomes(out, st, **kw)
            rows = [json.loads(x) for x in p.read_text().splitlines() if x.strip()]
            for r in rows:
                r["outcome"]["debug"] = MARK
            p.write_text("".join(json.dumps(r) + "\n" for r in rows))
            return p
        self.d.write("explore.yaml", TX.spec(steps=4))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        while st["phase"] != "done":
            st = X.next_step(out, marked(out, st))
        rep = X.report(out, mass_draws=500)
        self.assertIs(rep["debug"], True)
        self.assertEqual(rep["debug_options"], MARK)

    def test_a_clean_explore_says_nothing(self):
        out, _ = TX.explore(self.d, steps=4)
        self.assertNotIn("debug", X.report(out, mass_draws=500))


if __name__ == "__main__":
    unittest.main()
