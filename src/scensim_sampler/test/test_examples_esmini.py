"""092 E1c (the user's ruling, 2026-12-08): the sampler driving a simulator scensim does not
wrap, esmini, the OpenSCENARIO reference player (docs/tutorials/12-another-simulator.md).

The example's files are in src/scensim_examples/sampling/esmini/: the scenario (a lead car
brakes; the ego's emergency brake is in the storyboard), its distribution, a straight road and
the user's runner, run_esmini.py, which imports nothing from scensim.

- A record runs as a one-set deterministic ParameterValueDistribution naming the untouched
  scenario file (`--param_dist`), so the record's scenario sha256 names the file esmini played.
- The score is the closest bumper-to-bumper gap, from esmini's CSV log.
- The storyboard's TimeToCollisionCondition reads esmini's true positions: every row carries
  the debug mark `aeb_storyboard_truth` (133), and coverage of the rows is a debug report
  (issue 259).

Always run (CPU, no esmini): the files, the draw, the runner's pieces on a recorded esmini CSV
(test/data/esmini_lead_brake.csv: the scenario at its declared values, frames around the
closest approach). With ESMINI_BIN set, the whole loop runs."""
import importlib.util
import json
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
ESMINI_DIR = SRC / "scensim_examples" / "sampling" / "esmini"
sys.path.insert(0, str(HERE.parent))

from scensim_sampler import Sampler, check  # noqa: E402

MARK = "aeb_storyboard_truth"


def runner():
    spec = importlib.util.spec_from_file_location("run_esmini", ESMINI_DIR / "run_esmini.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def draw(n=50):
    return Sampler.from_file(ESMINI_DIR / "lead_brake_dist.xosc").draw(n=n, seed=12).records


class TheFiles(unittest.TestCase):
    def test_the_draw_passes_the_check(self):
        recs = draw()
        self.assertEqual(len(recs), 50)
        from scensim_sampler.xosc import Scenario
        sc = Scenario(ESMINI_DIR / "lead_brake.xosc")
        for r in recs:
            self.assertEqual(check(r, scenario=sc), [], r["id"])
        self.assertEqual({r["category"] for r in recs}, {"R1.rear_end.lead_brakes"})

    def test_the_runner_imports_nothing_from_scensim(self):
        import ast
        tree = ast.parse((ESMINI_DIR / "run_esmini.py").read_text())
        names = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
        names += [n.module or "" for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        self.assertTrue(names)
        self.assertEqual([x for x in names if x.split(".")[0].startswith("scensim")], [])

    def test_the_road_is_its_script_s(self):
        mk = importlib.util.spec_from_file_location("make_road", ESMINI_DIR / "make_road.py")
        m = importlib.util.module_from_spec(mk)
        mk.loader.exec_module(m)
        self.assertEqual(m.xodr(), (ESMINI_DIR / "straight.xodr").read_text())


class TheRunner(unittest.TestCase):
    def test_a_record_is_one_deterministic_set_naming_the_scenario(self):
        rec = draw(1)[0]
        root = ET.fromstring(runner().distribution_xml(rec, "lead_brake.xosc"))
        self.assertEqual(root.find(".//ScenarioFile").get("filepath"), "lead_brake.xosc")
        got = {a.get("parameterRef"): a.get("value")
               for a in root.iter("ParameterAssignment")}
        self.assertEqual(got, {k: repr(v) for k, v in rec["values"].items()})
        self.assertEqual(len(list(root.iter("ParameterValueSet"))), 1)

    def test_the_closest_gap_from_esmini_s_log(self):
        gap, t = runner().closest_gap(HERE / "data" / "esmini_lead_brake.csv")
        self.assertAlmostEqual(gap, -2.9275, places=9)
        self.assertAlmostEqual(t, 5.85, places=9)

    def test_a_row_carries_the_mark_and_fails_at_contact(self):
        R = runner()
        rec = draw(1)[0]
        for gap, failed in ((0.4, False), (0.0, True), (-2.9, True)):
            o = R.row(rec, gap)["outcome"]
            self.assertEqual((o["score"], o["failed"], o["error"], o["debug"]),
                             (gap, failed, False, [MARK]))
        self.assertIs(R.row(rec, gap)["record"], rec)

    def test_an_error_row_has_no_score(self):
        o = runner().error_row(draw(1)[0], "esmini exited 1")["outcome"]
        self.assertEqual((o["score"], o["failed"], o["error"], o["debug"]),
                         (None, False, True, [MARK]))
        self.assertEqual(o["why"], "esmini exited 1")

    def test_a_changed_scenario_is_refused(self):
        rec = dict(draw(1)[0])
        rec["scenario"] = {**rec["scenario"], "sha256": "0" * 64}
        why = runner().scenario_problem(rec, ESMINI_DIR)
        self.assertIn("sha256", why)
        self.assertIsNone(runner().scenario_problem(draw(1)[0], ESMINI_DIR))

    def test_coverage_of_the_rows_is_a_debug_report(self):
        from scensim_sampler import coverage as cov
        R = runner()
        rows = [R.row(r, 1.0 - i) for i, r in enumerate(draw(4))]
        f = Path(tempfile.mkdtemp()) / "rows.jsonl"
        f.write_text("".join(json.dumps(x) + "\n" for x in rows))
        rep = cov.report(cov.outcomes_from_jsonl(f))
        self.assertEqual((rep["debug"], rep["debug_options"]), (True, [MARK]))


@unittest.skipUnless(os.environ.get("ESMINI_BIN"), "ESMINI_BIN is not set (esmini not installed)")
class TheWholeLoop(unittest.TestCase):
    def test_twenty_records_and_a_rerun(self):
        R = runner()
        recs = draw(20)
        work = Path(tempfile.mkdtemp())
        rows = [R.run_record(r, ESMINI_DIR, work / f"r{i}", os.environ["ESMINI_BIN"])
                for i, r in enumerate(recs)]
        self.assertEqual([x["record"]["id"] for x in rows], [r["id"] for r in recs])
        self.assertTrue(all(not x["outcome"]["error"] for x in rows), rows)
        again = R.run_record(recs[3], ESMINI_DIR, work / "again", os.environ["ESMINI_BIN"])
        self.assertEqual(again["outcome"]["score"], rows[3]["outcome"]["score"])


if __name__ == "__main__":
    unittest.main()
