"""Issue 202: scensim_sampler's copy of scensim.results.not_evaluable (the sampler does not
import scensim) answers as scensim's does on scensim's shared fixtures, and coverage refuses a
run whose simple pilot drove on the car's true pose."""
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from scensim_sampler import coverage as cov

DATA = Path(__file__).resolve().parents[2] / "scensim" / "test" / "data" / "not_evaluable"


class NotEvaluableCopy(unittest.TestCase):
    def test_the_copy_answers_as_scensims_fixtures_say(self):
        expected = json.loads((DATA / "expected.json").read_text())
        for name, want in expected.items():
            if not name.startswith("_"):
                self.assertEqual(cov.not_evaluable(DATA / name), want, name)

    def test_coverage_refuses_a_truth_fed_run(self):
        with tempfile.TemporaryDirectory() as t:
            shutil.copytree(DATA / "label", Path(t) / "label")
            (Path(t) / "label" / "sample.json").write_text('{"id": "r1"}\n')
            with self.assertRaises(cov.CoverageError) as e:
                cov.outcomes_from_runs([t])
            self.assertIn("coverage cites no run whose pilot drove on the car's true pose",
                          str(e.exception))
            self.assertIn(str(Path(t) / "label"), str(e.exception))


if __name__ == "__main__":
    unittest.main()
