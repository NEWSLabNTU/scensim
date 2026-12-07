"""Issue 234: samples_to_pass (094's metric over eval_drift.py's checkpoints) keeps the
evaluator's debug marks. The drift task observes the car's true state (scensim issue 226), so
eval_drift.py writes `debug: [ego_state_truth_debug]`. Every line and the summary carry the marks,
so the P2 number is readable but no claim tool cites it (results.not_evaluable_doc)."""
import json
import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE.parent / "scripts" / "samples_to_pass.py"


def fake_eval(d, debug):
    """An evaluator that writes eval_drift.py's keys, every checkpoint passing."""
    p = Path(d) / "fake_eval.py"
    extra = f', "debug": {json.dumps(debug)}' if debug else ""
    p.write_text(textwrap.dedent(f"""
        import json, sys
        out = sys.argv[sys.argv.index("--out") + 1]
        json.dump({{"passed": True, "share_clean": 1.0, "slip_deg_median": 30.0,
                    "speed_mean": 2.0, "laps_median": 3.0{extra}}}, open(out, "w"))
    """))
    return p


def run(d, debug):
    run_path = Path(d) / "run"
    (run_path / "models").mkdir(parents=True)
    for it in (250, 500):
        (run_path / "models" / f"model_{it}.pt").write_text("")
    out = Path(d) / "stp"
    r = subprocess.run([sys.executable, str(SCRIPT), "--run-path", str(run_path), "--out",
                        str(out), "--eval", str(fake_eval(d, debug)), "--", sys.executable],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    lines = [json.loads(x) for x in Path(f"{out}.jsonl").read_text().splitlines() if x.strip()]
    return lines, json.loads(Path(f"{out}.json").read_text()), r.stdout


class TheMarksAreKept(unittest.TestCase):
    def test_a_debug_evaluation_marks_every_line_and_the_summary(self):
        with tempfile.TemporaryDirectory() as d:
            lines, summary, stdout = run(d, ["ego_state_truth_debug"])
        self.assertTrue(lines)
        for o in lines:
            self.assertEqual(o["debug"], ["ego_state_truth_debug"])
        self.assertEqual(summary["debug"], ["ego_state_truth_debug"])
        self.assertIn("DEBUG", stdout)

    def test_a_clean_evaluation_adds_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            lines, summary, stdout = run(d, None)
        self.assertTrue(all("debug" not in o for o in lines))
        self.assertNotIn("debug", summary)
        self.assertNotIn("DEBUG", stdout)


if __name__ == "__main__":
    unittest.main()
