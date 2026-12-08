"""092 K2.5 (the user's ruling, 2026-12-08): a search's stage on the batch, `scensim search run
<dir> --on batch`, beside the seats executor. The interim runner `scripts/search_run.py` is
retired into `scensim_batch.search_exec`; `scensim bench` keeps its design meaning (a
throughput benchmark, ml-training-interface.md section 5a).

- The stage is the search directory's current one, as on seats; its outcomes go to
  `<dir>/<stage>.out.jsonl` in the seats executor's row (record, run_dir, stream, host, seat,
  outcome), the outcome the batch's own; the batch's files to `<dir>/<stage>.batch/`.
- The scenario is the records' own (checked against its sha256), found from the project.
- Refused: a stage with its outcomes, a requirement the batch does not score (its score is the
  closest gap: no_contact at scale 1), a truth option outside `purpose: debug` (#204, #225), a
  batch option without `--on batch`.
- `--record ID --out DIR` reruns records of the search, anywhere in it, into DIR."""
import contextlib
import io
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
SAMPLING = SRC / "scensim_examples" / "sampling"
DEBUG = HERE / "data" / "batch_debug"
WORLD = SAMPLING / "straight_world.json"
sys.path.insert(0, str(HERE.parent))
for p in ("scensim_sampler", "sim_vehicle_ecu", "scensim"):
    sys.path.insert(0, str(SRC / p))

try:
    import torch  # noqa: F401
    import sim_vehicle_ecu  # noqa: F401
except ImportError:
    torch = None


def rows(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]


def search_dir(root, n):
    """Tutorial 9's search, N records, at generation 0; the scenario found in SAMPLING."""
    from scensim_sampler import search as S
    root = Path(root)
    y = (SAMPLING / "cs1_search.yaml").read_text().replace("n: 200", f"n: {n}")
    (root / "s.yaml").write_text(y.replace("model: ../../", f"model: {SRC}/"))
    shutil.copy(SAMPLING / "cs1_walker_search.xosc", root)
    S.init(root / "s.yaml", root / "search")
    return root / "search"


def search(*argv):
    """`scensim search ...`: (exit code, stdout, stderr)."""
    from scensim import search_seats
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stderr(err):
        rc = search_seats.main(list(map(str, argv)), out=out)
    return rc, out.getvalue(), err.getvalue()


BATCH = ("--on", "batch", "--world", WORLD, "--margin-k", "1.0")


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class AStageOnTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(tempfile.mkdtemp())
        cls.d = search_dir(cls.root, 8)
        cls.rc, cls.out, cls.err = search("run", cls.d, *BATCH, "--project", SAMPLING)
        cls.records = rows(cls.d / "g0.jsonl")

    def test_it_writes_the_stage_s_outcomes(self):
        self.assertEqual(self.rc, 0, self.err)
        self.assertIn(f"outcomes {self.d / 'g0.out.jsonl'}", self.out)

    def test_rows_are_the_seats_rows_in_the_stage_s_order(self):
        lines = rows(self.d / "g0.out.jsonl")
        self.assertEqual([x["record"] for x in lines], [r["id"] for r in self.records])
        for x in lines:
            self.assertEqual(set(x), {"record", "run_dir", "stream", "host", "seat", "outcome"})
            self.assertEqual((x["stream"], x["seat"]), ("search", None))

    def test_the_outcomes_are_the_executor_s(self):
        from scensim_batch import search_exec as E
        from scensim_batch.world_lanelet import LaneletWorld
        alone = self.root / "alone"
        E.run(self.records, SAMPLING / "cs1_walker_search.xosc", LaneletWorld.load(WORLD), alone,
              margin_k=1.0, project=SAMPLING, world_path=WORLD)
        self.assertEqual([x["outcome"] for x in rows(self.d / "g0.out.jsonl")],
                         [x["outcome"] for x in rows(alone / "outcomes.jsonl")])

    def test_the_batch_s_files_are_beside_the_stage(self):
        b = self.d / "g0.batch"
        self.assertTrue((b / "run.json").is_file())
        self.assertTrue((b / "outcomes.jsonl").is_file())

    def test_search_next_reads_them(self):
        from scensim_sampler import search as S
        st = S.next_step(self.d, self.d / "g0.out.jsonl")
        self.assertEqual(len(st["generations"]), 2)

    def test_a_stage_with_its_outcomes_is_refused(self):
        d = search_dir(Path(tempfile.mkdtemp()), 2)
        (d / "g0.out.jsonl").write_text("")
        rc, _, err = search("run", d, *BATCH, "--project", SAMPLING)
        self.assertEqual(rc, 3)
        self.assertIn("search next", err)

    def test_a_record_reruns_alone_to_the_same_score(self):
        rid = self.records[3]["id"]
        one = self.root / "one"
        rc, _, err = search("run", self.d, *BATCH, "--project", SAMPLING, "--record", rid,
                            "--out", one)
        self.assertEqual(rc, 0, err)
        (x,) = rows(one / "outcomes.jsonl")
        (y,) = [r for r in rows(self.d / "g0.out.jsonl") if r["record"] == rid]
        self.assertEqual(x["record"], rid)
        self.assertEqual(x["outcome"]["score"], y["outcome"]["score"])

    def test_a_records_file_runs_into_out(self):
        """Records outside a search (Tutorial 11's failures file): the file in place of the
        directory, with --out."""
        f = self.root / "some.jsonl"
        f.write_text("".join(json.dumps(r) + "\n" for r in self.records[:2]))
        d = self.root / "file_out"
        rc, _, err = search("run", f, *BATCH, "--project", SAMPLING, "--out", d)
        self.assertEqual(rc, 0, err)
        got = {x["record"]: x["outcome"]["score"] for x in rows(d / "outcomes.jsonl")}
        want = {x["record"]: x["outcome"]["score"] for x in rows(self.d / "g0.out.jsonl")}
        self.assertEqual(got, {k: want[k] for k in got})
        self.assertEqual(len(got), 2)

    def test_a_records_file_without_out_is_refused(self):
        f = self.root / "some2.jsonl"
        f.write_text(json.dumps(self.records[0]) + "\n")
        rc, _, err = search("run", f, *BATCH, "--project", SAMPLING)
        self.assertEqual(rc, 3)
        self.assertIn("--out", err)


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Refusals(unittest.TestCase):
    def setUp(self):
        self.d = search_dir(Path(tempfile.mkdtemp()), 2)

    def refused(self, *argv):
        rc, _, err = search("run", self.d, *argv)
        self.assertEqual(rc, 3, err)
        self.assertFalse((self.d / "g0.out.jsonl").exists())
        return err

    def test_a_requirement_the_batch_does_not_score(self):
        err = self.refused(*BATCH, "--project", SAMPLING, "--requirement", "ttc_min")
        self.assertIn("no_contact", err)

    def test_the_walker_s_true_box_outside_debug(self):
        err = self.refused(*BATCH, "--project", SAMPLING, "--walker-source", "truth_debug")
        self.assertIn("225", err)

    def test_the_true_pose_outside_debug(self):
        err = self.refused(*BATCH, "--project", SAMPLING, "--pose-source", "truth_debug")
        self.assertIn("purpose: debug", err)

    def test_no_world(self):
        err = self.refused("--on", "batch", "--project", SAMPLING)
        self.assertIn("--world", err)

    def test_a_batch_option_on_seats(self):
        err = self.refused("--world", WORLD, "--project", SAMPLING)
        self.assertIn("--on batch", err)

    def test_out_without_record(self):
        err = self.refused(*BATCH, "--project", SAMPLING, "--out", self.d.parent / "x")
        self.assertIn("--record", err)

    def test_the_true_box_in_a_debug_project_runs_and_is_marked(self):
        rc, _, err = search("run", self.d, *BATCH, "--project", DEBUG,
                            "--walker-source", "truth_debug")
        self.assertEqual(rc, 0, err)
        for x in rows(self.d / "g0.out.jsonl"):
            self.assertEqual(x["outcome"]["debug"], ["aeb_ttc_truth_debug"])


class TheInterimRunnerIsRetired(unittest.TestCase):
    def test_it_refuses_naming_the_command(self):
        p = subprocess.run([sys.executable, str(HERE.parent / "scripts" / "search_run.py"),
                            "--records", "x"], capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 3)
        self.assertIn("scensim search run <dir> --on batch", p.stderr)


if __name__ == "__main__":
    unittest.main()
