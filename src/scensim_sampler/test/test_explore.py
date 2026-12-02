"""Testing framework step 8, task 3 (docs/superpowers/plans/2026-12-02-testing-framework-step8.md;
testing-framework.md section 2.5): the explore loop, the bandit over K11's per-cell searches, the
archive filled from their outcomes.

- Each explore cell is a K11 search of its own (a scenario that fixes the cell, and knobs); the
  bandit (task 2) chooses which steps next, keyed by cell_key of the cell's attributes.
- A step's reward is task 2's reward(failed, new_bin): any run failed, any run's insert returned
  new_failing_bin (task 1).
- Rates per cell only: K11's fresh-stage conditional, and a joint through the cell's mass; no
  pooled rate over the cells the bandit mixed (review focus 1).
- A resumed explore makes the same choices and draws (review focus 6)."""
import json
import math
import shutil
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import SCENARIO, Dir  # noqa: E402
from scensim_sampler import explore as X  # noqa: E402
from scensim_sampler.archive import load as load_archive  # noqa: E402

MODEL = ("model: 1\nheader: {name: t, dataset: t, version: \"1\", licence: t}\nvariables:\n"
         "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
         "  - {name: gap, normal: {mean: 0, sd: 1}}\n")
SYSTEM = {"pilot": "aeb_ttc", "car": "c" * 64, "world": "w", "simulator": "batch", "scensim": "x"}
SURFACES = ("dry", "wet", "icy")


def score(rec):
    """Fails (score <= 0) only on wet, where speed exceeds 1.5 (P = 0.067)."""
    v = rec["values"]
    return (1.5 - v["speed"]) if rec["cell"]["surface"] == "wet" else (6.0 - v["speed"])


def spec(n=200, steps=12, seed=0, extra=""):
    cells = "".join(f"  - {{scenario: s_{s}.xosc}}\n" for s in SURFACES)
    return (f"explore: 1\nid: walk\nmodel: m.yaml\nvariables: [speed, gap]\nn: {n}\nseed: {seed}\n"
            f"steps: {steps}\npilot: surrogate\ncells:\n{cells}"
            "descriptors:\n"
            "  - {name: speed, kind: parameter, low: -3, high: 3, bins: 6, source: speed}\n"
            "  - {name: delay, kind: behaviour, low: 0, high: 2, bins: 4,"
            " source: brake_onset_delay}\n" + extra)


def write_dir():
    d = Dir(cells="surface", fixed="")
    d.write("m.yaml", MODEL)
    for s in SURFACES:
        d.write(f"s_{s}.xosc", SCENARIO.format(
            cells="surface", fixed=f'<Property name="scensim.cell.surface" value="{s}"/>'))
    return d


def outcomes(out, st, drop_delay=False):
    rows = []
    for line in (out / st["current"]["records"]).read_text().splitlines():
        r = json.loads(line)
        o = {"score": score(r), "system": SYSTEM,
             "descriptors": {} if drop_delay else {"delay": 0.3}}
        rows.append(json.dumps({"record": r["id"], "outcome": o}))
    p = out / f"step{st['step']}.out.jsonl"
    p.write_text("\n".join(rows) + "\n")
    return p


def explore(d, name="ex", until=None, **kw):
    d.write("explore.yaml", spec(**kw))
    out = d.path / name
    st = X.init(d.path / "explore.yaml", out)
    while st["phase"] != "done" and (until is None or st["step"] < until):
        st = X.next_step(out, outcomes(out, st))
    return out, st


class Loop(unittest.TestCase):
    def setUp(self):
        self.d = write_dir()

    def tearDown(self):
        self.d.close()

    def test_no_pooled_rate_over_cells(self):
        out, st = explore(self.d, steps=6)
        rep = X.report(out)
        self.assertEqual(rep["schema"], "scensim.explore/1")
        flat = json.dumps(rep)
        for word in ("pooled", "overall", "headline"):
            self.assertNotIn(f'"{word}', flat)
        with self.assertRaisesRegex(X.ExploreError, "section 2.5"):
            X.report(out, pooled=True)
        for c in rep["cells"]:
            if c.get("conditional") is not None:
                self.assertEqual(c["conditional"]["estimand"], X.COND)

    def test_resume_same_choices(self):
        a, sa = explore(self.d, name="a", steps=8, until=3)
        shutil.copytree(a, self.d.path / "b")
        b = self.d.path / "b"
        while sa["phase"] != "done":
            sa = X.next_step(a, outcomes(a, sa))
        sb = json.loads((b / X.STATE).read_text())
        while sb["phase"] != "done":
            sb = X.next_step(b, outcomes(b, sb))
        self.assertEqual([s["cell"] for s in sa["steps"]], [s["cell"] for s in sb["steps"]])
        self.assertEqual([s["records_sha256"] for s in sa["steps"]],
                         [s["records_sha256"] for s in sb["steps"]])

    def test_outcome_needs_descriptors(self):
        self.d.write("explore.yaml", spec(steps=2))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        st = X.next_step(out, outcomes(out, st, drop_delay=True))
        last = st["steps"][0]
        self.assertEqual(last["outside"], 200)
        self.assertIn("delay", last["missing_descriptors"])
        self.assertEqual(len(load_archive(out / X.ARCHIVE).outside), 200)

    def test_stream_is_search(self):
        self.d.write("explore.yaml", spec(steps=1))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        for line in (out / st["current"]["records"]).read_text().splitlines():
            r = json.loads(line)
            self.assertEqual(r["search"]["explore"], {"id": "walk", "cell": st["current"]["cell"]})

    def test_the_reward_reads_the_archive(self):
        self.d.write("explore.yaml", spec(steps=4))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        while st["phase"] != "done":
            st = X.next_step(out, outcomes(out, st))
        for s in st["steps"]:
            wet = json.loads(s["cell"])["surface"] == "wet"
            if not wet:
                self.assertEqual(s["reward"], 0.0)
            elif s["new_failing_bins"]:
                self.assertEqual(s["reward"], 1.0)
            elif s["failures"]:
                self.assertEqual(s["reward"], 0.5)


class Acceptance(unittest.TestCase):
    def test_explore_acceptance(self):
        """Three cells, one holding the failure region, 20 steps of n = 200 (seed 0): the failing
        cell's search reaches its fresh stage and ends (a K11 search ends there; the cells that
        never fail keep stepping, so "most steps" is not the measure), the bandit's posterior
        mean is highest there, the archive holds an elite at most 0 in it, and that cell's
        fresh-stage conditional rate covers the true one, P(speed > 1.5) = 0.0668."""
        d = write_dir()
        try:
            out, st = explore(d, steps=20)
            keys = {json.loads(k)["surface"]: k for k in st["cells"]}
            self.assertIn(keys["wet"], st["done"])
            means = st["bandit_means"]
            self.assertEqual(max(means, key=means.get), keys["wet"], means)
            a = load_archive(out / X.ARCHIVE)
            self.assertTrue(any(e["elite"]["score"] <= 0 for e in a.elites()))
            rep = X.report(out, mass_draws=2000)
            (wet,) = [c for c in rep["cells"] if c["cell"]["surface"] == "wet"]
            truth = 0.5 * math.erfc(1.5 / math.sqrt(2))
            cond = wet["conditional"]
            self.assertIsNotNone(cond, wet)
            lo, hi = cond["interval"]
            self.assertLessEqual(lo, truth)
            self.assertGreaterEqual(hi, truth)
            self.assertAlmostEqual(wet["joint"]["p"], cond["p"] * wet["mass"], places=12)
        finally:
            d.close()


if __name__ == "__main__":
    unittest.main()
