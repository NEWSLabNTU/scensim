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
import re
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
    return (1.5 - v["speed"]) if rec["cell"]["road"] == "wet" else (6.0 - v["speed"])


def spec(n=200, steps=12, seed=0, extra=""):
    cells = "".join(f"  - {{scenario: s_{s}.xosc}}\n" for s in SURFACES)
    return (f"explore: 1\nid: walk\nmodel: m.yaml\nvariables: [speed, gap]\nn: {n}\nseed: {seed}\n"
            f"steps: {steps}\npilot: surrogate\ncells:\n{cells}"
            "descriptors:\n"
            "  - {name: speed, kind: parameter, low: -3, high: 3, bins: 6, source: speed}\n"
            "  - {name: delay, kind: behaviour, low: 0, high: 2, bins: 4,"
            " source: brake_onset_delay}\n" + extra)


def write_dir():
    d = Dir(cells="road", fixed="")
    d.write("m.yaml", MODEL)
    for s in SURFACES:
        d.write(f"s_{s}.xosc", SCENARIO.format(
            cells="road", fixed=f'<Property name="scensim.cell.road" value="{s}"/>'))
    return d


def outcomes(out, st, drop_delay=False, score=score):
    rows = []
    for line in (out / st["current"]["records"]).read_text().splitlines():
        r = json.loads(line)
        o = {"score": score(r), "system": SYSTEM,
             "descriptors": {} if drop_delay else {"delay": 0.3}}
        rows.append(json.dumps({"record": r["id"], "outcome": o}))
    p = out / f"step{st['step']}.out.jsonl"
    p.write_text("\n".join(rows) + "\n")
    return p


def explore(d, name="ex", until=None, score=score, **kw):
    d.write("explore.yaml", spec(**kw))
    out = d.path / name
    st = X.init(d.path / "explore.yaml", out)
    while st["phase"] != "done" and (until is None or st["step"] < until):
        st = X.next_step(out, outcomes(out, st, score=score))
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
            wet = json.loads(s["cell"])["road"] == "wet"
            if not wet:
                self.assertEqual(s["reward"], 0.0)
            elif s["new_failing_bins"]:
                self.assertEqual(s["reward"], 1.0)
            elif s["failures"]:
                self.assertEqual(s["reward"], 0.5)


class Review(unittest.TestCase):
    """139's review of s8-explore, with 133's calls."""

    def setUp(self):
        self.d = write_dir()

    def tearDown(self):
        self.d.close()

    def test_mass_zero_cells_close(self):
        """E1: a cell of base mass 0 is never chosen, so it never finishes; when every other cell
        is done the explore ends, not the bandit's "every cell has base mass 0"."""
        self.d.write("explore.yaml", spec(steps=5))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        spec_ = X.read_spec(self.d.path / "explore.yaml")
        zero, *rest = st["cells"]
        st["bandit"]["masses"][zero] = 0.0
        st["done"] = list(rest)
        X._choose(spec_, out, st)
        self.assertEqual(st["phase"], "done")
        self.assertIsNone(st["current"])

    def test_a_kill_between_the_saves_takes_no_run_twice(self):
        """E2: killed after the cell's K11 state is written and before the explore's, the step is
        finished on the retry, and the archive takes the step's runs once."""
        clean, st = explore(self.d, name="clean", steps=2, until=1)
        self.d.write("explore.yaml", spec(steps=2))
        out = self.d.path / "killed"
        st = X.init(self.d.path / "explore.yaml", out)
        o = outcomes(out, st)
        real, killed = X._save, []

        def dies(o_, s_):
            # the step's last save, which the cell's K11 state already precedes
            if s_.get("pending") is None and not killed:
                killed.append(1)
                raise KeyboardInterrupt("killed")
            real(o_, s_)
        X._save = dies
        try:
            with self.assertRaises(KeyboardInterrupt):
                X.next_step(out, o)
        finally:
            X._save = real
        st = X.next_step(out, o)
        want = json.loads((clean / X.STATE).read_text())
        self.assertEqual([s["cell"] for s in st["steps"]], [s["cell"] for s in want["steps"]])
        self.assertEqual(st["bandit"], want["bandit"])
        a, b = load_archive(out / X.ARCHIVE), load_archive(clean / X.ARCHIVE)
        self.assertEqual((a.errors, len(a.outside), a.elites()),
                         (b.errors, len(b.outside), b.elites()))
        self.assertEqual(sum(e["runs"] for e in a.elites()) + len(a.outside), 200)

    def test_an_outcome_without_score_or_error_is_refused(self):
        """E3: refused by name, not a TypeError."""
        self.d.write("explore.yaml", spec(steps=2))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        p = outcomes(out, st)
        rows = [json.loads(x) for x in p.read_text().splitlines()]
        rows[3]["outcome"].pop("score")
        p.write_text("".join(json.dumps(r) + "\n" for r in rows))
        with self.assertRaisesRegex(X.ExploreError, "score"):
            X.next_step(out, p)

    def test_a_failure_outside_the_grid_scores_one_and_says_so(self):
        """133's call: a failure outside every bin is the most novel there is: the step's reward
        is 1, and the report says the grid is too small."""
        self.d.write("explore.yaml", spec(steps=6).replace("low: -3, high: 3, bins: 6",
                                                            "low: -1, high: 1, bins: 2"))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        while st["phase"] != "done":
            st = X.next_step(out, outcomes(out, st))
        wet = [s for s in st["steps"] if json.loads(s["cell"])["road"] == "wet" and s["failures"]]
        self.assertTrue(wet)
        self.assertTrue(all(s["reward"] == 1.0 and s["overflow"] for s in wet))
        rep = X.report(out, mass_draws=500)
        self.assertTrue(rep["archive"]["grid_too_small"])
        self.assertGreater(rep["archive"]["overflow"], 0)


    def test_a_never_braking_failure_is_ranked_in_the_never_bin(self):
        """Issue 257: with `extra: [never]` on brake_onset_delay, a failing run that never braked
        is an elite of the never bin (index 4, after the 4 numeric ones), ranked with the rest."""
        self.d.write("explore.yaml", spec(steps=6).replace(
            "source: brake_onset_delay}", "source: brake_onset_delay, extra: [never]}"))
        out = self.d.path / "ex"
        st = X.init(self.d.path / "explore.yaml", out)
        while st["phase"] != "done":
            rows = []
            for line in (out / st["current"]["records"]).read_text().splitlines():
                r = json.loads(line)
                sc = score(r)
                rows.append(json.dumps({"record": r["id"], "outcome": {
                    "score": sc, "system": SYSTEM,
                    "descriptors": {"delay": "never" if sc <= 0 else 0.3}}}))
            p = out / f"step{st['step']}.out.jsonl"
            p.write_text("\n".join(rows) + "\n")
            st = X.next_step(out, p)
        arch = load_archive(out / "archive.json")
        never = [e for e in arch.elites() if e["bin"][1] == 4]
        self.assertTrue(never)
        self.assertTrue(all(e["elite"]["score"] <= 0 for e in never))
        # never braking at a speed off the grid is a mode the grid did not foresee: overflow
        self.assertTrue(all(o["values"]["delay"] == "never" and not -3 <= o["values"]["speed"] <= 3
                            for o in arch.overflow))
        rep = X.report(out, mass_draws=500)
        self.assertIn([e["bin"] for e in never][0],
                      [tuple(e["bin"]) for e in rep["archive"]["ranked"]])


# fails in every cell: speed beyond 1.0 on dry, 1.5 on wet, 2.0 on icy
LIMIT = {"dry": 1.0, "wet": 1.5, "icy": 2.0}


def score_all(rec):
    return LIMIT[rec["cell"]["road"]] - rec["values"]["speed"]


class Exposure(unittest.TestCase):
    """Issue 256: each cell here is its own scenario fixing its road, so K7 gives it mass 1
    within that scenario, not a share of one base: its conditional is reported, its joint only
    with a declared exposure weight, and a summed joint only when every cell has one (the
    user's rule: no cross-category headline without exposure statistics)."""

    def setUp(self):
        self.d = write_dir()

    def tearDown(self):
        self.d.close()

    def test_a_fixed_value_cell_has_no_joint_without_a_weight(self):
        out, _ = explore(self.d, steps=40, score=score_all)
        rep = X.report(out, mass_draws=500)
        with_cond = [c for c in rep["cells"] if c["conditional"] is not None]
        self.assertTrue(with_cond)
        for c in rep["cells"]:
            self.assertIsNone(c["joint"], c["cell"])
            self.assertEqual(c["fixed"], ["road"])
            self.assertIn("road", c["joint_why"])
            self.assertIn("exposure", c["joint_why"])

    def test_a_summed_joint_is_refused_naming_the_cells_and_the_missing_weights(self):
        out, st = explore(self.d, steps=40, score=score_all)
        with self.assertRaises(X.ExploreError) as e:
            X.report(out, summed=True, mass_draws=500)
        msg = str(e.exception)
        for i in range(3):
            self.assertIn(f"cell {i}", msg)
        self.assertIn("exposure", msg)

    def test_declared_weights_give_the_joints_and_their_sum(self):
        w = {"dry": 0.6, "wet": 0.3, "icy": 0.1}
        extra = "exposure: {" + ", ".join(f"{i}: {w[s]}" for i, s in enumerate(SURFACES)) + "}\n"
        out, st = explore(self.d, steps=40, score=score_all, extra=extra)
        self.assertEqual(sorted(st["done"]), sorted(st["cells"]), "every cell reaches its "
                                                                    "fresh stage")
        rep = X.report(out, summed=True, mass_draws=500)
        total = 0.0
        for c in rep["cells"]:
            cond = c["conditional"]
            self.assertIsNotNone(cond, c["cell"])
            self.assertEqual(c["exposure"], w[c["cell"]["road"]])
            self.assertAlmostEqual(c["joint"]["p"], cond["p"] * c["exposure"] * c["mass"],
                                   places=12)
            total += c["joint"]["p"]
        s = rep["summed_joint"]
        self.assertAlmostEqual(s["p"], total, places=12)
        self.assertIsNone(s["interval"])
        self.assertEqual(s["weights"], {str(i): w[x] for i, x in enumerate(SURFACES)})
        self.assertNotIn("summed_joint", X.report(out, mass_draws=500))

    def test_weights_are_shares(self):
        """In (0, 1], summing to at most 1, on cells that exist and that their scenario fixes."""
        for bad, word in (("{0: 0.7, 1: 0.5}", "at most 1"), ("{0: 0}", "(0, 1]"),
                          ("{5: 0.1}", "no cell 5"), ("{0: x}", "(0, 1]")):
            self.d.write("explore.yaml", spec(extra=f"exposure: {bad}\n"))
            with self.assertRaisesRegex(X.ExploreError, re.escape(word)):
                X.read_spec(self.d.path / "explore.yaml")


class Acceptance(unittest.TestCase):
    def test_explore_acceptance(self):
        """Three cells, one holding the failure region, 20 steps of n = 200 (seed 0): the failing
        cell's search reaches its fresh stage and ends (a K11 search ends there; the cells that
        never fail keep stepping, so "most steps" is not the measure), the bandit's posterior
        mean is highest there, the archive holds an elite at most 0 in it, and that cell's
        fresh-stage conditional rate covers the true one, P(speed > 1.5) = 0.0668. Its scenario
        fixes the road, so it has no joint without a declared exposure weight (issue 256)."""
        d = write_dir()
        try:
            out, st = explore(d, steps=20)
            keys = {json.loads(k)["road"]: k for k in st["cells"]}
            self.assertIn(keys["wet"], st["done"])
            means = st["bandit_means"]
            self.assertEqual(max(means, key=means.get), keys["wet"], means)
            a = load_archive(out / X.ARCHIVE)
            self.assertTrue(any(e["elite"]["score"] <= 0 for e in a.elites()))
            rep = X.report(out, mass_draws=2000)
            (wet,) = [c for c in rep["cells"] if c["cell"]["road"] == "wet"]
            truth = 0.5 * math.erfc(1.5 / math.sqrt(2))
            cond = wet["conditional"]
            self.assertIsNotNone(cond, wet)
            lo, hi = cond["interval"]
            self.assertLessEqual(lo, truth)
            self.assertGreaterEqual(hi, truth)
            # its scenario fixes the road: no joint without an exposure weight (issue 256)
            self.assertIsNone(wet["joint"])
            self.assertIn("road", wet["joint_why"])
        finally:
            d.close()


if __name__ == "__main__":
    unittest.main()
