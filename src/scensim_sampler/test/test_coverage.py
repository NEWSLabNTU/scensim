"""The coverage report: three layers, the self-normalised rate, exposure, seeds not applied."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import EXAMPLES  # noqa: E402
from scensim_sampler import Sampler  # noqa: E402
from scensim_sampler import coverage as cov  # noqa: E402
from scensim_sampler.cli import main  # noqa: E402


def rec(category="R2.walker_crossing.dart_out", cell=None, proposal=None, log_weight=0.0):
    return {"category": category, "cell": cell or {"surface": "dry"},
            "proposal": {"id": proposal, "sha256": "0" * 64} if proposal else None,
            "base": {"id": "m.yaml", "sha256": "1" * 64} if proposal else None,
            "log_weight": log_weight, "weight": math.exp(log_weight)}


def out(failed=False, contact=False, error=False, unseeded=False, npc_unseeded=False, run="r"):
    return {"failed": failed, "contact": contact, "error": error,
            "seeds_not_applied": unseeded or npc_unseeded,
            "npc_seeds_not_applied": npc_unseeded, "run": run}


class Catalogue(unittest.TestCase):
    def write(self, text):
        f = Path(tempfile.mkdtemp()) / "c.yaml"
        f.write_text(text)
        return f

    def test_categories_cells_t_and_exposure(self):
        c = cov.load_catalogue(self.write("""catalogue: 1
categories: [R2.walker_crossing.dart_out, R1.rear_end.lead_brakes]
cells: {R2.walker_crossing.dart_out: {surface: [dry, wet], light: [day, night]}}
t: 2
exposure: {R2.walker_crossing.dart_out: 3, R1.rear_end.lead_brakes: 7}
"""))
        self.assertEqual(c["t"], 2)
        self.assertEqual(c["exposure"]["R1.rear_end.lead_brakes"], 7)

    def test_a_bad_catalogue_is_refused_by_name(self):
        for text, words in (("categories: [R2.a.b]", "catalogue: 1"),
                            ("catalogue: 1\ncategories: [R9.a.b]", "not R<family>"),
                            ("catalogue: 1\ncategories: [R2.a.b]\nexposure: {R1.a.b: 1}",
                             "exposure names R1.a.b"),
                            ("catalogue: 1\ncategories: [R2.a.b]\ncells: {R2.a.b: {x: []}}",
                             "each non-empty")):
            with self.assertRaisesRegex(cov.CoverageError, words, msg=text):
                cov.load_catalogue(self.write(text))


class Layers(unittest.TestCase):
    CAT = {"categories": ["R2.walker_crossing.dart_out", "R1.rear_end.lead_brakes"],
           "cells": {"R2.walker_crossing.dart_out": {"surface": ["dry", "wet"],
                                                     "light": ["day", "night"]}},
           "t": 2, "exposure": None, "path": "c.yaml"}

    def test_category_coverage_names_the_uncovered_and_the_families_without_one(self):
        items = [(rec(), out(run="a")), (rec("R5.slip.wet_curve"), out(run="b"))]
        rep = cov.report(items, self.CAT)
        self.assertEqual(rep["layer1"]["uncovered"], ["R1.rear_end.lead_brakes"])
        self.assertEqual(rep["layer1"]["outside_catalogue"], ["R5.slip.wet_curve"])
        fam = rep["layer1"]["families_without_a_category"]
        self.assertTrue(any(f.startswith("R3 ") for f in fam))
        self.assertFalse(any(f.startswith("R2 ") for f in fam))

    def test_t_wise_coverage_lists_the_missing_tuples(self):
        items = [(rec(cell={"surface": "dry", "light": "day"}), out()),
                 (rec(cell={"surface": "wet", "light": "day"}), out()),
                 (rec(cell={"surface": "icy", "light": "day"}), out(run="odd"))]
        rep = cov.report(items, self.CAT, min_runs=1)
        l2 = next(x for x in rep["layer2"] if x["category"] == "R2.walker_crossing.dart_out")
        self.assertEqual((l2["t"], l2["tuples"], l2["covered"]), (2, 4, 2))
        self.assertEqual(l2["missing"], [{"light": "night", "surface": "dry"},
                                         {"light": "night", "surface": "wet"}])
        self.assertEqual(l2["outside_levels"], [{"run": "odd", "outside": ["surface=icy"]}])
        t1 = cov.report(items, self.CAT, t=1, min_runs=1)
        l2 = next(x for x in t1["layer2"] if x["category"] == "R2.walker_crossing.dart_out")
        self.assertEqual((l2["tuples"], l2["covered"]), (4, 3))   # night is missing

    def test_unweighted_rate_and_wilson_interval_and_what_counts_as_failure(self):
        items = ([(rec(), out(failed=True, run=f"f{i}")) for i in range(3)]
                 + [(rec(), out(contact=True, run=f"c{i}")) for i in range(2)]
                 + [(rec(), out(run=f"p{i}")) for i in range(5)]
                 + [(rec(), out(error=True, run="e"))])
        r = cov.report(items, self.CAT)["layer3"][0]
        self.assertEqual((r["runs"], r["n"], r["failures"], r["errors"]), (11, 10, 3, 1))
        self.assertAlmostEqual(r["rate"], 0.3)
        lo, hi = r["interval"]
        self.assertAlmostEqual(lo, 0.1078, 3)   # Wilson 3/10
        self.assertAlmostEqual(hi, 0.6032, 3)
        self.assertEqual(cov.report(items, self.CAT, failure="either")["layer3"][0]["failures"],
                         5)
        zero = cov.report([(rec(), out(run=f"p{i}")) for i in range(30)], self.CAT)
        self.assertAlmostEqual(zero["layer3"][0]["interval"][1], 0.1135, 3)  # ~ rule of 3

    def test_unbound_enter_rates_marked(self):
        # testing framework step 7 (spec section 2.8, decision 2): runs whose pilot did not take
        # the record's seed enter the rates, marked
        items = ([(rec(), out(failed=i < 1, run=f"a{i}")) for i in range(6)]
                 + [(rec(), out(failed=i < 2, unseeded=True, run=f"s{i}")) for i in range(4)])
        rep = cov.report(items, self.CAT)
        r = rep["layer3"][0]
        self.assertEqual((r["runs"], r["n"], r["failures"]), (10, 10, 3))
        # 133's call on 139's review: the list stays (scensim.coverage/1), the count is added
        self.assertEqual(r["seeds_not_applied_n"], 4)
        self.assertEqual(r["seeds_not_applied"], ["s0", "s1", "s2", "s3"])
        self.assertEqual(r["seeds_not_applied_apart"], [])
        self.assertAlmostEqual(r["rate"], 0.3)
        self.assertEqual(rep["seeds_not_applied"], 4)
        text = cov.format_report(rep)
        self.assertIn("seeds not applied (in the rates, marked): s0, s1, s2, s3", text)
        self.assertNotIn("not in the rates", text)
        # an error with seeds not applied is an error, not counted twice
        e = cov.report([(rec(), out(error=True, unseeded=True, run="x"))], self.CAT)
        self.assertEqual((e["layer3"][0]["seeds_not_applied_n"], e["layer3"][0]["errors"]), (0, 1))

    def test_npc_unbound_stays_apart(self):
        # only the pilot under test's (the ego's) unbound seed enters the rates; a run with an NPC
        # pilot's seed not applied ran the NPC on a fixed seed, is not the record's sample, and is
        # counted apart and listed, not judged (133's call on 139's review of T10)
        items = ([(rec(), out(failed=i < 1, run=f"a{i}")) for i in range(4)]
                 + [(rec(), out(failed=True, unseeded=True, run="ego"))]
                 + [(rec(), out(failed=True, npc_unseeded=True, run="npc"))])
        rep = cov.report(items, self.CAT)
        r = rep["layer3"][0]
        self.assertEqual((r["runs"], r["n"], r["judged"], r["failures"]), (6, 5, 5, 2))
        self.assertEqual(r["seeds_not_applied"], ["ego", "npc"])
        self.assertEqual(r["seeds_not_applied_n"], 2)
        self.assertEqual(r["seeds_not_applied_apart"], ["npc"])
        self.assertAlmostEqual(r["rate"], 0.4)
        text = cov.format_report(rep)
        self.assertIn("seeds not applied (in the rates, marked): ego", text)
        self.assertIn("an NPC pilot's seeds not applied (not in the rates): npc", text)
        # and with no ego run among them, the NPC run alone stays out
        only = cov.report([(rec(), out(run="a")), (rec(), out(failed=True, npc_unseeded=True,
                                                             run="npc"))], self.CAT)
        self.assertEqual((only["layer3"][0]["n"], only["layer3"][0]["failures"]), (1, 0))

    def test_covered_at_three(self):
        cat = dict(self.CAT, t=1)
        dry, wet = {"surface": "dry", "light": "day"}, {"surface": "wet", "light": "day"}
        items = ([(rec(cell=dry), out(run=f"d{i}")) for i in range(2)]
                 + [(rec(cell=dry), out(error=True, run="de"))]
                 + [(rec(cell=wet), out(run=f"w{i}")) for i in range(3)])
        rep = cov.report(items, cat)
        l2 = next(x for x in rep["layer2"] if x["category"] == "R2.walker_crossing.dart_out")
        self.assertEqual(rep["min_runs"], 3)
        tuples = {tuple(sorted(x["tuple"].items())): (x["judged"], x["covered"])
                  for x in l2["tuple_counts"]}
        self.assertEqual(tuples, {(("surface", "dry"),): (2, False),
                                  (("surface", "wet"),): (3, True),
                                  (("light", "day"),): (5, True),
                                  (("light", "night"),): (0, False)})
        self.assertEqual((l2["tuples"], l2["covered"]), (4, 2))
        self.assertEqual(l2["missing"], [{"light": "night"}, {"surface": "dry"}])
        cells = {tuple(sorted(x["cell"].items())): (x["judged"], x["covered"])
                 for x in rep["layer3"]}
        self.assertEqual(cells, {(("light", "day"), ("surface", "dry")): (2, False),
                                 (("light", "day"), ("surface", "wet")): (3, True)})
        # at min_runs 2 the dry tuple and cell are covered
        rep2 = cov.report(items, cat, min_runs=2)
        l2 = next(x for x in rep2["layer2"] if x["category"] == "R2.walker_crossing.dart_out")
        self.assertEqual(l2["covered"], 3)
        self.assertTrue(all(x["covered"] for x in rep2["layer3"]))
        text = cov.format_report(rep)
        self.assertIn("covered at 3 judged runs", text)

    def test_base_mass_weight(self):
        a = dict(rec(), cell_mass=0.3)
        rep = cov.report([(a, out(run="a")), (dict(a), out(run="b"))], self.CAT)
        self.assertEqual(rep["layer3"][0]["base_mass"], 0.3)
        rep = cov.report([(a, out(run="a")), (rec(), out(run="b"))], self.CAT)
        self.assertIsNone(rep["layer3"][0]["base_mass"])

    def test_step7_hand_count(self):
        """Testing framework step 7's acceptance: 30 recorded outcomes (test/data/
        coverage_hand.jsonl; no catalogue, t = 2, min_runs 3), counted by hand:

        R2 dry/day 5 runs: 1 error, 4 judged (1 failed): covered
        R2 dry/night 3 runs: 1 error, 2 judged: not covered
        R2 wet/day 6 runs: 6 judged, 2 with seeds not applied (1 of them failed): covered
        R2 wet/night 3 runs: 3 judged (1 failed), 1 with seeds not applied: covered
        R1 gap=short 10 runs: 1 error, 9 judged (2 failed): covered
        R1 gap=long 3 runs: 1 error, 2 judged: not covered
        R2's tuples are its four cells (t 2 of 2 attributes): 3 of 4 covered, dry/night missing;
        R1's are gap's two levels (t 1): 1 of 2, long missing."""
        items = cov.outcomes_from_jsonl(Path(__file__).parent / "data" / "coverage_hand.jsonl")
        self.assertEqual(len(items), 30)
        rep = cov.report(items)
        self.assertEqual((rep["records"], rep["errors"], rep["seeds_not_applied"]), (30, 4, 3))
        cells = [(x["category"].split(".")[0], ",".join(f"{k}={v}" for k, v in x["cell"].items()),
                  x["runs"], x["errors"], x["judged"], x["n"], x["failures"],
                  x["seeds_not_applied_n"], x["covered"]) for x in rep["layer3"]]
        self.assertEqual(cells, [
            ("R1", "gap=long", 3, 1, 2, 2, 0, 0, False),
            ("R1", "gap=short", 10, 1, 9, 9, 2, 0, True),
            ("R2", "light=day,surface=dry", 5, 1, 4, 4, 1, 0, True),
            ("R2", "light=day,surface=wet", 6, 0, 6, 6, 1, 2, True),
            ("R2", "light=night,surface=dry", 3, 1, 2, 2, 0, 0, False),
            ("R2", "light=night,surface=wet", 3, 0, 3, 3, 1, 1, True)])
        l2 = {x["category"].split(".")[0]: x for x in rep["layer2"]}
        self.assertEqual((l2["R2"]["t"], l2["R2"]["tuples"], l2["R2"]["covered"]), (2, 4, 3))
        self.assertEqual(l2["R2"]["missing"], [{"light": "night", "surface": "dry"}])
        self.assertEqual((l2["R1"]["t"], l2["R1"]["tuples"], l2["R1"]["covered"]), (1, 2, 1))
        self.assertEqual(l2["R1"]["missing"], [{"gap": "long"}])
        self.assertEqual(sorted((x["category"].split(".")[0], x["judged"])
                                for x in rep["layer1"]["categories"]), [("R1", 11), ("R2", 15)])

    def test_replays_are_left_out_and_a_category_without_attributes_has_no_tuples(self):
        items = [(rec(), out(failed=True, run="a")),
                 (rec(), dict(out(failed=True, run="a_replay"), replay=True))]
        rep = cov.report(items, self.CAT)
        self.assertEqual((rep["records"], rep["replays"]), (1, ["a_replay"]))
        self.assertEqual(rep["layer3"][0]["n"], 1)
        l2 = next(x for x in rep["layer2"] if x["category"] == "R1.rear_end.lead_brakes")
        self.assertEqual((l2["tuples"], l2["missing"], l2["share"]), (0, [], None))

    def test_mixed_weights_or_proposals_are_refused_not_blended(self):
        mixed = [(rec(), out()), (rec(proposal="q", log_weight=-1.0), out())]
        self.assertIn("not blended", cov.report(mixed, self.CAT)["layer3"][0]["refused"])
        two = [(rec(proposal="q1"), out()), (rec(proposal="q2"), out())]
        self.assertIn("more than one proposal", cov.report(two, self.CAT)["layer3"][0]["refused"])

    def test_the_self_normalised_rate_recovers_the_bases_from_a_proposal(self):
        """Base: x ~ N(0, 1), failure x > 2 (p = 0.02275). Proposal: N(2, 1). Weights from the
        log densities; the estimate's interval covers the truth, far tighter than plain
        sampling would be at this n."""
        rng = np.random.default_rng(5)
        x = rng.normal(2.0, 1.0, 4000)
        lw = (-0.5 * x ** 2) - (-0.5 * (x - 2.0) ** 2)
        items = [(rec(proposal="q", log_weight=float(w)), out(failed=bool(v > 2), run=str(i)))
                 for i, (v, w) in enumerate(zip(x, lw))]
        r = cov.report(items, self.CAT)["layer3"][0]
        truth = 0.5 * math.erfc(2 / math.sqrt(2))
        self.assertTrue(r["weighted"] and r["approximate"])
        self.assertAlmostEqual(r["rate"], truth, delta=0.004)
        self.assertLess(r["interval"][0], truth)
        self.assertGreater(r["interval"][1], truth)
        self.assertIn("0.61-0.94 measured at nominal 95 %", r["interval_method"])
        text = cov.format_report(cov.report(items, self.CAT))
        self.assertIn("0.61-0.94 measured at nominal 95 %, lower with heavier weights", text)
        # N(2, 1) for this tail: n_eff/n about 0.05, measured coverage 0.90: flagged
        self.assertTrue(r["heavy_weights"])
        self.assertIn("heavy weights: likely under-covers", text)
        # the interval is the estimator's spread, not Kish's (8x too wide here; 243)
        self.assertLess(r["interval"][1] - r["interval"][0], 0.02)
        # tiny weights: log space, no underflow
        tiny = [(rec(proposal="q", log_weight=-900.0 + w), o) for (rr, o), w in
                zip(items, lw)]
        self.assertAlmostEqual(cov.report(tiny, self.CAT)["layer3"][0]["rate"], r["rate"], 12)

    def test_the_weighted_intervals_coverage_is_as_the_spec_says(self):
        """200 repetitions of 1000 draws: the delta interval covers the N(0,1) tail about 90 %
        of the time (nominal 95 %; the spec says it can under-cover), and is about as wide as
        the estimator's real spread, where Kish's n_eff made it 8x wider."""
        rng = np.random.default_rng(11)
        truth = 0.5 * math.erfc(2 / math.sqrt(2))
        hit, widths, est = 0, [], []
        for _ in range(200):
            x = rng.normal(2.0, 1.0, 1000)
            lw = (-0.5 * x ** 2) - (-0.5 * (x - 2.0) ** 2)
            items = [(rec(proposal="q", log_weight=float(w)), out(failed=bool(v > 2)))
                     for v, w in zip(x, lw)]
            r = cov.report(items, self.CAT)["layer3"][0]
            lo, hi = r["interval"]
            hit += lo <= truth <= hi
            widths.append(hi - lo)
            est.append(r["rate"])
        # this case's measured coverage is 0.90 (2000 repetitions; this seeded 200 give 0.94,
        # +-0.03 of sampling noise): a change that worsens it below 0.85 fails here
        self.assertGreater(hit / 200, 0.85)
        self.assertLess(np.mean(widths), 6 * np.std(est))   # ~2 x 1.96 sd, not 8x that

    def test_no_failures_under_weights_gives_a_conservative_upper_bound(self):
        items = [(rec(proposal="q", log_weight=-float(i % 3)), out()) for i in range(50)]
        r = cov.report(items, self.CAT)["layer3"][0]
        self.assertEqual(r["rate"], 0.0)
        self.assertAlmostEqual(r["interval"][0], 0.0, 12)
        self.assertGreater(r["interval"][1], 0.0)
        self.assertIn("upper bound", r["interval_method"])

    def test_an_overall_rate_only_with_exposure_and_refused_when_a_category_has_none(self):
        items = ([(rec(), out(failed=i < 2, run=f"a{i}")) for i in range(10)]
                 + [(rec("R1.rear_end.lead_brakes"), out(failed=i < 1, run=f"b{i}"))
                    for i in range(10)])
        self.assertNotIn("overall", cov.report(items, self.CAT))
        cat = dict(self.CAT, exposure={"R2.walker_crossing.dart_out": 1,
                                       "R1.rear_end.lead_brakes": 3})
        o = cov.report(items, cat)["overall"]
        self.assertAlmostEqual(o["rate"], (1 * 0.2 + 3 * 0.1) / 4)
        self.assertIn("study's input", o["note"])
        o = cov.report(items[:10], cat)["overall"]
        self.assertIn("no rate for R1.rear_end.lead_brakes (no runs)", o["refused"])


class Inputs(unittest.TestCase):
    def test_jsonl_and_the_command_line(self):
        b = Sampler.from_file(EXAMPLES / "walker_dartout_dist.xosc").draw(n=6)
        d = Path(tempfile.mkdtemp())
        f = d / "o.jsonl"
        f.write_text("".join(json.dumps({"record": r, "outcome": {"failed": i % 3 == 0}}) + "\n"
                             for i, r in enumerate(b.records)))
        import io
        from contextlib import redirect_stdout
        s = io.StringIO()
        with redirect_stdout(s):
            self.assertEqual(main(["coverage", str(f), "--json", str(d / "c.json")]), 0)
        self.assertIn("3. criticality", s.getvalue())
        rep = json.loads((d / "c.json").read_text())
        self.assertEqual(rep["schema"], "scensim.coverage/1")
        self.assertEqual(sum(x["failures"] for x in rep["layer3"]), 2)

    def test_a_row_naming_its_record_by_id_is_refused_with_the_shape_expected(self):
        # issue 200: a search runner's outcomes.jsonl names each record by its id; coverage
        # needs the record itself, and crashed with a TypeError in report() instead of saying so
        d = Path(tempfile.mkdtemp())
        f = d / "outcomes.jsonl"
        f.write_text(json.dumps({"record": "ab" * 32, "outcome": {"failed": True}}) + "\n")
        with self.assertRaises(cov.CoverageError) as e:
            cov.outcomes_from_jsonl(f)
        self.assertIn("line 1", str(e.exception))
        self.assertIn("{record, outcome}", str(e.exception))
        self.assertIn("the sample record itself", str(e.exception))

    def test_scensim_run_directories(self):
        d = Path(tempfile.mkdtemp())
        r = Sampler.from_file(EXAMPLES / "walker_dartout_dist.xosc").draw(n=5).records
        for i, (verdict, notes) in enumerate((("failed", []),
                                              ("passed", ["pilot ego: a stack pilot, ..."]),
                                              ("passed", ["pilot lead: a stack pilot, ..."]),
                                              ("passed", ["pilot ego: a stack pilot, ...",
                                                          "pilot lead: a stack pilot, ..."]),
                                              ("passed", ["world w: no lanelet2 map to hash"]))):
            rd = d / f"run{i}"
            (rd / "contacts").mkdir(parents=True)
            (rd / "sample.json").write_text(json.dumps(r[i]))
            (rd / "result.json").write_text(json.dumps(
                {"verdict": verdict, "sample": {"unbound": notes}}))
        (d / "plain").mkdir()
        (d / "plain" / "result.json").write_text('{"verdict": "passed"}')   # not sampled
        items = cov.outcomes_from_runs([d])
        self.assertEqual([o["run"] for _, o in items], ["run0", "run1", "run2", "run3", "run4"])
        # an NPC pilot's note (any pilot but the ego) sets the run apart
        self.assertEqual([(o["failed"], o["seeds_not_applied"], o["npc_seeds_not_applied"])
                          for _, o in items],
                         [(True, False, False), (False, True, False), (False, True, True),
                          (False, True, True), (False, False, False)])


    def test_error_runs_are_counted_by_kind(self):
        d = Path(tempfile.mkdtemp())
        r = Sampler.from_file(EXAMPLES / "walker_dartout_dist.xosc").draw(n=4).records
        results = ({"verdict": "error", "error": {"kind": "clock_lag", "message": "behind"}},
                   {"verdict": "error", "error": {"kind": "clock_lag", "message": "behind"}},
                   {"verdict": "error"},                                   # before error.kind
                   {"verdict": "passed"})
        for i, res in enumerate(results):
            rd = d / f"run{i}"
            (rd / "contacts").mkdir(parents=True)
            (rd / "sample.json").write_text(json.dumps(r[i]))
            (rd / "result.json").write_text(json.dumps(dict(res, sample={"unbound": []})))
        items = cov.outcomes_from_runs([d])
        self.assertEqual([o["error_kind"] for _, o in items], ["clock_lag", "clock_lag", "unknown", None])
        rep = cov.report(items)
        self.assertEqual(rep["errors"], 3)
        self.assertEqual(rep["errors_by_kind"], {"clock_lag": 2, "unknown": 1})
        self.assertIn("errors by kind: clock_lag 2, unknown 1", cov.format_report(rep))



class DebugRows(unittest.TestCase):
    """Issue 259: another simulator's rows (JSONL) that carry `debug` (a pilot that read the
    ground truth) keep their marks: the report runs, under the banner, as a search report does
    (133's ruling, 2026-12-08), and says which marks; not_evaluable_doc then refuses citing it.
    A mark need not be one of scensim.results.DEBUG_OPTIONS."""

    def rows(self, debug_of):
        b = Sampler.from_file(EXAMPLES / "walker_dartout_dist.xosc").draw(n=6)
        d = Path(tempfile.mkdtemp())
        f = d / "o.jsonl"
        f.write_text("".join(json.dumps({"record": r, "outcome": {
            "failed": i % 3 == 0, **({"debug": debug_of(i)} if debug_of(i) is not None
                                     else {})}}) + "\n" for i, r in enumerate(b.records)))
        return d, f

    def test_a_marked_row_makes_the_report_a_debug_one(self):
        _, f = self.rows(lambda i: ["aeb_storyboard_truth"] if i == 2 else None)
        rep = cov.report(cov.outcomes_from_jsonl(f))
        self.assertIs(rep["debug"], True)
        self.assertEqual(rep["debug_options"], ["aeb_storyboard_truth"])

    def test_every_mark_is_named_once_and_sorted(self):
        _, f = self.rows(lambda i: [["zeta_truth", "aeb_storyboard_truth"], ["zeta_truth"]][i % 2])
        rep = cov.report(cov.outcomes_from_jsonl(f))
        self.assertEqual(rep["debug_options"], ["aeb_storyboard_truth", "zeta_truth"])

    def test_rows_without_a_mark_give_no_debug_key(self):
        _, f = self.rows(lambda i: [] if i == 0 else None)
        rep = cov.report(cov.outcomes_from_jsonl(f))
        self.assertNotIn("debug", rep)
        self.assertNotIn("debug_options", rep)

    def test_the_printed_report_says_so_first(self):
        d, f = self.rows(lambda i: ["aeb_storyboard_truth"])
        import io
        from contextlib import redirect_stdout
        s = io.StringIO()
        with redirect_stdout(s):
            self.assertEqual(main(["coverage", str(f), "--json", str(d / "c.json")]), 0)
        first = s.getvalue().splitlines()[0]
        self.assertIn("DEBUG", first.upper())
        self.assertIn("aeb_storyboard_truth", first)
        self.assertIn("issue 234", first)
        self.assertIs(json.loads((d / "c.json").read_text())["debug"], True)


class NonRisk(unittest.TestCase):
    """X is not a risk family (133, 2026-12-02): its runs are left out of every risk table and
    named apart, so an acceptance route never reads as risk coverage."""
    X = "X.acceptance.ego_alone"

    def items(self):
        return ([(rec(), out(run=f"r{i}")) for i in range(3)]
                + [(rec(self.X), out(run=f"x{i}")) for i in range(4)])

    def test_left_out_of_the_tables_and_named(self):
        rep = cov.report(self.items())
        self.assertEqual([x["category"] for x in rep["layer1"]["categories"]],
                         ["R2.walker_crossing.dart_out"])
        self.assertNotIn(self.X, [x["category"] for x in rep["layer2"]])
        self.assertNotIn(self.X, [x["category"] for x in rep["layer3"]])
        self.assertEqual(rep["non_risk"], {self.X: 4})
        self.assertEqual(rep["records"], 3)
        text = cov.format_report(rep)
        self.assertIn(self.X, text)
        self.assertIn("not a risk family", text)

    def test_a_catalogue_does_not_list_x(self):
        f = Path(tempfile.mkdtemp()) / "c.yaml"
        f.write_text(f"catalogue: 1\ncategories: [R2.a.b, {self.X}]\n")
        with self.assertRaisesRegex(cov.CoverageError, "not a risk family"):
            cov.load_catalogue(f)


if __name__ == "__main__":
    unittest.main()
