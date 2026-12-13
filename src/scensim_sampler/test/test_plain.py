"""Roadmap 092 K7, the plain estimate when the weights are exact (sample-record.md section 5, "The
plain estimate, when the weights are exact", and section 8's design and rows).

- The sampler writes `normaliser`: 1 only for a draw from a closed-form proposal whose support is
  the base's, decided before drawing (and null for the whole batch if a draw was rejected anyway);
  null elsewhere, naming the first rule that failed and its variable.
- The record carries it; the checker refuses it where it cannot hold (v1).
- The coverage report takes the plain path, sum(w f) / n, for a cell whose every draw has one
  proposal (one hash) and normaliser 1: the bracket over every draw beside it when the cell has
  errors, Wilson on Kish's n_eff with no failure, a warning below 100 judged runs, the estimand
  P(failure and cell) and no conditional. Everything else keeps the self-normalised path,
  unchanged.

Expectations are worked from the formulas (the exact cases) or from section 8's measured
coverage (the rows: 200 repetitions each, seeds named per row; at 200 repetitions the coverage's
standard error is about 0.016)."""
import contextlib
import hashlib
import io
import json
import math
import shutil
import sys
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import Sampler, SpecError, check, record_id  # noqa: E402
from scensim_sampler import coverage as cov  # noqa: E402
from scensim_sampler.cli import main  # noqa: E402
from scensim_sampler.record import KEYS, SCHEMA  # noqa: E402

try:
    import jsonschema
except ImportError:
    jsonschema = None

CASES = Path(__file__).resolve().parents[1] / "examples" / "cases"
Z = 1.959963984540054
JOINT = "P(failure and cell) under the base (sample-record.md section 5)"

HEADER = "model: 1\nheader: {name: m, dataset: d, version: '1', licence: CC-BY-4.0}\n"
BASE = HEADER + """variables:
  - {name: speed, normal: {mean: 0, sd: 1}}
  - {name: gap, normal: {mean: 5, sd: 1}}
"""
PROPOSAL = """proposal: 1
name: tail
base: m.yaml
variables:
  - {name: speed, normal: {mean: 2.5, sd: 1}}
"""


# --- the sampler writes the normaliser --------------------------------------------------------

class Sampled(unittest.TestCase):
    def setUp(self):
        self.d = Dir()

    def tearDown(self):
        self.d.close()

    def draw(self, model=BASE, proposal=PROPOSAL, n=200, seed=1, scenario="s.xosc", **kw):
        self.d.write("m.yaml", model)
        q = None
        if proposal is not None:
            q = self.d.write("q.yaml", proposal)
        s = Sampler.from_file(self.d.path / scenario, model=self.d.path / "m.yaml", proposal=q,
                              **kw)
        return s, s.draw(n=n, seed=seed)

    def assert_null(self, s, b, *words):
        self.assertIsNone(s.normaliser)
        self.assertIsNone(b.normaliser)
        self.assertTrue(all(r["normaliser"] is None for r in b.records))
        for w in words:
            self.assertIn(w, s.normaliser_why)

    # writes 1

    def test_a_closed_form_proposal_on_the_bases_support_writes_1(self):
        s, b = self.draw()
        self.assertEqual(s.normaliser, 1)
        self.assertIsNone(s.normaliser_why)
        self.assertEqual(b.normaliser, 1)
        self.assertTrue(all(r["normaliser"] == 1 for r in b.records))
        self.assertEqual(b.rejected, 0)
        self.assertEqual(check(b.records[0]), [])

    def test_the_weight_is_the_closed_form_density_ratio(self):
        """Base N(0, 1), proposal N(2.5, 1): w = exp(-x^2/2) / exp(-(x - 2.5)^2/2), so
        log w = -2.5 x + 3.125, by hand."""
        _, b = self.draw()
        for r in b.records[:20]:
            x = r["values"]["speed"]
            self.assertAlmostEqual(r["log_weight"], -2.5 * x + 3.125, places=9)
            self.assertAlmostEqual(r["weight"],
                                   math.exp(-x * x / 2) / math.exp(-(x - 2.5) ** 2 / 2), places=9)

    def test_a_defensive_mixture_writes_1_and_bounds_the_weight_by_1_over_alpha(self):
        s, b = self.draw(proposal=PROPOSAL + "defensive: 0.1\n", n=2000, seed=2)
        self.assertEqual(s.normaliser, 1)
        self.assertLessEqual(max(r["weight"] for r in b.records), 1 / 0.1 + 1e-9)
        # some draws come from the base share, whose weights reach near the cap
        self.assertGreater(max(r["weight"] for r in b.records), 5.0)

    def test_a_proposal_ranged_as_the_base_writes_1(self):
        model = BASE.replace("{mean: 0, sd: 1}}", "{mean: 0, sd: 1}, range: [-5, 5]}")
        prop = PROPOSAL.replace("{mean: 2.5, sd: 1}}", "{mean: 2.5, sd: 1}, range: [-5, 5]}")
        s, _ = self.draw(model=model, proposal=prop)
        self.assertEqual(s.normaliser, 1)

    def test_a_proposal_ranged_inside_the_bases_range_is_null(self):
        """The plain mean needs the proposal wherever the base has mass (243's review of
        2ff1ac68): base mass the proposal never reaches drops out of sum(w f) / n unseen. Base
        [-5, 5], proposal [-4, 5]: [-5, -4) is not covered."""
        model = BASE.replace("{mean: 0, sd: 1}}", "{mean: 0, sd: 1}, range: [-5, 5]}")
        prop = PROPOSAL.replace("{mean: 2.5, sd: 1}}", "{mean: 2.5, sd: 1}, range: [-4, 5]}")
        s, b = self.draw(model=model, proposal=prop)
        self.assert_null(s, b, "speed", "the base's support is not covered")

    def test_a_uniform_proposal_on_a_normal_base_is_null(self):
        """243's probe: uniform [2, 5] on N(0, 1) wrote 1 and its plain estimate of P(x > 1.5)
        came out 0.0225 against 0.0668."""
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: speed, uniform: {low: 2, high: 5}}")
        s, b = self.draw(proposal=prop)
        self.assert_null(s, b, "speed", "the base's support is not covered")

    def test_a_ranged_normal_proposal_on_an_unbounded_base_is_null(self):
        """243's probe: N(2.5, 1) range [2, 10] on N(0, 1), plain 0.0227 against 0.0668."""
        prop = PROPOSAL.replace("{mean: 2.5, sd: 1}}", "{mean: 2.5, sd: 1}, range: [2, 10]}")
        s, b = self.draw(proposal=prop)
        self.assert_null(s, b, "speed", "the base's support is not covered")

    def test_a_defensive_mixture_covers_the_base_so_a_narrower_proposal_writes_1(self):
        """alpha base + (1 - alpha) q reaches wherever the base has mass, so only q inside the
        base is needed: uniform [2, 5] on N(0, 1) with defensive 0.1 is exact, and its plain
        mean recovers P(x > 1.5) (n 20000, seed 3)."""
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: speed, uniform: {low: 2, high: 5}}") + "defensive: 0.1\n"
        s, b = self.draw(proposal=prop, n=20000, seed=3)
        self.assertEqual(s.normaliser, 1)
        w = np.array([r["weight"] for r in b.records])
        f = np.array([r["values"]["speed"] > 1.5 for r in b.records], dtype=float)
        p, se = float((w * f).mean()), float((w * f).std(ddof=1) / math.sqrt(len(w)))
        self.assertLess(abs(p - truth(1.5)), 4 * se)

    def test_a_categorical_proposal_missing_a_base_value_is_null(self):
        model = HEADER + "variables:\n  - {name: kind, categorical: {car: 0.5, truck: 0.5}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: kind, categorical: {car: 1.0, truck: 0.0}}")
        self.d.write("m.yaml", model)
        q = self.d.write("q.yaml", prop)
        s = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml", proposal=q)
        self.assertIsNone(s.normaliser)
        self.assertIn("kind", s.normaliser_why)
        self.assertIn("the base's support is not covered", s.normaliser_why)

    def test_a_derived_value_of_drawn_values_does_not_disqualify(self):
        s, _ = self.draw(model=BASE + "derived: {headway: \"gap / (speed + 10)\"}\n")
        self.assertEqual(s.normaliser, 1)

    def test_a_discrete_proposal_on_the_bases_values_writes_1(self):
        model = HEADER + "variables:\n  - {name: kind, categorical: {car: 0.5, truck: 0.5}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: kind, categorical: {car: 0.9, truck: 0.1}}")
        s, _ = self.draw(model=model, proposal=prop)
        self.assertEqual(s.normaliser, 1)

    def test_the_same_constant_writes_1(self):
        model = HEADER + "variables:\n  - {name: kind, constant: car}\n" \
            "  - {name: speed, normal: {mean: 0, sd: 1}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: kind, constant: car}")
        s, _ = self.draw(model=model, proposal=prop)
        self.assertEqual(s.normaliser, 1)

    # writes null, naming the first rule that failed and its variable

    def test_no_proposal_is_null(self):
        s, b = self.draw(proposal=None)
        self.assert_null(s, b, "no proposal")

    def test_a_constraint_is_null(self):
        s, b = self.draw(model=BASE + "constraints: [\"gap > 0\"]\n")
        self.assert_null(s, b, "constraint", "gap > 0")

    def test_a_ranged_base_with_an_unbounded_proposal_is_null(self):
        model = BASE.replace("{mean: 0, sd: 1}}", "{mean: 0, sd: 1}, range: [-5, 5]}")
        s, b = self.draw(model=model)
        self.assert_null(s, b, "speed", "support")

    def test_a_proposal_range_wider_than_the_bases_is_null(self):
        model = BASE.replace("{mean: 0, sd: 1}}", "{mean: 0, sd: 1}, range: [-5, 5]}")
        prop = PROPOSAL.replace("{mean: 2.5, sd: 1}}", "{mean: 2.5, sd: 1}, range: [-6, 6]}")
        s, b = self.draw(model=model, proposal=prop)
        self.assert_null(s, b, "speed", "support")

    def test_a_proposal_value_without_base_mass_is_null(self):
        model = HEADER + "variables:\n  - {name: kind, categorical: {car: 0.5, truck: 0.5}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: kind, categorical: {car: 0.5, bus: 0.5}}")
        self.d.write("m.yaml", model)
        q = self.d.write("q.yaml", prop)
        s = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml", proposal=q)
        self.assertIsNone(s.normaliser)
        self.assertIn("kind", s.normaliser_why)
        self.assertIn("support", s.normaliser_why)

    def test_a_family_kind_mismatch_is_null(self):
        """Both discrete, so the proposal is accepted; but a Poisson count on a categorical
        base is not the same family."""
        model = HEADER + "variables:\n  - {name: lanes, categorical: {1: 0.5, 2: 0.5}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: lanes, poisson: {mean: 1.5}}")
        self.d.write("m.yaml", model)
        q = self.d.write("q.yaml", prop)
        s = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml", proposal=q)
        self.assertIsNone(s.normaliser)
        self.assertIn("lanes", s.normaliser_why)
        self.assertIn("family", s.normaliser_why)

    def test_a_constant_proposal_on_a_continuous_base_is_refused_as_before(self):
        """Stricter than null: the proposal already may not change a variable's kind."""
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: speed, constant: 2.5}")
        with self.assertRaisesRegex(SpecError, "the proposal makes speed discrete"):
            self.draw(proposal=prop)

    def test_a_constant_proposal_on_a_different_base_is_null(self):
        model = HEADER + "variables:\n  - {name: kind, categorical: {car: 0.5, truck: 0.5}}\n"
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: kind, constant: car}")
        self.d.write("m.yaml", model)
        q = self.d.write("q.yaml", prop)
        s = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml", proposal=q)
        self.assertIsNone(s.normaliser)
        self.assertIn("kind", s.normaliser_why)
        self.assertIn("constant", s.normaliser_why)

    def test_a_given_variable_is_null(self):
        model = HEADER + """variables:
  - {name: kind, categorical: {car: 0.5, truck: 0.5}}
  - name: speed
    given: kind
    cases:
      car: {normal: {mean: 0, sd: 1}}
      truck: {normal: {mean: 1, sd: 1}}
"""
        s, b = self.draw(model=model)
        self.assert_null(s, b, "speed", "given")

    def test_a_mixture_group_is_null(self):
        model = HEADER + """variables:
  - names: [speed, gap]
    mixture:
      - {weight: 1.0, mean: [0, 5], cov: [[1, 0], [0, 1]]}
"""
        prop = PROPOSAL.replace("  - {name: speed, normal: {mean: 2.5, sd: 1}}\n",
                                """  - names: [speed, gap]
    mixture:
      - {weight: 1.0, mean: [2.5, 5], cov: [[1, 0], [0, 1]]}
""")
        s, b = self.draw(model=model, proposal=prop)
        self.assert_null(s, b, "speed", "mixture")

    def test_an_expression_parameter_is_null(self):
        model = HEADER + """variables:
  - {name: gap, normal: {mean: 5, sd: 1}}
  - {name: speed, normal: {mean: "0.0 * gap", sd: 1}}
"""
        s, b = self.draw(model=model)
        self.assert_null(s, b, "speed", "expression")

    def test_a_derived_value_reading_a_knob_is_null(self):
        s, b = self.draw(model=BASE + "knobs: {k: 3}\nderived: {h: \"gap * k\"}\n")
        self.assert_null(s, b, "h", "knob")

    def test_an_anchor_binding_is_null(self):
        self.d.write("s.xosc", (self.d.path / "s.xosc").read_text().replace(
            '<Property name="scensim.cell.surface" value="dry"/>',
            '<Property name="scensim.cell.surface" value="dry"/>'
            '<Property name="scensim.anchor.lanes" value="a.lanelet"/>'))
        s, b = self.draw(anchors={"a": {"kind": "lane", "lanelet": 5}})
        self.assert_null(s, b, "lanes", "anchor")

    def test_a_knob_profile_is_null(self):
        shutil.copy(CASES / "cs5_fog_mid_route.xosc", self.d.path / "cs5.xosc")
        model = HEADER + ("variables:\n"
                          "  - {name: fog_start, uniform: {low: 100, high: 300}}\n"
                          "  - {name: fog_end, uniform: {low: 400, high: 500}}\n")
        prop = PROPOSAL.replace("{name: speed, normal: {mean: 2.5, sd: 1}}",
                                "{name: fog_start, uniform: {low: 100, high: 200}}")
        s, b = self.draw(model=model, proposal=prop, scenario="cs5.xosc")
        self.assert_null(s, b, "visibility", "knob profile")

    def test_a_rejected_draw_makes_the_whole_batch_null(self):
        """The backstop: the rules said 1, a draw was rejected anyway."""
        s, _ = self.draw(n=1)
        self.assertEqual(s.normaliser, 1)
        real = type(s)._finish
        calls = {"n": 0}

        def once_rejected(self_, values):
            calls["n"] += 1
            drawn, derived, cell, log_w, why = real(self_, values)
            return (drawn, derived, cell, log_w, ["forced"] if calls["n"] == 3 else why)

        with mock.patch.object(type(s), "_finish", once_rejected):
            b = s.draw(n=20, seed=3)
        self.assertEqual(b.rejected, 1)
        self.assertIsNone(b.normaliser)
        self.assertTrue(all(r["normaliser"] is None for r in b.records))
        self.assertIn("rejected", b.normaliser_why)
        self.assertTrue(all(check(r) == [] for r in b.records))

    def test_the_draw_command_says_why_it_wrote_null(self):
        self.d.write("m.yaml", BASE + "constraints: [\"gap > 0\"]\n")
        self.d.write("q.yaml", PROPOSAL)
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            rc = main(["draw", str(self.d.path / "s.xosc"), "--model", str(self.d.path / "m.yaml"),
                       "--proposal", str(self.d.path / "q.yaml"), "-n", "3", "--seed", "1",
                       "-o", str(self.d.path / "r.jsonl")])
        self.assertEqual(rc, 0)
        self.assertIn("normaliser: null", err.getvalue())
        self.assertIn("gap > 0", err.getvalue())


# --- the record carries it ------------------------------------------------------------------

class Record(unittest.TestCase):
    def setUp(self):
        self.d = Dir()
        self.d.write("m.yaml", BASE)
        self.d.write("q.yaml", PROPOSAL)
        self.r = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml",
                                   proposal=self.d.path / "q.yaml").draw(n=1, seed=1).records[0]

    def tearDown(self):
        self.d.close()

    def edited(self, **kw):
        r = json.loads(json.dumps(self.r))
        r.update(kw)
        r["id"] = record_id(r)
        return r

    def test_normaliser_is_a_record_key_and_in_the_identity(self):
        self.assertIn("normaliser", KEYS)
        self.assertEqual(self.r["normaliser"], 1)
        self.assertNotEqual(record_id(self.r), record_id(dict(self.r, normaliser=None)))

    def test_an_old_record_without_it_is_valid(self):
        r = json.loads(json.dumps(self.r))
        del r["normaliser"]
        r["id"] = record_id(r)
        self.assertEqual(check(r), [])

    def test_the_checker_refuses_it_where_it_cannot_hold(self):
        for kw, why in (({"normaliser": 0.5}, "normaliser"),
                        ({"normaliser": True}, "normaliser"),
                        ({"proposal": None, "weight": 1.0, "log_weight": 0.0, "base": None},
                         "normaliser"),
                        ({"search": {"id": "s", "generation": 1, "stage": "fresh",
                                     "normaliser": 1.0}}, "normaliser")):
            problems = check(self.edited(**kw))
            self.assertTrue(any(why in p for p in problems), (kw, problems))
        self.assertEqual(check(self.edited(normaliser=None)), [])

    @unittest.skipIf(jsonschema is None, "jsonschema not installed")
    def test_the_schema_takes_1_or_null_and_nothing_else(self):
        schema = json.loads(Path(SCHEMA).read_text()) if isinstance(SCHEMA, (str, Path)) \
            else SCHEMA
        jsonschema.validate(self.r, schema)
        jsonschema.validate(self.edited(normaliser=None), schema)
        with self.assertRaises(jsonschema.ValidationError):
            jsonschema.validate(self.edited(normaliser=2), schema)


# --- the coverage report's plain path -------------------------------------------------------

def rec(log_weight=0.0, normaliser=1, proposal="q", sha="0", cell=None):
    return {"category": "R2.walker_crossing.dart_out", "cell": cell or {"surface": "dry"},
            "proposal": {"id": proposal, "sha256": sha * 64} if proposal else None,
            "base": {"id": "m.yaml", "sha256": "1" * 64} if proposal else None,
            "log_weight": log_weight, "weight": math.exp(log_weight), "normaliser": normaliser}


def out(failed=False, error=False, unseeded=False, run="r"):
    return {"failed": failed, "contact": False, "error": error, "seeds_not_applied": unseeded,
            "run": run}


def row(items):
    rows = cov.report(items)["layer3"]
    assert len(rows) == 1, rows
    return rows[0]


def tail(rng, n, mu, sd, thr, alpha=0.0):
    """x from alpha N(0, 1) + (1 - alpha) N(mu, sd); log w = log base - log mixture; f = x > thr
    (section 8's setting, as 241's k7_extra_rows.py draws it)."""
    from_base = rng.random(n) < alpha
    x = np.where(from_base, rng.normal(0.0, 1.0, n), rng.normal(mu, sd, n))
    lb = -0.5 * x ** 2 - 0.5 * math.log(2 * math.pi)
    lq = -0.5 * ((x - mu) / sd) ** 2 - math.log(sd) - 0.5 * math.log(2 * math.pi)
    lm = np.logaddexp(math.log(alpha) + lb, math.log1p(-alpha) + lq) if alpha > 0 else lq
    return x, lb - lm, x > thr


def truth(thr):
    return 0.5 * math.erfc(thr / math.sqrt(2))


class Exact(unittest.TestCase):
    """Worked by hand from section 5's formulas."""

    def items(self, w, f, **kw):
        return [(rec(log_weight=math.log(wi), **kw), out(failed=bool(fi), run=str(i)))
                for i, (wi, fi) in enumerate(zip(w, f))]

    def test_five_runs(self):
        # w f = 0.5, 0.5, 0.5, 0, 0.5: p = 2 / 5 = 0.4; deviations 0.1 x4, -0.4: sum of squares
        # 0.2, s^2 = 0.2 / 4 = 0.05, se = sqrt(0.05 / 5) = 0.1; interval 0.4 -+ 0.1959964
        r = row(self.items([0.5] * 5, [1, 1, 1, 0, 1]))
        self.assertEqual(r["estimator"], "plain")
        self.assertEqual(r["n"], 5)
        self.assertEqual(r["draws"], 5)
        self.assertAlmostEqual(r["rate"], 0.4, places=12)
        self.assertAlmostEqual(r["interval"][0], 0.4 - Z * 0.1, places=12)
        self.assertAlmostEqual(r["interval"][1], 0.4 + Z * 0.1, places=12)
        self.assertIn("plain", r["interval_method"])
        self.assertNotIn("clipped", r["interval_method"])
        self.assertEqual(r["estimand"], JOINT)
        self.assertNotIn("conditional", r)
        self.assertNotIn("bracket", r)

    def test_the_lower_end_clips_at_0_and_says_so(self):
        # w = 0.5, 2, 1, 0.25, 4; f = 1, 0, 1, 1, 0: w f = 0.5, 0, 1, 0.25, 0, p = 1.75 / 5 = 0.35;
        # squares 0.0225 + 0.1225 + 0.4225 + 0.01 + 0.1225 = 0.7, s^2 = 0.175,
        # se = sqrt(0.175 / 5) = 0.187083; 0.35 - 1.96 se = -0.0167 < 0: clipped
        r = row(self.items([0.5, 2.0, 1.0, 0.25, 4.0], [1, 0, 1, 1, 0]))
        se = math.sqrt(0.175 / 5)
        self.assertAlmostEqual(r["rate"], 0.35, places=12)
        self.assertEqual(r["interval"][0], 0.0)
        self.assertAlmostEqual(r["interval"][1], 0.35 + Z * se, places=12)
        self.assertIn("clipped at 0", r["interval_method"])

    def test_the_bracket_counts_every_draw(self):
        # judged: w 0.5 x4, f 1, 1, 0, 1, and an unseeded run of w 1 that passed (judged since
        # the testing framework's step 7: seeds not applied enter the rates, marked): sum w f
        # 1.5, sum w 3, the failure share r = 0.5; one error of w 2: every draw n = 6. p fills
        # the error in at r: (1.5 + 2 (0.5)) / 6 = 0.41667 (issue 232, 139). Errors as passes:
        # 1.5 / 6 = 0.25; as failures: (1.5 + 2) / 6 = 0.58333
        items = self.items([0.5] * 4, [1, 1, 0, 1])
        items.append((rec(log_weight=math.log(2.0)), out(error=True, run="e")))
        items.append((rec(log_weight=0.0), out(unseeded=True, run="s")))
        r = row(items)
        self.assertEqual(r["estimator"], "plain")
        self.assertEqual((r["n"], r["draws"]), (5, 6))
        self.assertEqual(r["seeds_not_applied_n"], 1)
        self.assertAlmostEqual(r["rate"], 2.5 / 6, places=12)
        self.assertAlmostEqual(r["bracket"]["low"], 0.25, places=12)
        self.assertAlmostEqual(r["bracket"]["high"], 3.5 / 6, places=12)
        lo, hi = r["bracket"]["interval"]
        self.assertLessEqual(lo, 0.25)
        self.assertGreaterEqual(hi, 0.75)

    def test_no_failures_fall_back_to_wilson_on_kishs_count(self):
        # w = 1, 1, 2, 2: n_eff = 6^2 / 10 = 3.6; Wilson(0, 3.6)'s upper end, by hand:
        # (z^2 / 7.2 + z^2 / 7.2) / (1 + z^2 / 3.6) = (z^2 / 3.6) / (1 + z^2 / 3.6)
        r = row(self.items([1, 1, 2, 2], [0, 0, 0, 0]))
        self.assertEqual(r["estimator"], "plain")
        self.assertEqual(r["rate"], 0.0)
        z2 = Z * Z / 3.6
        self.assertAlmostEqual(r["interval"][1], z2 / (1 + z2), places=12)
        self.assertEqual(r["interval"][0], 0.0)
        self.assertIn("wilson-kish", r["interval_method"])
        self.assertAlmostEqual(r["n_eff"], 3.6, places=12)

    def test_under_100_judged_runs_warns(self):
        r = row(self.items([0.5] * 5, [1, 1, 1, 0, 1]))
        self.assertTrue(r["small_n"])
        many = row(self.items([0.5] * 100, [i % 2 for i in range(100)]))
        self.assertFalse(many["small_n"])

    def test_the_report_text(self):
        items = self.items([0.5] * 4, [1, 1, 0, 1])
        items.append((rec(log_weight=math.log(2.0)), out(error=True, run="e")))
        text = cov.format_report(cov.report(items))
        self.assertIn("plain", text)
        self.assertIn(JOINT, text)
        self.assertIn("bracket", text)
        self.assertIn("n < 100", text)
        self.assertNotIn("conditional", text)
        js = cov.report(items)
        json.dumps(js)   # coverage.json carries the new fields as plain JSON
        self.assertEqual(js["layer3"][0]["estimand"], JOINT)


class Paths(unittest.TestCase):
    """Which cells take the plain path."""

    def test_normaliser_on_only_some_draws_keeps_the_delta_path_and_says_why(self):
        items = [(rec(log_weight=-1.0), out(failed=True, run="a")),
                 (rec(log_weight=0.5, normaliser=None), out(run="b")),
                 (rec(log_weight=0.2), out(failed=True, run="c"))]
        r = row(items)
        self.assertNotEqual(r.get("estimator"), "plain")
        self.assertIn("delta", r["interval_method"])
        self.assertIn("normaliser", r["normaliser_note"])

    def test_an_error_without_the_normaliser_keeps_the_delta_path(self):
        """Every draw counts, errors too."""
        items = [(rec(log_weight=-1.0), out(failed=True, run=str(i))) for i in range(5)]
        items.append((rec(log_weight=0.0, normaliser=None), out(error=True, run="e")))
        self.assertNotEqual(row(items).get("estimator"), "plain")

    def test_two_hashes_under_one_proposal_id_are_refused(self):
        items = [(rec(sha="0"), out(run="a")), (rec(sha="2"), out(run="b"))]
        self.assertIn("more than one proposal", row(items)["refused"])

    def test_a_search_stage_keeps_its_own_path(self):
        items = [(dict(rec(log_weight=-1.0, normaliser=None),
                       search={"id": "s", "generation": 2, "stage": "fresh", "normaliser": 0.5}),
                  out(failed=bool(i % 2), run=str(i))) for i in range(10)]
        r = row(items)
        self.assertNotEqual(r.get("estimator"), "plain")
        self.assertIn("plain likelihood ratio", r["interval_method"])

    def test_cells_without_the_normaliser_are_as_on_main(self):
        """Report rows for a fixture of normaliser-null cells (a weighted cell with an error and
        an unseeded run, a weighted cell with no failure, an unweighted cell), against main's: the
        sha256 of each row's JSON (sort_keys), its floats to 12 significant digits, and of the text
        report. The expected hashes are main's: computed by coverage.py on main, in both
        interpreters, not by this code. Since the testing framework's step 7 a run whose ego
        pilot's seed was not applied enters the rates, marked: so the rows and text here, with
        step 7's additions taken out (each cell's judged, covered, base_mass, seeds_not_applied_n
        and seeds_not_applied_apart, s1 from its seeds_not_applied list, the text's marks), are
        main's for the same fixture with the unseeded run s1 an ordinary judged run (main
        ca2ae33d, GOLDEN_JUDGED). Why 12 digits: the row is byte for
        byte the same on one interpreter, but numpy 1.21 (the host's Python) and numpy 2.3
        (Isaac's, the gate's Isaac-Python lane) differ in the last bits of the same arithmetic,
        the dry cell's rate 0.02536064805529181 against 0.025360648055291795, a relative drift
        near 1e-15, not a change of path."""
        rng = np.random.default_rng(5)
        x = rng.normal(2.0, 1.0, 400)
        lw = (-0.5 * x ** 2) - (-0.5 * (x - 2.0) ** 2)
        old = lambda **kw: {k: v for k, v in rec(**kw).items() if k != "normaliser"}  # noqa: E731
        items = [(old(log_weight=float(w)), out(failed=bool(v > 2), run=str(i)))
                 for i, (v, w) in enumerate(zip(x, lw))]
        items += [(old(log_weight=0.1, cell={"surface": "wet"}), out(run=f"z{i}"))
                  for i in range(30)]
        items += [(old(proposal=None, cell={"surface": "icy"}), out(failed=i % 4 == 0, run=f"u{i}"))
                  for i in range(40)]
        items += [(old(log_weight=-0.3), out(error=True, run="e1")),
                  (old(log_weight=0.2), out(unseeded=True, run="s1"))]
        for it in items:
            it[0]["proposal"] = it[0]["proposal"] and {"id": "q", "sha256": "0" * 64}
        rep = cov.report(items)
        self.assertEqual([r["seeds_not_applied_n"] for r in rep["layer3"]], [1, 0, 0])
        self.assertEqual(rep["layer3"][0]["seeds_not_applied"], ["s1"])
        got = [hashlib.sha256(json.dumps(_round(_as_main(r)), sort_keys=True).encode()).hexdigest()
               for r in rep["layer3"]]
        self.assertEqual(got, GOLDEN_JUDGED)
        # the text: main's, plus one line naming what each path estimates
        text = cov.format_report(rep)
        added = [ln for ln in text.split("\n") if ln.startswith(ESTIMANDS_LINE)]
        self.assertEqual(len(added), 1)
        self.assertIn("P(failure | cell)", added[0])
        marks = [("1 errors, 1 with seeds not applied;", "1 errors, 0 with seeds not applied;"),
                 ("2. conditions (t = 2; a cell or tuple covered at 3 judged runs)",
                  "2. conditions (t = 2)"),
                 ("; 1 seeds not applied (in the rate)", ""),
                 ("seeds not applied (in the rates, marked): s1\n", "")]
        for a, b in marks:
            self.assertEqual(text.count(a), 1, a)
            text = text.replace(a, b)
        main_text = "\n".join(ln for ln in text.split("\n") if not ln.startswith(ESTIMANDS_LINE))
        self.assertEqual(hashlib.sha256(main_text.encode()).hexdigest(),
                         "8670aaf796f9d168d81adec5af96078009084c6add8abbced8fab4ba5629123d")


def _as_main(row):
    """A row as main gives it: step 7's fields taken out, seeds_not_applied main's run list (the
    fixture's judged variant has none)."""
    out = {k: v for k, v in row.items()
           if k not in ("judged", "covered", "base_mass", "seeds_not_applied_n",
                        "seeds_not_applied_apart")}
    out["seeds_not_applied"] = []
    return out


def _round(v):
    if isinstance(v, float):
        return float(f"{v:.12g}")
    if isinstance(v, dict):
        return {k: _round(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_round(x) for x in v]
    return v


# main's rows at 45e9d5db (and still at 603e558a), computed by main's coverage.py in both
# interpreters (they agree), each with one field added by hand, `estimand`: "P(failure | cell)
# under the base (sample-record.md section 5)" (K7 section 9: the non-plain rows say what they
# estimate; 139's review). Without the field they hashed 3fc4c1b2..., 6434b708..., caef05cd...
GOLDEN_ROWS = ["19f16701453a378e17736f92dab7308e0c815569b6f3d2f436c907372dfbbbc0",
               "879b9cad1614dd2442b1ac72eb0a6157242faf19c024b7afd547b3ffdd3a4fd6",
               "93fd92295538c5c3567dcd05ed9af3fb155297f9d41da778636f94b95dae6bf7"]
# main's rows (ca2ae33d, both interpreters) for the same fixture with s1 an ordinary judged run:
# the dry cell's changes (s1 now in its rate), the icy and wet cells' are GOLDEN_ROWS' own
GOLDEN_JUDGED = ["08690e00bc76f5b4724ec883727e18ad090badce9e0c2393dd31c1609f20bad9",
                 GOLDEN_ROWS[1], GOLDEN_ROWS[2]]
ESTIMANDS_LINE = "  estimands: "


class Cells(unittest.TestCase):
    """Issue 232: a batch's draws from one proposal spread over its cells, and the joint
    P(failure and cell) is (1 / N) sum_i w_i f_i 1[cell_i = c] over all N of them, never the
    cell's own draws (that estimates P(F, c) / q(c)). Hand values from the formulas (139's case)."""

    @staticmethod
    def items(cells):
        """cells: [(cell, weight, failed, error)]."""
        return [(rec(log_weight=math.log(w), cell={"surface": c}),
                 out(failed=f, error=e, run=str(i))) for i, (c, w, f, e) in enumerate(cells)]

    def rows(self, items):
        return {r["cell"]["surface"]: r for r in cov.report(items)["layer3"]}

    def test_139s_hand_case(self):
        # base P(c1) = 0.5, the proposal 0.875: 7 draws in c1 (w = 0.5 / 0.875 = 4/7), 1 in c2
        # (w = 0.5 / 0.125 = 4), all failures. N = 8. The joint in c1 is 7 (4/7) / 8 = 0.5, in c2
        # 4 / 8 = 0.5; they sum to 1 = P(failure). (Dividing by the cell's draws gave 4/7 and 4.)
        r = self.rows(self.items([("c1", 4 / 7, True, False)] * 7 + [("c2", 4.0, True, False)]))
        self.assertAlmostEqual(r["c1"]["rate"], 0.5, places=12)
        self.assertAlmostEqual(r["c2"]["rate"], 0.5, places=12)
        self.assertEqual((r["c1"]["batch_draws"], r["c2"]["batch_draws"]), (8, 8))
        self.assertEqual((r["c1"]["n"], r["c2"]["n"]), (7, 1))
        for c in ("c1", "c2"):
            self.assertEqual(r[c]["estimand"], JOINT)

    def test_the_interval_is_over_the_batchs_draws(self):
        # y = w f 1[cell = c] over the 8 draws. c1: y = 4/7 x7 and 0: mean 0.5; squares
        # 7 (1/14)^2 + 0.25 = 2/7, s^2 = (2/7) / 7, se = sqrt(s^2 / 8) = 1/14. c2: y = 0 x7 and 4:
        # mean 0.5; squares 7 (0.25) + 12.25 = 14, s^2 = 2, se = 0.5: 0.5 -+ 0.98, clipped at 0.
        r = self.rows(self.items([("c1", 4 / 7, True, False)] * 7 + [("c2", 4.0, True, False)]))
        self.assertAlmostEqual(r["c1"]["interval"][0], 0.5 - Z / 14, places=12)
        self.assertAlmostEqual(r["c1"]["interval"][1], 0.5 + Z / 14, places=12)
        self.assertEqual(r["c2"]["interval"][0], 0.0)
        self.assertAlmostEqual(r["c2"]["interval"][1], min(1.0, 0.5 + Z * 0.5), places=12)
        self.assertIn("clipped at 0", r["c2"]["interval_method"])

    def test_errors_stay_in_n_and_the_bracket_uses_it(self):
        # the hand case plus an error in c2 of w = 4: N = 9. An error's cell is known, so it is
        # filled in at its own cell's failure share r_c = sum_judged w f / sum_judged w (139):
        # p_c = (sum_judged w f + sum_errors w r_c) / N. c1 has none: 7 (4/7) / 9 = 4/9, exactly
        # its bracket. c2: r = 4 / 4 = 1, p = (4 + 4 (1)) / 9 = 8/9, its bracket's high end; the
        # bracket over all 9: the error as a pass 4/9, as a failure 8/9.
        cells = [("c1", 4 / 7, True, False)] * 7 + [("c2", 4.0, True, False),
                                                    ("c2", 4.0, False, True)]
        r = self.rows(self.items(cells))
        self.assertEqual(r["c1"]["batch_draws"], 9)
        self.assertAlmostEqual(r["c1"]["rate"], 4 / 9, places=12)
        self.assertAlmostEqual(r["c2"]["rate"], 8 / 9, places=12)
        self.assertAlmostEqual(r["c2"]["bracket"]["low"], 4 / 9, places=12)
        self.assertAlmostEqual(r["c2"]["bracket"]["high"], 8 / 9, places=12)
        self.assertNotIn("bracket", r["c1"])

    def test_every_cells_rate_lies_in_its_bracket(self):
        """low <= p <= high for every cell, over random batches with errors in some cells only
        (dividing by the batch's judged draws put a cell without errors outside its own bracket;
        139's review)."""
        rng = np.random.default_rng(2320)
        for _ in range(50):
            cells = []
            for _ in range(int(rng.integers(20, 120))):
                c = str(rng.integers(0, 4))
                cells.append((c, float(rng.uniform(0.05, 5.0)), bool(rng.random() < 0.3),
                              bool(c in "02" and rng.random() < 0.2)))
            for x in self.rows(self.items(cells)).values():
                if x["rate"] is None:
                    continue
                lo, hi = (x["bracket"]["low"], x["bracket"]["high"]) if "bracket" in x else (
                    x["rate"], x["rate"])
                self.assertLessEqual(lo - 1e-12, x["rate"])
                self.assertLessEqual(x["rate"], hi + 1e-12)

    def test_two_categories_on_one_proposal_are_two_batches(self):
        """A batch is one scenario's, so one category's: two categories drawn from the same
        proposal file and base count their own N each (139's review). Category A: 3 draws of
        w = 1, f = 1, 1, 0: p = 2/3. Category B: 1 draw of w = 1, f = 1: p = 1. Pooled, N = 4 gave
        2/4 and 1/4."""
        items = []
        for i, (cat, f) in enumerate((("R1.rear_end.lead_brakes", True),
                                      ("R1.rear_end.lead_brakes", True),
                                      ("R1.rear_end.lead_brakes", False),
                                      ("R2.walker_crossing.dart_out", True))):
            r = rec(log_weight=0.0)
            r["category"] = cat
            items.append((r, out(failed=f, run=str(i))))
        rows = {x["category"]: x for x in cov.report(items)["layer3"]}
        self.assertAlmostEqual(rows["R1.rear_end.lead_brakes"]["rate"], 2 / 3, places=12)
        self.assertEqual(rows["R1.rear_end.lead_brakes"]["batch_draws"], 3)
        self.assertAlmostEqual(rows["R2.walker_crossing.dart_out"]["rate"], 1.0, places=12)
        self.assertEqual(rows["R2.walker_crossing.dart_out"]["batch_draws"], 1)

    def test_the_cells_joints_sum_to_the_batchs_estimate(self):
        """Pure arithmetic: sum over cells of (1/N) sum_cell w f = (1/N) sum_all w f."""
        rng = np.random.default_rng(232)
        cells = [(str(rng.integers(0, 3)), float(rng.uniform(0.1, 3.0)), bool(rng.random() < 0.3),
                  False) for _ in range(300)]
        r = self.rows(self.items(cells))
        total = sum(w * f for _, w, f, _ in cells) / len(cells)
        self.assertAlmostEqual(sum(x["rate"] for x in r.values()), total, places=12)

    def sim(self, q_c, seed):
        """The simulation of issue 232: failure x > 2, the base x ~ N(0, 1) drawn from N(2.5, 1);
        a cell variable c, independent of x, base P(c) = 0.3, drawn with probability q_c."""
        rng = np.random.default_rng(seed)
        n = 20000
        x = rng.normal(2.5, 1.0, n)
        c = rng.random(n) < q_c
        lw = (-0.5 * x ** 2) - (-0.5 * (x - 2.5) ** 2) + np.where(
            c, math.log(0.3 / q_c), math.log(0.7 / (1 - q_c)))
        items = [(rec(log_weight=float(w), cell={"surface": "c" if ci else "not_c"}),
                  out(failed=bool(xi > 2), run=str(i)))
                 for i, (xi, ci, w) in enumerate(zip(x, c, lw))]
        return self.rows(items)

    def test_a_proposal_that_moves_the_cell_variable(self):
        # q(c) = 0.8 against the base's 0.3: the joints are 0.3 p and 0.7 p, p = P(x > 2)
        p = truth(2.0)
        r = self.sim(0.8, seed=2321)
        for cell, mass in (("c", 0.3), ("not_c", 0.7)):
            x = r[cell]
            self.assertEqual(x["estimand"], JOINT)
            self.assertGreater(x["interval"][1], p * mass)
            self.assertLess(x["interval"][0], p * mass)
            self.assertLess(abs(x["rate"] - p * mass), 0.15 * p * mass, cell)

    def test_a_proposal_that_leaves_the_cell_variable_as_the_base(self):
        # q(c) = 0.3, the base's: the joints are still 0.3 p and 0.7 p, not p (the conditional)
        p = truth(2.0)
        r = self.sim(0.3, seed=2322)
        for cell, mass in (("c", 0.3), ("not_c", 0.7)):
            self.assertLess(abs(r[cell]["rate"] - p * mass), 0.15 * p * mass, cell)
            self.assertGreater(abs(r[cell]["rate"] - p), 0.2 * p, cell)


COND = "P(failure | cell) under the base (sample-record.md section 5)"


class Labels(unittest.TestCase):
    """K7 section 9: each row names what it estimates (139's review, 2026-12-02)."""

    def rows(self, items):
        return {r["cell"]["surface"]: r for r in cov.report(items)["layer3"]}

    def test_the_unweighted_and_self_normalised_rows_estimate_the_conditional(self):
        unweighted = [(rec(proposal=None, normaliser=None, cell={"surface": "u"}),
                       out(failed=i % 3 == 0, run=f"u{i}")) for i in range(9)]
        sn = [(rec(log_weight=-0.5 * (i % 4), normaliser=None, cell={"surface": "s"}),
               out(failed=i % 2 == 0, run=f"s{i}")) for i in range(12)]
        sn0 = [(rec(log_weight=-0.5 * (i % 4), normaliser=None, sha="2", proposal="q2",
                    cell={"surface": "z"}), out(run=f"z{i}")) for i in range(12)]
        r = self.rows(unweighted + sn + sn0)
        for c in ("u", "s", "z"):
            self.assertEqual(r[c]["estimand"], COND, c)
        self.assertIn("upper bound", r["z"]["interval_method"])     # k = 0: Wilson-Kish

    def test_a_plain_rows_estimand_and_conditional_are_unchanged(self):
        items = [(dict(rec(log_weight=math.log(0.5)), cell_mass=0.5), out(failed=f, run=str(i)))
                 for i, f in enumerate([True, True, True, False, True])]
        r = self.rows(items)["dry"]
        self.assertEqual(r["estimand"], JOINT)
        self.assertEqual(r["conditional"]["estimand"], COND)

    def test_a_refused_row_and_an_empty_cell_carry_no_estimand(self):
        mixed = [(rec(proposal=None, normaliser=None, cell={"surface": "m"}), out(run="a")),
                 (rec(log_weight=-1.0, normaliser=None, cell={"surface": "m"}), out(run="b"))]
        empty = [(rec(proposal=None, normaliser=None, cell={"surface": "e"}),
                  out(error=True, run=f"e{i}")) for i in range(3)]
        r = self.rows(mixed + empty)
        self.assertIn("refused", r["m"])
        self.assertNotIn("estimand", r["m"])
        self.assertEqual(r["e"]["n"], 0)
        self.assertNotIn("estimand", r["e"])

    def test_a_search_stages_row_is_labelled_the_joint(self):
        """Issue 311: search.normaliser is against the full base, so the fresh stage's plain
        estimate is P(failure and cell)."""
        items = [(dict(rec(log_weight=-1.0, normaliser=None),
                       search={"id": "s", "generation": 2, "stage": "fresh", "normaliser": 0.5}),
                  out(failed=bool(i % 2), run=str(i))) for i in range(10)]
        self.assertEqual(self.rows(items)["dry"]["estimand"], cov.JOINT)


class Rows(unittest.TestCase):
    """Section 8's rows on the plain path, 200 repetitions each, seeds named. Each row's
    measured coverage (2000 repetitions) is in the comment."""

    REPS = 200

    def run_row(self, seed, n, mu, sd, thr, alpha=0.0, errors=None):
        rng = np.random.default_rng(seed)
        p = truth(thr)
        hit = hit_bracket = 0
        est, small = [], []
        for _ in range(self.REPS):
            x, lw, f = tail(rng, n, mu, sd, thr, alpha)
            err = np.zeros(n, bool)
            if errors == "random":
                err = rng.random(n) < 0.05
            elif errors == "extreme":
                err[np.argsort(-x)[: int(round(0.05 * n))]] = True
            items = [(rec(log_weight=float(w)), out(failed=bool(fi), error=bool(e), run=str(i)))
                     for i, (w, fi, e) in enumerate(zip(lw, f, err))]
            r = row(items)
            self.assertEqual(r["estimator"], "plain")
            lo, hi = r["interval"]
            hit += lo <= p <= hi
            est.append(r["rate"])
            small.append(r["small_n"])
            if errors:
                blo, bhi = r["bracket"]["interval"]
                hit_bracket += blo <= p <= bhi
        return {"coverage": hit / self.REPS, "bracket": hit_bracket / self.REPS,
                "mean": float(np.mean(est)), "se": float(np.std(est) / math.sqrt(self.REPS)),
                "truth": p, "small_n": all(small)}

    def test_n2_5_1(self):
        # section 8: plain 0.94, 0.95 (n 200, 1000) on N(2.5, 1), threshold 2
        r = self.run_row(seed=2501, n=1000, mu=2.5, sd=1.0, thr=2.0)
        self.assertGreaterEqual(r["coverage"], 0.90)
        self.assertLess(abs(r["mean"] - r["truth"]), 3 * r["se"])

    def test_n2_0_7(self):
        # section 8: plain 0.95, 0.94 on N(2, 0.7), threshold 2 (delta: 0.66, 0.64)
        r = self.run_row(seed=2007, n=1000, mu=2.0, sd=0.7, thr=2.0)
        self.assertGreaterEqual(r["coverage"], 0.90)
        self.assertLess(abs(r["mean"] - r["truth"]), 3 * r["se"])

    def test_defensive_mixtures(self):
        # 241's rows: alpha 0.1 on N(2, 0.7) (thr 2) 0.953, 0.950; on N(3, 1) (thr 3) 0.940, 0.949
        for seed, mu, sd, thr in ((7021, 2.0, 0.7, 2.0), (7031, 3.0, 1.0, 3.0)):
            r = self.run_row(seed=seed, n=1000, mu=mu, sd=sd, thr=thr, alpha=0.1)
            self.assertGreaterEqual(r["coverage"], 0.90, (mu, sd))

    def test_errors_at_random(self):
        # 241's row: 5 % errors at random, plain on the judged runs 0.932 to 0.953 (N(2.5, 1))
        r = self.run_row(seed=5025, n=1000, mu=2.5, sd=1.0, thr=2.0, errors="random")
        self.assertGreaterEqual(r["coverage"], 0.90)
        self.assertGreaterEqual(r["bracket"], 0.90)

    def test_errors_at_the_largest_x(self):
        # 241's row, N(2.5, 1), errors at the largest x (failures, small weights): plain 0.935 at
        # n 200 and 0.838 at n 1000, where its interval is narrow enough to show the bias; the
        # bracket covered 0.939 to 0.971. So plain is pinned at n 200 only, the bracket at 1000
        r = self.run_row(seed=5125, n=200, mu=2.5, sd=1.0, thr=2.0, errors="extreme")
        self.assertGreaterEqual(r["coverage"], 0.90)
        r = self.run_row(seed=5126, n=1000, mu=2.5, sd=1.0, thr=2.0, errors="extreme")
        self.assertGreaterEqual(r["bracket"], 0.90)

    def test_n_50(self):
        # 241's rows at n = 50: plain 0.932, 0.914, 0.940 on N(2.5, 1), N(3, 1), N(2, 0.7)
        for seed, mu, sd, thr in ((5001, 2.5, 1.0, 2.0), (5002, 3.0, 1.0, 3.0),
                                  (5003, 2.0, 0.7, 2.0)):
            r = self.run_row(seed=seed, n=50, mu=mu, sd=sd, thr=thr)
            self.assertGreaterEqual(r["coverage"], 0.85, (mu, sd))
            self.assertTrue(r["small_n"])


if __name__ == "__main__":
    unittest.main()
