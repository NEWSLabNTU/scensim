"""Testing framework step 5 (docs/design/testing-framework.md sections 2.4, 9 and 11; plan task
7): the claim's validity gates.

- the gate scalar: each run's minimum, over the claim's safety requirements, of robustness /
  scale;
- the harness gate: void when a cell's (or the claim's) one-sided 95 % Clopper-Pearson lower
  bound on its harness rate exceeds the cap; 1 of 5 gives 0.0102, under a 2 % cap;
- the exchangeability gate: permutation tests on the scalar, early half against late half within
  each stack (the late half takes the middle run on odd n) and one k-sample test across stacks,
  sharing level 0.01 by Bonferroni; ties (every scalar clipped at one cap) give p = 1."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler.gates import (  # noqa: E402
    GATE_CLIP, cp_lower, exchangeability_gate, gate_scalar, halves, harness_gate)


class Scalar(unittest.TestCase):
    def test_min_of_scaled(self):
        self.assertAlmostEqual(gate_scalar({"no_contact": 2.0, "ttc_min": 0.5},
                                           {"no_contact": 4.0, "ttc_min": 0.25}), 0.5)
        self.assertAlmostEqual(gate_scalar({"no_contact": -1.0, "ttc_min": 0.5},
                                           {"no_contact": 2.0, "ttc_min": 1.0}), -0.5)

    def test_gate_scalar_clipped(self):
        # T1's no_contact is +inf with nobody to touch: clipped to GATE_CLIP before the minimum
        self.assertEqual(GATE_CLIP, 10)
        ones = {"no_contact": 1.0, "ttc_min": 1.0}
        self.assertEqual(gate_scalar({"no_contact": math.inf, "ttc_min": 50.0}, ones), 10.0)
        self.assertEqual(gate_scalar({"no_contact": math.inf, "ttc_min": -30.0}, ones), -10.0)
        self.assertEqual(gate_scalar({"no_contact": math.inf}, {"no_contact": 2.0}), 10.0)
        self.assertEqual(gate_scalar({"no_contact": math.inf, "ttc_min": 0.5},
                                     {"no_contact": 2.0, "ttc_min": 1.0}), 0.5)
        self.assertEqual(gate_scalar({"no_contact": -50.0}, {"no_contact": 2.0}), -10.0)
        self.assertEqual(gate_scalar({"no_contact": 30.0}, {"no_contact": 2.0}), 10.0)

    def test_inf_runs_go_through_the_gate(self):
        scalars = [gate_scalar({"no_contact": math.inf}, {"no_contact": 1.0})] * 60
        g = exchangeability_gate({"seat0": scalars}, permutations=500)
        self.assertFalse(g["void"])
        self.assertEqual([t["p"] for t in g["tests"]], [1.0])
        mixed = [gate_scalar({"no_contact": r}, {"no_contact": 1.0})
                 for r in [math.inf, 3.0] * 30]
        g = exchangeability_gate({"seat0": mixed, "seat1": mixed[::-1]}, permutations=500)
        self.assertFalse(g["void"])

    def test_nan_refused(self):
        with self.assertRaises(ValueError):
            gate_scalar({"no_contact": math.nan}, {"no_contact": 1.0})

    def test_missing_scale_refused(self):
        with self.assertRaises(ValueError) as e:
            gate_scalar({"no_contact": 1.0, "ttc_min": 1.0}, {"no_contact": 1.0})
        self.assertIn("ttc_min", str(e.exception))

    def test_no_requirement_refused(self):
        with self.assertRaises(ValueError):
            gate_scalar({}, {})


class Harness(unittest.TestCase):
    def test_cp_lower_one_of_five(self):
        self.assertAlmostEqual(cp_lower(1, 5), 0.0102, delta=1e-4)
        self.assertEqual(cp_lower(0, 50), 0.0)
        # against the binomial: P(X >= 1 | n 5, p = lower) = 0.05
        p = cp_lower(1, 5)
        self.assertAlmostEqual(1 - (1 - p) ** 5, 0.05, places=9)

    def test_harness_small_cell_not_void(self):
        g = harness_gate({"night": 1, "day": 0}, {"night": 5, "day": 300}, 0.02)
        self.assertFalse(g["void"])
        self.assertEqual(g["cells"]["night"]["k"], 1)
        self.assertEqual(g["cells"]["night"]["n"], 5)
        self.assertAlmostEqual(g["cells"]["night"]["lower"], 0.0102, delta=1e-4)
        self.assertEqual(g["overall"], {"k": 1, "n": 305})

    def test_harness_bad_cell_void(self):
        g = harness_gate({"night": 8, "day": 0}, {"night": 20, "day": 1000}, 0.02)
        self.assertTrue(g["void"])
        self.assertLess(g["overall"]["k"] / g["overall"]["n"], 0.02)
        self.assertGreater(g["cells"]["night"]["lower"], 0.02)

    def test_harness_overall_void(self):
        # every cell under the cap on its own, the claim over it: 4 of 100 in each of 5 cells
        cells = {f"c{i}": 4 for i in range(5)}
        g = harness_gate(cells, {c: 100 for c in cells}, 0.01)
        self.assertTrue(all(c["lower"] > 0.01 for c in g["cells"].values()))
        g = harness_gate(cells, {c: 100 for c in cells}, 0.015)
        self.assertFalse(any(c["lower"] > 0.015 for c in g["cells"].values()))
        self.assertGreater(cp_lower(20, 500), 0.015)
        self.assertTrue(g["void"])

    def test_harness_cell_without_runs_refused(self):
        with self.assertRaises(ValueError):
            harness_gate({"night": 1}, {"night": 0}, 0.02)
        with self.assertRaises(ValueError):
            harness_gate({"night": 1}, {}, 0.02)


class Exchangeability(unittest.TestCase):
    def test_gate_ties_and_odd_n(self):
        g = exchangeability_gate({"seat0": [0.7] * 299})
        self.assertFalse(g["void"])
        self.assertEqual([t["p"] for t in g["tests"]], [1.0])
        # the 150th run (index 149) is in the late half: 149 early, 150 late
        self.assertEqual(halves(299), 149)
        self.assertEqual(halves(300), 150)
        g = exchangeability_gate({"seat0": [0.7] * 150, "seat1": [0.7] * 151})
        self.assertFalse(g["void"])
        self.assertEqual([t["p"] for t in g["tests"]], [1.0, 1.0, 1.0])

    def test_tests_named_and_level_split(self):
        rng = np.random.default_rng(3)
        g = exchangeability_gate({"seat0": list(rng.normal(size=40)),
                                  "seat1": list(rng.normal(size=40))}, permutations=500)
        self.assertEqual([t["name"] for t in g["tests"]],
                         ["early_late:seat0", "early_late:seat1", "stacks"])
        self.assertAlmostEqual(g["level_each"], 0.01 / 3)
        g = exchangeability_gate({"seat0": list(rng.normal(size=40))}, permutations=500)
        self.assertEqual([t["name"] for t in g["tests"]], ["early_late:seat0"])
        self.assertAlmostEqual(g["level_each"], 0.01)

    def test_seeded(self):
        rng = np.random.default_rng(4)
        s = {"seat0": list(rng.normal(size=30)), "seat1": list(rng.normal(size=30))}
        self.assertEqual(exchangeability_gate(s, permutations=300),
                         exchangeability_gate(s, permutations=300))

    def test_a_stack_of_one_run_has_no_halves(self):
        g = exchangeability_gate({"seat0": [1.0] * 50, "seat1": [1.0]}, permutations=200)
        self.assertEqual([t["name"] for t in g["tests"]], ["early_late:seat0", "stacks"])

    def test_step_change_voids(self):
        x = [0.0] * 50 + [1.0] * 50
        g = exchangeability_gate({"seat0": x}, permutations=2000)
        self.assertTrue(g["void"])
        self.assertLess(g["tests"][0]["p"], 0.001)

    def test_no_runs_refused(self):
        with self.assertRaises(ValueError):
            exchangeability_gate({})


class Step5Acceptance(unittest.TestCase):
    """Seed 0, 1000 permutations a test: i.i.d. normal scalars on one stack (299) and on two
    (150 + 150) are voided in at most 0.02 of 2000 repetitions (0.01 expected, its 3-sigma band);
    a step of one standard deviation between the halves, or between the stacks, voids in at least
    0.95 of 200."""

    def test_step5_acceptance(self):
        rng = np.random.default_rng(0)
        one = two = 0
        for r in range(2000):
            one += exchangeability_gate({"s": list(rng.normal(size=299))}, permutations=1000,
                                        seed=r)["void"]
            two += exchangeability_gate({"a": list(rng.normal(size=150)),
                                         "b": list(rng.normal(size=150))},
                                        permutations=1000, seed=r)["void"]
        self.assertLessEqual(one / 2000, 0.02)
        self.assertLessEqual(two / 2000, 0.02)

        halves_hit = stacks_hit = 0
        for r in range(200):
            x = rng.normal(size=299)
            x[halves(299):] += 1.0
            halves_hit += exchangeability_gate({"s": list(x)}, permutations=1000, seed=r)["void"]
            a, b = rng.normal(size=150), rng.normal(size=150) + 1.0
            rng.shuffle(a), rng.shuffle(b)
            stacks_hit += exchangeability_gate({"a": list(a), "b": list(b)}, permutations=1000,
                                               seed=r)["void"]
        self.assertGreaterEqual(halves_hit / 200, 0.95)
        self.assertGreaterEqual(stacks_hit / 200, 0.95)


if __name__ == "__main__":
    unittest.main()
