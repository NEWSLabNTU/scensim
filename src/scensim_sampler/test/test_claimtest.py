"""Testing framework step 4 (docs/design/testing-framework.md sections 2.4 and 11; plan task 6):
the claim's zero-failure test and mixture e-process, with the Bonferroni family.

- zero-failure: n = ceil(ln a' / ln(1 - p0)), a' = a / (m + 1); holds at run n with no failure,
  not shown at the first failure.
- mixture (uniform prior over p1 in [0, p0]): holds when e >= 1/a', not shown at its budget;
  refuted when the mirror mixture (uniform over p1 in [p0, 1]) reaches 1/a'.
- both in log space: p0^k (1 - p0)^(n - k) is below 1e-308 near n = 70 000 at p0 = 0.01
  (the plan's review focus 4).

The counts (299, 368, 408, 459; 59, 72, 80, 90; the mixture's 449, 683, 882 and 535) are the
spec's section 2.4 and 11."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler.claimtest import (  # noqa: E402
    Test, family_alpha, log_mixture_e, log_refute_e, zero_failure_n)

LOG20 = math.log(20.0)


def first_reach(k, p0, alpha_prime):
    """The first n at which the mixture with k failures reaches 1/alpha'."""
    n = k
    while log_mixture_e(n, k, p0) < math.log(1.0 / alpha_prime):
        n += 1
    return n


class ZeroFailure(unittest.TestCase):
    def test_zero_failure_counts(self):
        for p0, want in ((0.01, (299, 368, 408, 459)), (0.05, (59, 72, 80, 90))):
            got = tuple(zero_failure_n(p0, family_alpha(0.05, m)) for m in (0, 1, 2, 4))
            self.assertEqual(got, want, p0)

    def test_family_alpha(self):
        self.assertEqual(family_alpha(0.05, 0), 0.05)
        self.assertAlmostEqual(family_alpha(0.05, 4), 0.01)

    def test_zero_failure_stops(self):
        t = Test("zero_failure", 0.01, 0.05, None)
        states = [t.step("passed") for _ in range(299)]
        self.assertEqual(states[:-1], ["open"] * 298)
        self.assertEqual(states[-1], "holds")
        self.assertEqual(t.step("passed"), "holds")
        self.assertEqual(t.step("failed"), "holds")

        t = Test("zero_failure", 0.01, 0.05, None)
        for _ in range(10):
            self.assertEqual(t.step("passed"), "open")
        self.assertEqual(t.step("failed"), "not_shown")
        for f in (False, True, False):
            self.assertEqual(t.step("failed" if f else "passed"), "not_shown")

    def test_zero_failure_with_one_cell(self):
        t = Test("zero_failure", 0.01, family_alpha(0.05, 1), None)
        states = [t.step("passed") for _ in range(368)]
        self.assertEqual(states.index("holds"), 367)

    def test_zero_failure_refuses_a_budget(self):
        with self.assertRaises(ValueError):
            Test("zero_failure", 0.01, 0.05, 500)


class Mixture(unittest.TestCase):
    def test_mixture_log_space_large_n(self):
        v = log_mixture_e(100000, 0, 0.01)
        self.assertTrue(math.isfinite(v))
        self.assertGreater(v, LOG20)
        # with failures as well, and the mirror
        for k in (1, 10, 500, 1000):
            self.assertTrue(math.isfinite(log_mixture_e(100000, k, 0.01)), k)
        self.assertTrue(math.isfinite(log_refute_e(100000, 2000, 0.01)))
        self.assertGreater(log_refute_e(100000, 2000, 0.01), LOG20)

    def test_mixture_at_zero_runs_is_one(self):
        self.assertAlmostEqual(log_mixture_e(0, 0, 0.01), 0.0, places=12)
        self.assertAlmostEqual(log_refute_e(0, 0, 0.01), 0.0, places=12)

    def test_mixture_against_quadrature(self):
        # (1/p0) int_0^p0 p^k (1-p)^(n-k) dp / (p0^k (1-p0)^(n-k)), small n, by the midpoint rule
        for n, k, p0 in ((40, 0, 0.05), (60, 2, 0.05), (30, 3, 0.2)):
            m = 200000
            p = (np.arange(m) + 0.5) / m * p0
            lik = np.exp(k * np.log(p) + (n - k) * np.log1p(-p))
            want = math.log(lik.mean() / (p0 ** k * (1 - p0) ** (n - k)))
            self.assertAlmostEqual(log_mixture_e(n, k, p0), want, places=6)
            q = p0 + (np.arange(m) + 0.5) / m * (1 - p0)
            lik = np.exp(k * np.log(q) + (n - k) * np.log1p(-q))
            want = math.log(lik.mean() / (p0 ** k * (1 - p0) ** (n - k)))
            self.assertAlmostEqual(log_refute_e(n, k, p0), want, places=6)

    def test_mixture_holds_and_budget(self):
        t = Test("mixture", 0.01, 0.05, 1000)
        states = [t.step("passed") for _ in range(449)]
        self.assertEqual(states.index("holds"), 448)
        t = Test("mixture", 0.01, 0.05, 300)
        states = [t.step("passed") for _ in range(300)]
        self.assertEqual(states[-1], "not_shown")
        self.assertEqual(states[:-1], ["open"] * 299)
        self.assertEqual(t.step("passed"), "not_shown")

    def test_unattributed_by_verdict(self):
        # counted by verdict (spec section 2.4): an unattributed error is a failure toward holds
        # and a pass toward refuted, so input of only those neither holds nor refutes
        t = Test("mixture", 0.05, 0.05, 2000)
        states = [t.step("unattributed") for _ in range(2000)]
        self.assertNotIn("holds", states)
        self.assertNotIn("refuted", states)
        self.assertEqual(states[-1], "not_shown")
        # only pilot errors at p0 0.05: refuted (at once: e = (1 + p0) / (2 p0) = 10.5 after
        # one, then more)
        t = Test("mixture", 0.05, 0.05, 2000)
        states = [t.step("pilot") for _ in range(20)]
        self.assertIn("refuted", states)
        self.assertNotIn("holds", states)
        # one of each on run 1 at p0 0.01: a pilot error refutes (e = 50.5), an unattributed
        # one does not
        t = Test("mixture", 0.01, 0.05, 1000)
        self.assertEqual(t.step("pilot"), "refuted")
        t = Test("mixture", 0.01, 0.05, 1000)
        self.assertEqual(t.step("unattributed"), "open")
        # a judged failure counts on both sides, as a pilot error does
        t = Test("mixture", 0.01, 0.05, 1000)
        self.assertEqual(t.step("failed"), "refuted")

    def test_zero_failure_any_failure_class(self):
        for o in ("failed", "pilot", "unattributed"):
            t = Test("zero_failure", 0.05, 0.05, None)
            self.assertEqual(t.step("passed"), "open")
            self.assertEqual(t.step(o), "not_shown", o)

    def test_unknown_outcome_refused(self):
        t = Test("mixture", 0.05, 0.05, 100)
        for o in (True, "error", "harness", None):
            with self.assertRaises(ValueError):
                t.step(o)

    def test_mixture_needs_a_budget(self):
        with self.assertRaises(ValueError):
            Test("mixture", 0.01, 0.05, None)

    def test_unknown_kind_refused(self):
        with self.assertRaises(ValueError):
            Test("sprt", 0.01, 0.05, 100)

    def test_mixture_refuted(self):
        # one failure in five at p0 = 0.01: the mirror reaches 20 and the claim is refuted
        t = Test("mixture", 0.01, 0.05, 1000)
        out = "open"
        i = 0
        while out == "open":
            i += 1
            out = t.step("failed" if i % 5 == 0 else "passed")
        self.assertEqual(out, "refuted")
        self.assertLess(i, 100)
        self.assertEqual(t.step("passed"), "refuted")


class Step4Acceptance(unittest.TestCase):
    def test_step4_acceptance(self):
        # the mixture first reaches log 20 at 449, 683, 882 runs with 0, 1, 2 failures; 535 with
        # 0 failures and one critical cell
        self.assertEqual([first_reach(k, 0.01, 0.05) for k in (0, 1, 2)], [449, 683, 882])
        self.assertEqual(first_reach(0, 0.01, family_alpha(0.05, 1)), 535)
        # the Test class stops there too, the failures at runs 50 and 100 (one in the first run
        # alone would refute: the mirror is 50.5 after 1 run with 1 failure, 22.1 after 10)
        for k, want in ((1, 683), (2, 882)):
            t = Test("mixture", 0.01, 0.05, 2000)
            states = [t.step("failed" if i in (49, 99)[:k] else "passed") for i in range(want)]
            self.assertEqual(states.index("holds"), want - 1, k)

        # 10^4 simulated claims at true p = p0 = 0.05 (seed 0): the share that hold is at most
        # alpha for both kinds
        p0, alpha, reps, budget = 0.05, 0.05, 10_000, 600
        rng = np.random.default_rng(0)
        fails = rng.random((reps, budget)) < p0
        n0 = zero_failure_n(p0, alpha)
        zf_hold = float(np.mean(~fails[:, :n0].any(axis=1)))
        self.assertLessEqual(zf_hold, alpha)
        # the mixture, vectorised: a claim that ever reaches 1/alpha within the budget, refuted
        # or not first (an upper bound on the share that hold)
        k = np.cumsum(fails, axis=1)
        n = np.broadcast_to(np.arange(1, budget + 1), k.shape)
        le = log_mixture_e(n, k, p0)
        mix_hold = float(np.mean((le >= math.log(1 / alpha)).any(axis=1)))
        self.assertLessEqual(mix_hold, alpha)
        lr = log_refute_e(n, k, p0)
        refuted = float(np.mean((lr >= math.log(1 / alpha)).any(axis=1)))
        self.assertLessEqual(refuted, alpha)
        # the Test class agrees with the vectorised path on the first 300 claims
        for r in range(300):
            zt, mt = Test("zero_failure", p0, alpha, None), Test("mixture", p0, alpha, budget)
            zs = ms = "open"
            for f in fails[r]:
                o = "failed" if f else "passed"
                zs, ms = zt.step(o), mt.step(o)
            self.assertEqual(zs == "holds", not fails[r, :n0].any(), r)
            hit = np.nonzero((le[r] >= math.log(20)) | (lr[r] >= math.log(20)))[0]
            if hit.size == 0:
                self.assertEqual(ms, "not_shown", r)
            else:
                self.assertEqual(ms, "holds" if le[r, hit[0]] >= math.log(20) else "refuted", r)


if __name__ == "__main__":
    unittest.main()
