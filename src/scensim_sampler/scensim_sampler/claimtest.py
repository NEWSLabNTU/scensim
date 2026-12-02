"""The claim's tests (docs/design/testing-framework.md sections 2.4 and 11, step 4): the
zero-failure test and the mixture e-process, with the Bonferroni family, stepped after every run.

A claim says the pilot's failure rate is at most p0. Its runs are Bernoulli trials, and each test
is an e-process against the null p > p0 (or p >= p0):

- **zero-failure**: n = ceil(ln a' / ln(1 - p0)) runs, a' = a / (m + 1). It is the e-process with
  p1 = 0: it holds at run n with no failure and is not shown at the first failure.
- **mixture**: e = (1/p0) int_0^p0 p^k (1 - p)^(n - k) dp / (p0^k (1 - p0)^(n - k)), the
  likelihood ratio averaged over a uniform prior on p1 in [0, p0]. It holds when e >= 1/a', and is
  not shown at a budget declared before the first run.
- **refuted** (the rate is above p0): the mirror mixture, uniform over p1 in [p0, 1], reaching
  1/a'. Under any p <= p0 it is a nonnegative supermartingale, so by Ville's inequality a claim
  whose rate is at most p0 is refuted with probability at most a'. "Refuted" can come from a
  single early failure (one in the first run gives e = (1 + p0) / (2 p0), 50.5 at p0 0.01): it
  means P(fail) > p0 at confidence 1 - a', not an estimate of the failure rate; the report's
  rate line beside it gives the size.
- **Errors by verdict** (section 2.4, 139's review): a run's outcome is passed, failed (judged),
  or an error of class pilot or unattributed (harness errors are excluded before the test).
  Toward holds every failure and error counts as a failure; toward refuted an unattributed
  error counts as a pass. Each verdict takes the conservative reading of an error whose class
  may be wrong: one unattributed error on run 1 does not refute.

Both mixtures are computed in log space: p0^k (1 - p0)^(n - k) is below 1e-308 near n = 70 000
at p0 = 0.01. The integrals are incomplete beta functions, betainc(k + 1, n - k + 1, p0) *
beta(k + 1, n - k + 1) for [0, p0] and its complement, taken as betainc(n - k + 1, k + 1,
1 - p0), for [p0, 1]. A log e of -inf means e underflowed to 0: the data are far on the other
side, and the test does not stop there. The log functions take numpy arrays too."""
import math

import numpy as np
from scipy.special import betainc, betaln

KINDS = ("zero_failure", "mixture")
OUTCOMES = ("passed", "failed", "pilot", "unattributed")


def family_alpha(alpha: float, m: int) -> float:
    """Each claim's level in a family of the headline and m critical cells (Bonferroni)."""
    return alpha / (m + 1)


def zero_failure_n(p0: float, alpha: float) -> int:
    """The runs a zero-failure claim at p0 needs at level alpha: ceil(ln alpha / ln(1 - p0))."""
    la, lq = math.log(alpha), math.log1p(-p0)
    n = int(math.ceil(la / lq))
    if n > 1 and (n - 1) * lq <= la:        # the ratio an integer, rounded up past it
        n -= 1
    return n


def _log_null(n, k, p0):
    return k * math.log(p0) + (n - k) * math.log1p(-p0)


def _log(x):
    with np.errstate(divide="ignore"):
        return np.log(x)


def _out(v):
    return float(v) if np.ndim(v) == 0 else v


def log_mixture_e(n: int, k: int, p0: float) -> float:
    """log of (1/p0) int_0^p0 p^k (1 - p)^(n - k) dp / (p0^k (1 - p0)^(n - k))."""
    n, k = np.asarray(n, dtype=float), np.asarray(k, dtype=float)
    v = (_log(betainc(k + 1, n - k + 1, p0)) + betaln(k + 1, n - k + 1) - math.log(p0)
         - _log_null(n, k, p0))
    return _out(v)


def log_refute_e(n: int, k: int, p0: float) -> float:
    """The mirror: the prior uniform over p1 in [p0, 1]."""
    n, k = np.asarray(n, dtype=float), np.asarray(k, dtype=float)
    v = (_log(betainc(n - k + 1, k + 1, 1 - p0)) + betaln(k + 1, n - k + 1) - math.log1p(-p0)
         - _log_null(n, k, p0))
    return _out(v)


class Test:
    """One claim's test, stepped after every judged run. `step` returns `open` until the test
    ends, then its outcome, `holds`, `not_shown` or `refuted`, on every later step.

    kind `zero_failure` takes no budget (its n follows from p0 and alpha'); `mixture` needs one,
    the runs after which it stops not shown."""

    __test__ = False        # not a pytest class

    def __init__(self, kind: str, p0: float, alpha_prime: float, budget: int | None):
        if kind not in KINDS:
            raise ValueError(f"test kind {kind!r}: one of {', '.join(KINDS)}")
        if not 0 < p0 < 1 or not 0 < alpha_prime < 1:
            raise ValueError(f"p0 {p0} and alpha' {alpha_prime} must be in (0, 1)")
        if kind == "zero_failure" and budget is not None:
            raise ValueError("a zero-failure test's n follows from p0 and alpha': no budget")
        if kind == "mixture" and (budget is None or budget < 1):
            raise ValueError("a mixture test needs a budget, declared before the first run")
        self.kind, self.p0, self.alpha_prime, self.budget = kind, p0, alpha_prime, budget
        self.threshold = -math.log(alpha_prime)
        self.n_needed = zero_failure_n(p0, alpha_prime) if kind == "zero_failure" else None
        self.n = self.k_hold = self.k_refute = 0
        self.state = "open"

    def step(self, outcome: str) -> str:
        """One run's outcome: `passed`, `failed` (judged), `pilot` or `unattributed` (error
        classes). Counted by verdict: toward holds every one but `passed` is a failure; toward
        refuted only `failed` and `pilot` are, and `unattributed` is a pass."""
        if not isinstance(outcome, str) or outcome not in OUTCOMES:
            raise ValueError(f"outcome {outcome!r}: one of {', '.join(OUTCOMES)}")
        if self.state != "open":
            return self.state
        self.n += 1
        self.k_hold += outcome != "passed"
        self.k_refute += outcome in ("failed", "pilot")
        if self.kind == "zero_failure":
            if self.k_hold:
                self.state = "not_shown"
            elif self.n >= self.n_needed:
                self.state = "holds"
            return self.state
        if log_mixture_e(self.n, self.k_hold, self.p0) >= self.threshold:
            self.state = "holds"
        elif log_refute_e(self.n, self.k_refute, self.p0) >= self.threshold:
            self.state = "refuted"
        elif self.n >= self.budget:
            self.state = "not_shown"
        return self.state
