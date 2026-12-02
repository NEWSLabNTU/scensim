"""The claim's validity gates (docs/design/testing-framework.md sections 2.4, 9 and 11, step 5).
A gate is not part of the claim's alpha: a claim that fails one is void and run again.

- **The gate scalar**: each run's minimum, over the claim's safety requirements, of the
  requirement's robustness divided by its declared scale (section 10, item f), each clipped to
  [-GATE_CLIP, GATE_CLIP] before the minimum: a requirement with nothing to measure (T1's
  no_contact is +inf when the scenario has no other entity) gives GATE_CLIP, and runs tied there
  give p = 1. Errored runs are left out by the caller; the error rules already count them.
- **The harness gate**: harness errors are excluded from the claim, under a cap (2 % by default).
  The claim is void when the one-sided 95 % Clopper-Pearson lower bound on a cell's harness rate,
  or on the claim's as a whole, exceeds the cap: the rate is then demonstrably over it. One error
  in a small cell does not void (1 of 5 gives 0.0102, under 0.02). The per-cell bounds are not
  Bonferroni'd across cells: with many cells whose rate sits near the cap, a false void grows
  more likely (spec section 8, item 1); acceptable for a validity gate.
- **The exchangeability gate**: permutation tests on the scalar, the early half against the late
  half in run order within each stack (difference of means, two-sided; on odd n the late half
  takes the middle run), and, with two or more stacks, one k-sample test across them (the
  between-stack sum of squares). The tests share the gate's level, 0.01 by default, by
  Bonferroni. A test's p is (1 + #{permuted statistic >= observed}) / (1 + permutations), so
  ties (every scalar clipped at one cap) give p = 1. The gate catches a stack that changes
  between the halves; it misses slow drift within the claim and dependence between neighbouring
  runs."""
import math

import numpy as np
from scipy.stats import beta

GATE_CLIP = 10.0        # each robustness / scale is clipped to [-GATE_CLIP, GATE_CLIP]
TIE = 1e-12             # relative: a permuted statistic this close to the observed one ties


def gate_scalar(robustness: dict[str, float], scales: dict[str, float]) -> float:
    """The minimum over the claim's safety requirements of robustness / scale."""
    if not robustness:
        raise ValueError("the gate scalar needs at least one safety requirement's robustness")
    missing = sorted(set(robustness) - set(scales))
    if missing:
        raise ValueError(f"no scale for requirement {missing[0]}")
    for r in robustness:
        if not scales[r] > 0:
            raise ValueError(f"requirement {r}: scale {scales[r]} must be positive")
        if math.isnan(robustness[r]):
            raise ValueError(f"requirement {r}: robustness is NaN")
    return min(min(GATE_CLIP, max(-GATE_CLIP, robustness[r] / scales[r])) for r in robustness)


def cp_lower(k: int, n: int, level: float = 0.95) -> float:
    """The one-sided Clopper-Pearson lower bound on a rate from k of n, at `level`."""
    if not 0 <= k <= n or n < 1:
        raise ValueError(f"k {k} of n {n}: need 0 <= k <= n, n >= 1")
    if k == 0:
        return 0.0
    return float(beta.ppf(1 - level, k, n - k + 1))


def harness_gate(harness: dict, runs: dict, cap: float) -> dict:
    """`harness`: cell -> harness errors; `runs`: cell -> the claim's runs in it, harness errors
    included. Void when a cell's lower bound, or the claim's, exceeds the cap."""
    cells, void = {}, False
    for c in sorted(set(harness) | set(runs), key=str):
        k, n = int(harness.get(c, 0)), int(runs.get(c, 0))
        if n < 1:
            raise ValueError(f"cell {c}: {k} harness errors and no runs")
        lower = cp_lower(k, n)
        cells[c] = {"k": k, "n": n, "lower": lower}
        void = void or lower > cap
    k = sum(c["k"] for c in cells.values())
    n = sum(c["n"] for c in cells.values())
    if n and cp_lower(k, n) > cap:
        void = True
    return {"void": void, "cells": cells, "overall": {"k": k, "n": n}}


def halves(n: int) -> int:
    """The early half's size: n // 2, so on odd n the late half takes the middle run."""
    return n // 2


def _p(observed, permuted):
    tol = TIE * max(1.0, abs(observed))
    return float((1 + np.count_nonzero(permuted >= observed - tol)) / (1 + len(permuted)))


def _early_late(x, rng, permutations):
    h = halves(len(x))
    stat = abs(x[h:].mean() - x[:h].mean())
    perm = rng.permuted(np.broadcast_to(x, (permutations, len(x))), axis=1)
    pstat = np.abs(perm[:, h:].mean(axis=1) - perm[:, :h].mean(axis=1))
    return _p(stat, pstat)


def _between_ss(values, labels, sizes):
    # sum over stacks of n_j (mean_j - grand)^2; values (P, N), labels (N,)
    grand = values.mean(axis=-1, keepdims=True)
    out = 0.0
    for j, nj in enumerate(sizes):
        m = values[..., labels == j].mean(axis=-1, keepdims=True)
        out = out + nj * (m - grand) ** 2
    return out[..., 0]


def _stacks(xs, rng, permutations):
    pooled = np.concatenate(xs)
    labels = np.concatenate([np.full(len(x), j) for j, x in enumerate(xs)])
    sizes = [len(x) for x in xs]
    stat = float(_between_ss(pooled[None, :], labels, sizes)[0])
    perm = rng.permuted(np.broadcast_to(pooled, (permutations, len(pooled))), axis=1)
    return _p(stat, _between_ss(perm, labels, sizes))


def exchangeability_gate(scalars: dict[str, list[float]], level: float = 0.01,
                         permutations: int = 10000, seed: int = 0) -> dict:
    """`scalars`: stack -> the gate scalars of its runs, in run order. The stacks are taken in
    sorted order; a stack of one run has no halves and enters only the k-sample test."""
    stacks = sorted(scalars, key=str)
    xs = {s: np.asarray(scalars[s], dtype=float) for s in stacks if len(scalars[s])}
    if not xs:
        raise ValueError("the exchangeability gate needs at least one run")
    for s, x in xs.items():
        if not np.all(np.isfinite(x)):
            raise ValueError(f"stack {s}: a gate scalar is not finite")
    rng = np.random.default_rng(seed)
    tests = []
    for s, x in xs.items():
        if len(x) >= 2:
            tests.append({"name": f"early_late:{s}", "p": _early_late(x, rng, permutations)})
    if len(xs) >= 2:
        tests.append({"name": "stacks", "p": _stacks(list(xs.values()), rng, permutations)})
    level_each = level / len(tests) if tests else level
    void = any(t["p"] <= level_each for t in tests)
    return {"void": void, "tests": tests, "level_each": level_each}
