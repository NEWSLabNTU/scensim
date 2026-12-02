"""The bandit over cells (testing framework step 8, task 2;
docs/superpowers/plans/2026-12-02-testing-framework-step8.md).

Thompson sampling, one Beta(1, 1) per cell. A step's reward is the user's rule (`reward`):
1 for a failure landing in a new archive bin, 0.5 for a failure in a bin already holding one,
0 for a pass -- the bandit chases failure modes, not margins. A fractional reward r enters the
cell's Beta by the Bernoulli trick: a Bernoulli(r) draw is added as a success or a failure, so
the posterior stays a Beta.

Every random draw is seeded: `choose(step)` by (seed, step), `update` by (seed, n) with n the
update's ordinal, which the state keeps, so a resumed bandit chooses and updates as an
uninterrupted one. A cell whose base mass is 0 is never chosen.

Cells are mappings; `cell_key` names one (its canonical JSON), and `masses` is keyed by it.
"""
import json
import math

import numpy as np

_CHOOSE, _UPDATE = 0, 1


def reward(failed: bool, new_bin: bool) -> float:
    """The user's rule (2026-12-02): 1.0 for a failure in a new archive bin, 0.5 for a failure
    in a bin already holding one (improving its elite or not), 0.0 for a pass (even a new or
    improved near-miss elite)."""
    if not failed:
        return 0.0
    return 1.0 if new_bin else 0.5


def cell_key(cell: dict) -> str:
    """A cell's name: its canonical JSON."""
    return json.dumps(cell, sort_keys=True, separators=(",", ":"))


class Bandit:
    def __init__(self, cells: list, masses: "dict | None" = None, seed: int = 0):
        self.cells = [dict(c) for c in cells]
        self.keys = [cell_key(c) for c in self.cells]
        if len(set(self.keys)) != len(self.keys):
            raise ValueError("bandit: a cell is given twice")
        masses = masses or {}
        unknown = sorted(set(masses) - set(self.keys))
        if unknown:
            raise ValueError(f"bandit: masses name unknown cell(s): {', '.join(unknown)}")
        self.masses = {k: float(masses[k]) for k in self.keys if k in masses}
        self.live = [i for i, k in enumerate(self.keys) if self.masses.get(k, 1.0) > 0]
        if not self.live:
            raise ValueError("bandit: every cell has base mass 0")
        self.seed = int(seed)
        self.alpha = [1.0] * len(self.cells)
        self.beta = [1.0] * len(self.cells)
        self.pulls = [0] * len(self.cells)
        self.n = 0

    def _index(self, cell):
        try:
            return self.keys.index(cell_key(cell))
        except ValueError:
            raise ValueError(f"bandit: unknown cell {cell_key(cell)}") from None

    def choose(self, step: int) -> dict:
        """The cell to draw from at `step`: the largest Beta draw among cells of positive mass;
        a tie goes to the earlier cell."""
        rng = np.random.default_rng([self.seed, _CHOOSE, int(step)])
        draws = rng.beta(self.alpha, self.beta)
        best = max(self.live, key=lambda i: (draws[i], -i))
        return dict(self.cells[best])

    def update(self, cell: dict, reward: float):
        """Adds one step's reward r in [0, 1] to the cell's Beta (a Bernoulli(r) draw)."""
        r = float(reward)
        if math.isnan(r) or not 0.0 <= r <= 1.0:
            raise ValueError(f"bandit: reward {reward!r} is outside [0, 1]")
        i = self._index(cell)
        rng = np.random.default_rng([self.seed, _UPDATE, self.n])
        self.n += 1
        if rng.random() < r:
            self.alpha[i] += 1.0
        else:
            self.beta[i] += 1.0
        self.pulls[i] += 1

    def mean(self, cell: dict) -> float:
        """The cell's posterior mean reward."""
        i = self._index(cell)
        return self.alpha[i] / (self.alpha[i] + self.beta[i])

    def state(self) -> dict:
        return {"cells": [dict(c) for c in self.cells], "masses": dict(self.masses),
                "seed": self.seed, "alpha": list(self.alpha), "beta": list(self.beta),
                "pulls": list(self.pulls), "n": self.n}

    @classmethod
    def from_state(cls, state: dict) -> "Bandit":
        b = cls(state["cells"], state.get("masses") or None, state["seed"])
        b.alpha = [float(x) for x in state["alpha"]]
        b.beta = [float(x) for x in state["beta"]]
        b.pulls = [int(x) for x in state["pulls"]]
        b.n = int(state["n"])
        return b
