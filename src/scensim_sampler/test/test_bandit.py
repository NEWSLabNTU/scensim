"""Testing framework step 8, task 2 (docs/superpowers/plans/2026-12-02-testing-framework-step8.md):
the bandit over cells. Thompson sampling, one Beta(1, 1) per cell; a fractional reward enters by
the Bernoulli trick; choose is seeded by (seed, step), update by (seed, n).

The reward levels are the user's rule (plan, task 2, 2026-12-02): 1 for a failure in a new
archive bin, 0.5 for a failure in a bin already holding one, 0 for a pass."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import bandit  # noqa: E402

CELLS = [{"subtype": "cut_in", "speed": "low"}, {"subtype": "cut_in", "speed": "high"},
         {"subtype": "crossing", "speed": "low"}]


def run(b, steps, rewards, start=0):
    """Chooses and updates `steps` times; `rewards(step, cell)` gives the reward."""
    out = []
    for s in range(start, start + steps):
        c = b.choose(s)
        out.append(c)
        b.update(c, rewards(s, c))
    return out


def by_cell(step, cell):
    return {"low": 0.5, "high": 0.0}[cell["speed"]] if step % 3 else 1.0


def test_zero_mass_never_chosen():
    masses = {bandit.cell_key(CELLS[0]): 0.0, bandit.cell_key(CELLS[1]): 0.3,
              bandit.cell_key(CELLS[2]): 0.7}
    b = bandit.Bandit(CELLS, masses, seed=1)
    # the zero-mass cell would be the best one if it could be chosen: every reward 1
    chosen = run(b, 1000, lambda s, c: 1.0 if c == CELLS[0] else 0.0)
    assert CELLS[0] not in chosen
    assert {bandit.cell_key(c) for c in chosen} == {bandit.cell_key(CELLS[1]),
                                                     bandit.cell_key(CELLS[2])}


def test_seeded():
    a = run(bandit.Bandit(CELLS, None, seed=7), 300, by_cell)
    b = run(bandit.Bandit(CELLS, None, seed=7), 300, by_cell)
    assert a == b
    c = run(bandit.Bandit(CELLS, None, seed=8), 300, by_cell)
    assert a != c                         # the seed is used


def test_resume():
    whole = bandit.Bandit(CELLS, None, seed=3)
    first = run(whole, 50, by_cell)
    state = whole.state()
    rest = run(whole, 50, by_cell, start=50)

    again = bandit.Bandit(CELLS, None, seed=3)
    assert run(again, 50, by_cell) == first
    resumed = bandit.Bandit.from_state(state)
    assert run(resumed, 50, by_cell, start=50) == rest
    assert resumed.state() == whole.state()


def test_resume_survives_json():
    import json
    b = bandit.Bandit(CELLS, None, seed=3)
    run(b, 20, by_cell)
    r = bandit.Bandit.from_state(json.loads(json.dumps(b.state())))
    assert run(r, 30, by_cell, start=20) == run(b, 30, by_cell, start=20)


def test_reward_levels():
    assert bandit.reward(failed=True, new_bin=True) == 1.0
    assert bandit.reward(failed=True, new_bin=False) == 0.5
    assert bandit.reward(failed=False, new_bin=True) == 0.0
    assert bandit.reward(failed=False, new_bin=False) == 0.0


def test_fractional_reward():
    b = bandit.Bandit(CELLS[:1], None, seed=0)
    for _ in range(4000):
        b.update(CELLS[0], 0.5)
    assert abs(b.mean(CELLS[0]) - 0.5) < 0.03


def refused(call, match):
    """The call raises ValueError naming `match` (no pytest at the top level: the Isaac lane's
    rule, scripts/test_isaac_lane.py)."""
    try:
        call()
    except ValueError as e:
        assert match in str(e), e
    else:
        raise AssertionError(f"no ValueError naming {match!r}")


def test_a_reward_outside_0_1_is_refused():
    for r in (-0.1, 1.5, math.nan):
        b = bandit.Bandit(CELLS, None, seed=0)
        refused(lambda: b.update(CELLS[0], r), "reward")


def test_an_unknown_cell_is_refused():
    b = bandit.Bandit(CELLS, None, seed=0)
    refused(lambda: b.update({"subtype": "merge"}, 1.0), "unknown cell")


def test_bandit_acceptance():
    """Plan task 2, step 6: five simulated cells (seed 0) whose steps give 1 or 0.5 with the
    chances below (else 0); after 2000 steps the best cell (0.25, 0.15) has at least 0.7 of the
    pulls, and every cell at least 10."""
    import numpy as np
    chances = [(0.02, 0.03), (0.05, 0.05), (0.05, 0.05), (0.1, 0.1), (0.25, 0.15)]
    cells = [{"cell": i} for i in range(5)]
    b = bandit.Bandit(cells, None, seed=0)
    world = np.random.default_rng(0)
    pulls = [0] * 5
    for s in range(2000):
        c = b.choose(s)
        i = c["cell"]
        pulls[i] += 1
        u = world.random()
        p1, p05 = chances[i]
        b.update(c, 1.0 if u < p1 else 0.5 if u < p1 + p05 else 0.0)
    assert pulls[4] >= 0.7 * 2000, pulls
    assert min(pulls) >= 10, pulls
