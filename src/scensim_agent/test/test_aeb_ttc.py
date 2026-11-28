"""aeb_ttc on seats (092 E1b row 2): the law of scensim_batch.pointmass.AebTtc, the batch's
invented emergency-braking ego, as simple_pilot runs it on a seat. Without a simulator:

- the time to collision equals the batch's `pointmass.ttc` on random box pairs (1e-9);
- the lidar source's gap, on synthetic clouds in base_link, is the box's within a point spacing
  and ignores what is outside the corridor, below the band, above the roof or behind the front;
- the law holds a target speed until the TTC falls below 1.5 s, then brakes at 6 m/s^2 for good;
- the pre-roll's distance and its speed: the car reaches the record's speed before the record's
  pose and is within 0.05 m/s of it there."""
import math
import random
import sys
from pathlib import Path

import pytest

from scensim_agent.adapters import aeb_ttc as A

SRC = Path(__file__).resolve().parents[2]
try:
    sys.path.insert(0, str(SRC / "scensim_batch"))
    import numpy as np
    from scensim_batch import pointmass as PM
except ImportError:            # no torch (pointmass imports it) or no numpy
    PM = None


def boxes(rng):
    ego = (rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(-math.pi, math.pi),
           rng.uniform(0.0, 1.6), rng.uniform(3.5, 5.5), rng.uniform(1.6, 2.2))
    along, across = rng.uniform(-10, 40), rng.uniform(-3, 3)     # placed by the ego's heading
    wx = ego[0] + along * math.cos(ego[2]) - across * math.sin(ego[2])
    wy = ego[1] + along * math.sin(ego[2]) + across * math.cos(ego[2])
    walker = (wx, wy, rng.uniform(-math.pi, math.pi), 0.0, rng.uniform(0.3, 0.8),
              rng.uniform(0.3, 0.8))
    return ego, walker, rng.choice([0.0, rng.uniform(0.1, 15.0)])


@pytest.mark.skipif(PM is None, reason="scensim_batch.pointmass needs torch and numpy")
def test_ttc_is_the_batch_s_on_random_boxes():
    rng = random.Random(7)
    cases = [boxes(rng) for _ in range(1000)]
    for e, w, v in cases:
        ref = PM.ttc(tuple(np.array([c]) for c in e), tuple(np.array([c]) for c in w),
                     np.array([v]))[0]
        got = A.ttc(e, w, v)
        if math.isinf(ref):
            assert math.isinf(got), (e, w, v)
        else:
            assert abs(got - ref) <= 1e-9, (e, w, v, got, ref)
    hits = sum(math.isfinite(A.ttc(e, w, v)) for e, w, v in cases)
    zero = sum(A.ttc(e, w, v) == 0.0 for e, w, v in cases)
    assert hits > 150 and zero > 5   # the cases reach the corridor and overlap (half at v = 0)


# the Model 3's box in base_link: centre 1.4 m ahead of base_link, 4.7 long, 1.85 wide, 1.45 high
CX, LENGTH, WIDTH, HEIGHT = 1.4, 4.7, 1.85, 1.45
FRONT = CX + LENGTH / 2


def wall(x, y0=-0.3, y1=0.3, z0=0.0, z1=1.8, step=0.05):
    """A box face of points at along-distance x from base_link."""
    out = []
    y = y0
    while y <= y1 + 1e-9:
        z = z0
        while z <= z1 + 1e-9:
            out.append((x, y, z))
            z += step
        y += step
    return out


def gap(points):
    return A.lidar_gap(points, CX, LENGTH, WIDTH, HEIGHT)


def test_lidar_gap_is_the_box_s():
    assert abs(gap(wall(FRONT + 7.3)) - 7.3) <= 0.05


def test_lidar_gap_ignores_what_is_not_in_the_corridor_or_band():
    far = wall(FRONT + 9.0)
    assert gap(far + wall(FRONT + 2.0, y0=1.5, y1=2.5)) == pytest.approx(9.0)      # beside
    assert gap(far + wall(FRONT + 2.0, z0=0.0, z1=0.15)) == pytest.approx(9.0)     # ground
    assert gap(far + wall(FRONT + 2.0, z0=HEIGHT + 0.3, z1=HEIGHT + 1.0)) == pytest.approx(9.0)
    assert gap(far + wall(CX, y0=-0.5, y1=0.5)) == pytest.approx(9.0)              # own body
    assert gap(far + wall(-3.0)) == pytest.approx(9.0)                             # behind
    assert gap(wall(FRONT + 2.0, y0=1.5, y1=2.5)) == math.inf


def test_lidar_gap_takes_a_point_at_the_corridor_s_edge():
    edge = WIDTH / 2 + A.CORRIDOR_MARGIN - 1e-6
    assert gap([(FRONT + 4.0, edge, 0.8)]) == pytest.approx(4.0)
    assert gap([(FRONT + 4.0, edge + 2e-6, 0.8)]) == math.inf


def test_ttc_from_a_gap():
    assert A.ttc_from_gap(6.0, 4.0) == pytest.approx(1.5)
    assert A.ttc_from_gap(0.0, 4.0) == 0.0
    assert A.ttc_from_gap(-0.2, 4.0) == 0.0
    assert A.ttc_from_gap(6.0, 0.0) == math.inf
    assert A.ttc_from_gap(math.inf, 4.0) == math.inf


def test_the_law_holds_then_brakes_for_good():
    law = A.Law(target=8.0)
    assert law.accel(math.inf, 8.0) == pytest.approx(0.0)
    assert law.accel(1.6, 8.0) == pytest.approx(0.0) and not law.braking
    assert law.accel(1.49, 8.0) == -A.DECEL and law.braking
    assert law.accel(math.inf, 5.0) == -A.DECEL            # latched, as the batch's
    assert law.accel(math.inf, 0.0) == -A.HOLD             # at rest: held
    law.reset()
    assert not law.braking


def test_the_law_s_numbers_are_the_batch_s():
    assert (A.TTC, A.DECEL) == (1.5, 6.0)
    if PM is not None:
        assert (A.TTC, A.DECEL) == (PM.TTC, PM.DECEL)


def test_the_hold_corrects_toward_the_target_within_the_limits():
    law = A.Law(target=8.0)
    assert 0 < law.accel(math.inf, 7.0) <= A.ACCEL_MAX
    assert -A.DECEL < law.accel(math.inf, 9.0) < 0


def test_the_pre_roll_reaches_the_speed_before_the_pose():
    v, dt = 9.61, 1.0 / 30
    d = A.pre_roll_distance(v)
    assert d == pytest.approx(v * v / (2 * A.ACCEL_MAX) + A.PRE_ROLL_MARGIN)
    law = A.Law(target=v)
    x, s = 0.0, 0.0
    while x < d:                       # a point mass from rest, the law's own acceleration
        a = law.accel(math.inf, s)
        s = max(s + a * dt, 0.0)
        x += s * dt
    assert abs(s - v) <= 0.05
