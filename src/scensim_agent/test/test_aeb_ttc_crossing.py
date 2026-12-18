"""aeb_ttc `predict: crossing` (scensim #354): an obstacle beside the corridor moving into it in
time counts at its gap, so the latch can close before a crossing walker steps in. Without a
simulator:

- off (the default) the lidar source is lidar_gap's alone, as before;
- a walker 12 m ahead and 1.3 m beside the corridor, crossing toward it at 1.4 m/s, counts at
  its gap after TRACK_N sweeps, while the corridor alone sees nothing;
- a parked car beside the corridor, a walker walking away, and a walker too slow to reach the
  corridor before the ego reaches it, do not count; nor does a static point while the ego turns
  (the track is in the map frame); a nearest point that jumps starts a new track;
- over a closed loop (a point-mass ego, the law at 1.5 s and 6 m/s^2), the crossing walker of
  #346 B's timing is hit without it and missed with it;
- the batch's torch side_edges and CrossingBatch agree with aeb_ttc's, and their constants are
  aeb_ttc's."""
import math
import random
import sys
from pathlib import Path

import pytest

from scensim_agent.adapters import aeb_ttc as A

np = pytest.importorskip("numpy")

SRC = Path(__file__).resolve().parents[2]
try:
    sys.path.insert(0, str(SRC / "scensim_batch"))
    import torch
    from scensim_batch import lidar as L
    from scensim_batch import pointmass as PM
except ImportError:            # no torch
    PM = L = torch = None

# the box the mode uses without a spec (the Model 3's, aeb_ttc.FALLBACK_GEOMETRY)
BOX = A.box_of(None)
CX, LENGTH, WIDTH, HEIGHT = BOX
FRONT = CX + LENGTH / 2
HALF = WIDTH / 2 + A.CORRIDOR_MARGIN


def person(gap, d, side=-1, n=40):
    """Points of a 0.4 m wide person whose near edge is `d` beside the corridor's edge on
    `side`, `gap` ahead of the front bumper, in base_link."""
    y0 = side * (HALF + d)
    return [(FRONT + gap + 0.2 * (i % 3), y0 + side * 0.4 * (i % 4) / 3, 0.3 + 1.4 * i / n)
            for i in range(n)]


def mode(predict="crossing"):
    cfg = {"source": "lidar", "target_speed": 8.3}
    if predict:
        cfg["predict"] = predict
    m = A.Mode(cfg)
    m.reset({})
    return m


def test_config_is_checked():
    with pytest.raises(ValueError, match="crossing, or leave it out"):
        A.Mode({"source": "lidar", "predict": "everything"})
    with pytest.raises(ValueError, match="source lidar only"):
        A.Mode({"source": "truth_debug", "predict": "crossing", "truth_domain": 9})
    assert A.Mode({"source": "lidar", "predict": "crossing"}).label == \
        "aeb_ttc (lidar, predict crossing)"
    assert A.Mode({"source": "lidar"}).label == "aeb_ttc (lidar)"


def test_off_is_lidar_gap_alone():
    m = mode(None)
    pts = person(10.0, 1.0) + [(FRONT + 20.0, 0.0, 0.5)]
    for k in range(5):
        t, g = m.lidar_ttc(pts, 0.05 * k, (0.0, 0.0, 0.0), 8.3)
        assert g == pytest.approx(A.lidar_gap(pts, *BOX)) and t == pytest.approx(20.0 / 8.3)


def crossing_run(m, gap0, d0, vlat, v=8.3, steps=6, yaw_rate=0.0, side=-1):
    """Feed sweeps at 20 Hz of a person `gap0` ahead (closing at v) and `d0` beside, moving
    toward the corridor at `vlat`; the ego drives along x at v. Returns the last (ttc, gap)."""
    out = None
    for k in range(steps):
        t = 0.05 * k
        yaw = yaw_rate * t
        ex, ey = v * t * math.cos(yaw), v * t * math.sin(yaw)
        pts = person(gap0 - v * t, d0 - vlat * t, side)
        out = m.lidar_ttc(pts, t, (ex, ey, yaw), v)
    return out


def test_a_crossing_walker_counts_at_its_gap():
    m = mode()
    t, g = crossing_run(m, 12.0, 1.3, 1.4)
    assert math.isfinite(t) and g == pytest.approx(12.0 - 8.3 * 0.25, abs=0.25)
    assert t == pytest.approx(g / 8.3)
    assert math.isinf(A.lidar_gap(person(12.0 - 8.3 * 0.25, 1.3 - 1.4 * 0.25), *BOX))
    # not before TRACK_N sweeps
    m2 = mode()
    assert math.isinf(crossing_run(m2, 12.0, 1.3, 1.4, steps=A.TRACK_N - 1)[0])


@pytest.mark.parametrize("vlat,why", [(0.0, "parked"), (-1.4, "walking away"),
                                      (0.5, "too slow to reach the corridor in time")])
def test_what_does_not_count(vlat, why):
    t, _ = crossing_run(mode(), 12.0, 1.3, vlat)
    assert math.isinf(t), why


def test_a_static_point_while_the_ego_turns():
    # a parked car's corner 1 m beside the corridor; the ego yaws at 0.3 rad/s: in base_link the
    # point sweeps sideways, in the map frame it stands still
    m = mode()
    v, out = 8.3, None
    px, py = 15.0, -(HALF + 1.0)
    for k in range(8):
        t = 0.05 * k
        yaw = 0.3 * t
        ex, ey = v * t, 0.0          # straight enough for the test's few steps
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = (px - ex) * c + (py - ey) * s, -(px - ex) * s + (py - ey) * c
        out = m.lidar_ttc([(bx, by, 0.8)], t, (ex, ey, yaw), v)
    assert math.isinf(out[0])


def test_a_jump_starts_a_new_track():
    c = A.Crossing()
    pose = (0.0, 0.0, 0.0)
    for k, d in enumerate((1.4, 1.33, 0.2)):        # the last: another object, nearer
        c.update(0.05 * k, {-1: (d, 10.0, FRONT + 10.0, -(HALF + d))}, pose)
    assert len(c.tracks[-1]) == 1
    assert math.isinf(c.ttc(pose, 8.3)[0])


def closed_loop(predict):
    """#346 B's timing on a point mass: the ego at 8.27 m/s, the walker crossing at 1.4 m/s,
    in the corridor at a gap of 5.3 m; 0.1 s from a sweep to the brake. The smallest gap."""
    m = mode(predict)
    m.law.target = 8.27
    v, x, t, dt = 8.27, 0.0, 0.0, 0.05
    wx = 5.3 + 8.27 * 4.2 + FRONT      # the walker's line, in the map frame
    enter = 4.2                         # s: when its near edge reaches the corridor
    pending, smallest = [], math.inf
    while t < 8.0:
        d = 1.4 * (enter - t)           # its near edge beside the corridor (negative: inside)
        gap = wx - x - FRONT
        pts = person(gap, d) if d > 0 else [(FRONT + gap, -HALF + 0.1, 0.9)]
        if -d > 2 * HALF + 0.4:         # across and out the other side
            pts = []
        if gap < 0.0 and -d < 2 * HALF + 0.4 and d < 0:
            return 0.0
        smallest = min(smallest, gap if d <= 0 else math.inf)
        tt, g = m.lidar_ttc(pts, t, (x, 0.0, 0.0), v)
        pending.append((t + 0.1, tt, g))
        while pending and pending[0][0] <= t + 1e-9:
            _, tt0, g0 = pending.pop(0)
            a = m.accel(t, v, tt0, g0)
            v = max(v + a * dt, 0.0)
        x += v * dt
        t += dt
    return smallest


def test_the_crossing_walker_is_hit_without_it_and_missed_with_it():
    assert closed_loop(None) <= 0.0
    assert closed_loop("crossing") > 1.0


@pytest.mark.skipif(PM is None, reason="scensim_batch needs torch")
def test_the_batch_s_constants_are_aeb_ttc_s():
    assert (PM.CORRIDOR_MARGIN, PM.ZONE, PM.VLAT_MIN, PM.TRACK_N, PM.TRACK_JUMP) == \
        (A.CORRIDOR_MARGIN, A.ZONE, A.VLAT_MIN, A.TRACK_N, A.TRACK_JUMP)
    assert (L.ZONE, L.REACH, L.CORRIDOR_MARGIN, L.GROUND_BAND) == \
        (A.ZONE, A.REACH, A.CORRIDOR_MARGIN, A.GROUND_BAND)


@pytest.mark.skipif(PM is None, reason="scensim_batch needs torch")
def test_the_batch_s_side_edges_are_aeb_ttc_s():
    rng = random.Random(3)
    clouds = [[(rng.uniform(-5, 40), rng.uniform(-6, 6), rng.uniform(-0.5, 2.5))
               for _ in range(200)] for _ in range(20)]
    pts = torch.tensor(clouds, dtype=torch.float64)
    hit = torch.ones(pts.shape[:2], dtype=torch.bool)
    d, gap, bx, by = (t.numpy() for t in L.side_edges(pts, hit, *BOX))
    for i, cloud in enumerate(clouds):
        ref = A.side_edges(cloud, *BOX)
        for k, side in enumerate((1, -1)):
            if side in ref:
                assert (d[i, k], gap[i, k], bx[i, k], by[i, k]) == pytest.approx(ref[side])
            else:
                assert math.isinf(d[i, k]) and math.isinf(gap[i, k])


@pytest.mark.skipif(PM is None, reason="scensim_batch needs torch")
def test_the_batch_s_tracker_is_aeb_ttc_s():
    cases = [(12.0, 1.3, 1.4, 0.0), (12.0, 1.3, 0.0, 0.0), (12.0, 1.3, 0.5, 0.0),
             (9.0, 0.6, 1.4, 0.1), (20.0, 2.5, 2.0, -0.1)]
    seat = [mode() for _ in cases]
    batch = PM.CrossingBatch(len(cases))
    v = 8.3
    for k in range(6):
        t = 0.05 * k
        edges = [np.full((len(cases), 2), math.inf), np.full((len(cases), 2), math.inf),
                 np.zeros((len(cases), 2)), np.zeros((len(cases), 2))]
        poses = []
        for i, (g0, d0, vl, yr) in enumerate(cases):
            yaw = yr * t
            pose = (v * t * math.cos(yaw), v * t * math.sin(yaw), yaw)
            poses.append(pose)
            pts = person(g0 - v * t, d0 - vl * t)
            seat[i].lidar_ttc(pts, t, pose, v)
            for side, e in A.side_edges(pts, *BOX).items():
                col = 0 if side == 1 else 1
                for j in range(4):
                    edges[j][i, col] = e[j]
        pose = tuple(np.array([p[j] for p in poses]) for j in range(3))
        batch.update(np.full(len(cases), t), edges, pose)
        got = batch.ttc(pose, np.full(len(cases), v))
        for i in range(len(cases)):
            ref = seat[i].crossing.ttc(poses[i], v)[0]
            assert (math.isinf(ref) and math.isinf(got[i])) or got[i] == pytest.approx(ref), \
                (k, i, ref, got[i])
    assert sum(math.isfinite(x) for x in got) >= 2 and sum(math.isinf(x) for x in got) >= 2


@pytest.mark.skipif(PM is None, reason="scensim_batch needs torch")
def test_the_batch_s_predict_is_checked():
    class Gap:
        predict = None

    class Run:
        class c:
            n = 1
            entities = [type("E", (), {"cx": 1.4, "length": 4.7, "width": 1.85})()] * 2
        ego = 0
    import scensim_batch.faults as F
    orig = F.check_policy
    F.check_policy = lambda *a, **k: None
    try:
        with pytest.raises(ValueError, match="crossing, or None"):
            PM.AebTtc(Run, 1, predict="all")
        with pytest.raises(ValueError, match="CorridorGap needs"):
            PM.AebTtc(Run, 1, gap=Gap(), predict="crossing")
        assert PM.AebTtc(Run, 1, predict="crossing").crossing is not None
        assert PM.AebTtc(Run, 1).crossing is None
    finally:
        F.check_policy = orig
