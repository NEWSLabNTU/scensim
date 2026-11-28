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


# --- simple_pilot's aeb_ttc mode on the fake world: route direct, a wall of lidar points ahead

from scensim_agent import Episode   # noqa: E402
from scensim_agent.adapters.simple_pilot import SimplePilotAgent, pose_dict   # noqa: E402


def agent(source="lidar", target="$ego_speed", **extra):
    return SimplePilotAgent({"world": "fake", "fake_realtime": False, "route": "direct",
                             "max_speed_kmh": 60,
                             "aeb_ttc": {"source": source, "target_speed": target, **extra}})


def drive(a, ego_speed, wall_x=None, seconds=30.0):
    """Reset at the origin heading +x, a goal 200 m ahead; step; the speed and accel trace."""
    w = a.world
    w.advance(0.05)
    a.on_reset(Episode(pose=pose_dict(0.0, 0.0, 0.0, 0.0), parameters={"ego_speed": ego_speed}))
    if wall_x is not None:
        w.obstacles = [(wall_x, y / 10, z / 10) for y in range(-3, 4) for z in range(3, 15)]
    a.on_goal(pose_dict(200.0, 0.0, 0.0, 0.0), [])
    trace = []
    for _ in range(int(seconds / 0.05)):
        w.advance(0.05)
        trace.append((w.t, w.x, w.v, w.command.accel))
    return trace


def test_the_aeb_mode_holds_the_record_s_speed():
    a = agent()
    try:
        tr = drive(a, 7.0, seconds=12.0)
        assert abs(tr[-1][2] - 7.0) < 0.05                  # held, not the map's limit
        assert a.aeb.label == "aeb_ttc (lidar)" and a.name == "simple_pilot aeb_ttc (lidar)"
    finally:
        a.close()


def test_the_aeb_mode_brakes_at_ttc_1_5_s_and_stays_braked():
    a = agent()
    try:
        tr = drive(a, 8.0, wall_x=80.0)
        i = next(k for k, (_t, _x, _v, acc) in enumerate(tr) if acc <= -A.DECEL + 1e-9)
        t, x, v, _ = tr[i]
        geo = A.lidar_gap([(80.0 - x, 0.0, 0.8)], a.aeb.box[0], a.aeb.box[1], a.aeb.box[2],
                          a.aeb.box[3])
        assert geo / max(v, 1e-9) == pytest.approx(A.TTC, abs=0.05 * 8 / max(v, 1e-9) + 0.06)
        assert all(acc == -A.DECEL for _t, _x, vv, acc in tr[i:] if vv > 0.05)
        assert tr[-1][2] < 0.05                             # stopped
        assert a.aeb.braking and a.aeb.events[0]["ttc_s"] < A.TTC
    finally:
        a.close()


def test_the_aeb_mode_needs_its_target_speed():
    import scensim_agent
    a = agent(target="$no_such_param")
    try:
        a.world.advance(0.05)
        with pytest.raises(scensim_agent.Failed, match="no_such_param"):
            a.on_reset(Episode(pose=pose_dict(0.0, 0.0, 0.0, 0.0), parameters={}))
    finally:
        a.close()


def test_truth_debug_is_named_as_a_debug_pilot():
    a = agent(source="truth_debug", walker="walker")
    try:
        assert a.aeb.label == "aeb_ttc (truth_debug)"
        assert a.name == "simple_pilot aeb_ttc (truth_debug)"
    finally:
        a.close()


def test_an_unknown_source_is_refused():
    with pytest.raises(ValueError, match="lidar or truth_debug"):
        agent(source="v2x")


def test_truth_debug_reads_the_entities_own_boxes_and_poses():
    boxes = {"ego": (1.4, 4.7, 1.85), "walker": (0.0, 0.5, 0.5)}
    frame = {"ego": (0.0, 0.0, 0.0), "walker": (20.0, 0.3, 1.57)}
    want = A.ttc((0.0, 0.0, 0.0, 1.4, 4.7, 1.85), (20.0, 0.3, 1.57, 0.0, 0.5, 0.5), 8.0)
    assert A.truth_ttc(boxes, frame, "ego", "walker", 8.0) == want and math.isfinite(want)
    assert A.truth_ttc(boxes, {"ego": frame["ego"]}, "ego", "walker", 8.0) == math.inf


def test_the_box_is_autoware_s_from_the_spec_geometry():
    cx, length, width, height = A.box_of(A.FALLBACK_GEOMETRY)
    assert length == pytest.approx(0.977 + 2.875 + 0.841)
    assert cx + length / 2 == pytest.approx(2.875 + 0.841)          # the front from base_link
    assert width == pytest.approx(1.580 + 0.254 + 0.254) and height == 1.443


def test_a_cloud_moves_into_base_link_by_its_mount():
    np = pytest.importorskip("numpy")
    # a lidar 1.2 m ahead and 1.9 m up, yawed 90 deg left: its +x is base_link's +y
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    pts = np.array([[1.0, 0.0, 0.0], [0.0, 2.0, -1.9]])
    out = A.to_base_link(pts, (1.2, 0.0, 1.9), q)
    assert np.allclose(out, [[1.2, 1.0, 1.9], [-0.8, 0.0, 0.0]], atol=1e-12)
    assert np.allclose(A.to_base_link(pts, (0, 0, 0), (0, 0, 0, 1)), pts)


def test_the_target_comes_from_the_run_s_resolved_parameters(tmp_path):
    """The relay's reset carries the pose only, so a `lifetime: run` pilot reads the run's
    parameters from <run_dir>/resolved.yaml, as scensim wrote them before SSv2 started."""
    (tmp_path / "resolved.yaml").write_text(
        "scenario: {parameters: {ego_speed: 7.987772254437139, street: '6583'}}\n")
    m = A.Mode({"source": "lidar", "target_speed": "$ego_speed"})
    m.reset({}, run_dir=str(tmp_path))
    assert m.law.target == pytest.approx(7.987772254437139)
    m.reset({"ego_speed": 5.0}, run_dir=str(tmp_path))      # the episode's own, when it has one
    assert m.law.target == 5.0
    with pytest.raises(KeyError, match="resolved.yaml"):
        A.Mode({"target_speed": "$nope"}).reset({}, run_dir=str(tmp_path))


def test_xyz_from_a_cloud_with_mixed_field_types():
    """acb's semantic lidar cloud mixes float32 xyz with integer fields: read_points_numpy
    refuses it ("All fields need to have the same datatype"), which once killed the pilot's
    executor, odometry with it."""
    np = pytest.importorskip("numpy")
    pc2 = pytest.importorskip("sensor_msgs_py.point_cloud2")
    from sensor_msgs.msg import PointField
    from std_msgs.msg import Header
    fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
              PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
              PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
              PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
              PointField(name="tag", offset=13, datatype=PointField.UINT16, count=1)]
    msg = pc2.create_cloud(Header(frame_id="top"), fields,
                           [(1.0, 2.0, 3.0, 7, 14), (4.0, 5.0, float("nan"), 1, 1)])
    out = A.cloud_xyz(msg)
    assert out.shape == (1, 3) and np.allclose(out, [[1.0, 2.0, 3.0]])


def test_a_truth_domain_is_refused_for_any_source_but_truth_debug():
    with pytest.raises(ValueError, match="truth_debug"):
        A.Mode({"source": "lidar", "truth_domain": 1})
    assert A.Mode({"source": "truth_debug", "truth_domain": 1}).truth_domain == 1
    assert A.Mode({"source": "truth_debug"}).truth_domain is None
