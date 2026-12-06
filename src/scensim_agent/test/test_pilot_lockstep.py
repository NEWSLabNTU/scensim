"""simple_pilot in lockstep (scensim #201 part a): one command per frame, on that frame's inputs,
stamped with that frame's stamp, which acb matches exactly before it answers the tick gate.

`FrameTrigger` is the pure part: a new stamp on acb's velocity report names the frame (acb
publishes it every frame, stamped with the frame, whatever the pilot's pose source); the frame
is computed once its other inputs (the pose, aeb_ttc's lidar) carry a stamp at least that
frame's, or when the bound runs out, the late inputs named as misses."""

import math
import threading
import time

import pytest

from scensim_agent.adapters.simple_pilot import DEFAULTS, FrameTrigger, SimplePilotAgent

K = 1_000_050_000_000
K1 = 1_000_100_000_000


def test_the_frame_is_named_by_the_velocity_report_not_the_pose():
    t = FrameTrigger(["pose"], wait_s=1.0)
    t.seen("pose", K)
    assert t.next_frame(timeout=0.05) is None       # a pose names no frame
    t.seen("velocity", K)
    assert t.next_frame(timeout=1.0) == (K, [])


def test_a_frame_is_computed_once_its_inputs_are_in():
    t = FrameTrigger(["pose"], wait_s=1.0)
    t.seen("velocity", K)
    out = []
    th = threading.Thread(target=lambda: out.append(t.next_frame(timeout=2.0)))
    th.start()
    time.sleep(0.05)
    assert not out                                   # the pose for K is not here
    t.seen("pose", K)
    th.join(2.0)
    assert out == [(K, [])]


def test_each_frame_once():
    t = FrameTrigger([], wait_s=1.0)
    t.seen("velocity", K)
    assert t.next_frame(timeout=1.0) == (K, [])
    assert t.next_frame(timeout=0.05) is None       # no new frame: nothing to compute
    t.seen("velocity", K)                           # the same frame again
    assert t.next_frame(timeout=0.05) is None
    t.seen("velocity", K1)
    assert t.next_frame(timeout=1.0) == (K1, [])


def test_a_late_input_is_a_named_miss_after_the_bound():
    t = FrameTrigger(["pose", "lidar"], wait_s=0.05)
    t.seen("velocity", K)
    t.seen("pose", K)
    t.seen("lidar", K - 50_000_000)                 # the previous frame's cloud
    start = time.monotonic()
    assert t.next_frame(timeout=1.0) == (K, ["lidar"])
    assert time.monotonic() - start >= 0.05


def test_lockstep_refuses_rate_hz():
    with pytest.raises(ValueError, match="rate_hz"):
        SimplePilotAgent({"world": "fake", "lockstep": True, "rate_hz": 30})


def test_lockstep_is_off_by_default():
    assert DEFAULTS["lockstep"] is False
    assert DEFAULTS["lockstep_input_wait_ms"] == 300.0


def test_every_relay_command_is_logged_in_lockstep():
    # 118's 5: stop, clear_goal and speed_limit too, not only set_goal
    a = SimplePilotAgent({"world": "fake", "fake_realtime": False, "lockstep": True})
    a.on_speed_limit(5.0)
    a.on_stop()
    a.on_clear_goal()
    assert a._relay == ["speed_limit 5", "stop", "clear_goal"]


class _Log:
    def __init__(self):
        self.errors = []

    def error(self, msg):
        self.errors.append(msg)

    def warning(self, msg):
        pass


def test_an_error_in_a_frame_is_logged_and_the_frames_go_on():
    # 118's 6: an exception in on_tick must not end the frame thread silently
    from scensim_agent.adapters.simple_pilot import RosWorld
    w = RosWorld.__new__(RosWorld)
    w.trigger = FrameTrigger([], wait_s=0.0)
    w._stopping = threading.Event()
    w._warned = set()
    w.log = _Log()
    w.frame_errors = 0
    w.frame = None
    seen = []

    def on_tick(t):
        seen.append(t)
        if len(seen) == 1:
            raise RuntimeError("boom")
    w.on_tick = on_tick
    th = threading.Thread(target=w._frames, daemon=True)
    th.start()
    w.trigger.seen("velocity", K)
    deadline = time.monotonic() + 2.0
    while len(seen) < 1 and time.monotonic() < deadline:
        time.sleep(0.01)
    w.trigger.seen("velocity", K1)
    while len(seen) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    w._stopping.set()
    th.join(2.0)
    assert len(seen) == 2                          # the frame after the error was computed
    assert w.frame_errors == 1
    assert w.log.errors and "boom" in w.log.errors[0]


def test_a_velocity_then_pose_at_the_same_frame_is_on_time():
    """#202 with #201: the trigger's own contract for the sensors path, velocity and then the
    pose of the same frame k (139's case)."""
    t = FrameTrigger(["pose"], wait_s=1.0)
    t.seen("velocity", K)
    t.seen("pose", K)
    assert t.next_frame(timeout=1.0) == (K, [])


def test_on_its_sensors_the_velocity_report_brings_the_frames_pose():
    """#202 with #201: on its sensors the pilot's pose for frame k is the filter's once that
    frame's velocity report is folded in, so _on_velocity marks the pose seen at k after the
    filter took it; without that every lockstep frame waited out the bound with the pose late."""
    from types import SimpleNamespace

    from scensim_agent.adapters.pose_filter import PoseFilter
    from scensim_agent.adapters.simple_pilot import RosWorld
    w = RosWorld.__new__(RosWorld)
    w.trigger = FrameTrigger(["pose"], wait_s=0.3)
    w.filter = PoseFilter()
    w._lock = threading.Lock()
    w.now = lambda: 0.0
    folded = []
    real = w.filter.velocity_ns
    w.filter.velocity_ns = lambda *a: (folded.append(a[0]), real(*a))
    stamp = SimpleNamespace(sec=K // 1_000_000_000, nanosec=K % 1_000_000_000)
    w._on_velocity(SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                                   longitudinal_velocity=1.0, lateral_velocity=0.0,
                                   heading_rate=0.0))
    assert folded == [K]                            # the stamp's exact ns (#218)
    start = time.monotonic()
    assert w.trigger.next_frame(timeout=1.0) == (K, [])
    assert time.monotonic() - start < 0.2           # not the bound: the pose was on time


def test_in_lockstep_the_sensors_state_is_the_frames_not_the_clocks():
    """#218: under lockstep the pose is estimated at the frame's stamp (its velocity report's),
    not at /clock, which can still be the previous frame's when the frame is computed; and the
    stamps of the fix and heading folded in are kept for the frame's log line."""
    from scensim_agent.adapters.pose_filter import PoseFilter
    from scensim_agent.adapters.simple_pilot import RosWorld
    w = RosWorld.__new__(RosWorld)
    w.trigger = FrameTrigger(["pose"], wait_s=0.3)
    w.filter = PoseFilter()
    w._lock = threading.Lock()
    k_s = K * 1e-9
    w.filter.heading(k_s - 0.1, 0.0, 1e-6)
    w.filter.fix(k_s - 0.1, 10.0, 0.0, 0.0, 4e-4)
    w.filter.velocity(k_s - 0.05, 2.0, 0.0, 0.0)
    w.filter.velocity(k_s, 2.0, 0.0, 0.0)
    w.filter.fix(k_s, 99.0, 0.0, 0.0, 4e-4)        # stamped k: not in frame k's pose
    w.frame = (K, [])
    w.now = lambda: k_s - 0.05                     # /clock still at the previous frame
    st = w.state()
    assert st.stamp == pytest.approx(k_s)
    assert st.x == pytest.approx(10.0 + 2.0 * 0.05)   # moving from k - 0.05 only
    assert w.folded_ns == {"gnss": K - 100_000_000, "ins": K - 100_000_000}


def _sensors_world(frame_ns):
    from scensim_agent.adapters.gnss_projector import CARLA_DEFAULT
    from scensim_agent.adapters.pose_filter import PoseFilter
    from scensim_agent.adapters.simple_pilot import RosWorld
    w = RosWorld.__new__(RosWorld)
    w.trigger = FrameTrigger(["pose"], wait_s=0.3)
    w.filter = PoseFilter()
    w._lock = threading.Lock()
    w._warned = set()
    w.projector = CARLA_DEFAULT
    w._lever = (0.0, 0.0, 0.0)
    w.frame = (frame_ns, [])
    w.now = lambda: frame_ns * 1e-9
    return w


def _msgs(stamp_ns, x, v, yaw=0.0):
    from types import SimpleNamespace as N
    st = N(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
    from scensim_agent.adapters.gnss_projector import CARLA_DEFAULT
    lat, lon, alt = CARLA_DEFAULT.from_map(x, 0.0, 0.0)
    fix = N(header=N(stamp=st), status=N(status=0), latitude=lat, longitude=lon, altitude=alt,
            position_covariance=[4e-4, 0.0, 0.0, 0.0, 4e-4, 0.0, 0.0, 0.0, 1e-3],
            position_covariance_type=2)
    ins = N(header=N(stamp=st), orientation=N(
        orientation=N(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
        rmse_rotation_z=0.0035))
    vel = N(header=N(stamp=st), longitudinal_velocity=v, lateral_velocity=0.0, heading_rate=0.0)
    return fix, ins, vel


def test_a_frame_whose_float_stamps_differ_still_takes_its_velocity_not_its_fix():
    """139's measurement on #218: sec + ns * 1e-9 and (sec * 1e9 + ns) * 1e-9 differ in the
    last bit for about a third of frame stamps (here 1000.15 s); the frame's pose must still
    take frame k's velocity report and not frame k's fix, in either arrival order."""
    k_prev, k = 1000 * 10**9 + 50_000_000, 1000 * 10**9 + 150_000_000
    assert (1000 + 150_000_000 * 1e-9) != k * 1e-9        # the failing set
    poses = []
    for receiver_first in (True, False):
        w = _sensors_world(k)
        f0, i0, v0 = _msgs(k_prev, 10.0, 0.0)
        w._on_ins(i0)
        w._on_fix(f0)
        w._on_velocity(v0)
        f1, i1, v1 = _msgs(k, 10.9, 4.0)            # frame k's fix, 0.9 m on: not in frame k
        if receiver_first:
            w._on_ins(i1)
            w._on_fix(f1)
        w._on_velocity(v1)
        st = w.state()
        if not receiver_first:
            w._on_ins(i1)
            w._on_fix(f1)
        poses.append((st.x, st.y, st.yaw, st.v))
        assert st.v == 4.0                          # frame k's velocity report is in
        assert w.folded_ns["gnss"] == k_prev        # frame k's fix is not
    assert poses[0] == poses[1]
