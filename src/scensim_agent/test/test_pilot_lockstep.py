"""simple_pilot in lockstep (scensim #201 part a): one command per frame, on that frame's inputs,
stamped with that frame's stamp, which acb matches exactly before it answers the tick gate.

`FrameTrigger` is the pure part: a new stamp on acb's velocity report names the frame (acb
publishes it every frame, stamped with the frame, whatever the pilot's pose source); the frame
is computed once its other inputs (the pose, aeb_ttc's lidar) carry a stamp at least that
frame's, or when the bound runs out, the late inputs named as misses."""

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
