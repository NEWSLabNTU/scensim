"""simple_pilot in lockstep (scensim #201 part a): one command per frame, on that frame's inputs,
stamped with that frame's stamp, which acb matches exactly before it answers the tick gate.

`FrameTrigger` is the pure part: a new odometry stamp names the frame; the frame is computed
once its other inputs (the velocity report, aeb_ttc's lidar) carry a stamp at least that
frame's, or when the bound runs out, the late inputs named as misses."""

import threading
import time

import pytest

from scensim_agent.adapters.simple_pilot import DEFAULTS, FrameTrigger, SimplePilotAgent

K = 1_000_050_000_000
K1 = 1_000_100_000_000


def test_a_frame_is_computed_once_its_inputs_are_in():
    t = FrameTrigger(["velocity"], wait_s=1.0)
    t.seen("odom", K)
    out = []
    th = threading.Thread(target=lambda: out.append(t.next_frame(timeout=2.0)))
    th.start()
    time.sleep(0.05)
    assert not out                                   # the velocity report for K is not here
    t.seen("velocity", K)
    th.join(2.0)
    assert out == [(K, [])]


def test_each_frame_once():
    t = FrameTrigger([], wait_s=1.0)
    t.seen("odom", K)
    assert t.next_frame(timeout=1.0) == (K, [])
    assert t.next_frame(timeout=0.05) is None       # no new frame: nothing to compute
    t.seen("odom", K)                               # the same frame again
    assert t.next_frame(timeout=0.05) is None
    t.seen("odom", K1)
    assert t.next_frame(timeout=1.0) == (K1, [])


def test_a_late_input_is_a_named_miss_after_the_bound():
    t = FrameTrigger(["velocity", "lidar"], wait_s=0.05)
    t.seen("odom", K)
    t.seen("velocity", K)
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
