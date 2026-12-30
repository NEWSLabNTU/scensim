"""aeb_ttc's diagnostics in simple_pilot's lockstep log (scensim #411 D): each frame's line says
what the brake law saw, so a run that never brakes can be read without a replay.

The `aeb` field of the line (`log_fields`) holds the source's time to collision and gap, the
corridor's own gap, whether the latch is closed, and with `predict: crossing` each side's track:
its point's distance from the corridor's edge, its gap ahead, the samples it holds and its speed
toward the corridor. An infinite time or gap is written as null, so the line stays strict JSON.
Diagnostics only: the commands are the same with and without it."""
import json
import math

import pytest

from scensim_agent import Episode
from scensim_agent.adapters import aeb_ttc as A
from scensim_agent.adapters.simple_pilot import SimplePilotAgent, pose_dict

np = pytest.importorskip("numpy")


def agent(aeb=True, **extra):
    # the fake receiver's noise seeded, so each run sees the same pose estimate (unseeded, the
    # crossing test's edge 30 m out moved by +-0.25 m with the estimate's heading)
    cfg = {"world": "fake", "fake_realtime": False, "route": "direct", "max_speed_kmh": 60,
           "lockstep": True, "gnss_seed": 411}
    if aeb:
        cfg["aeb_ttc"] = {"source": "lidar", "target_speed": "$ego_speed", **extra}
    a = SimplePilotAgent(cfg)
    a.report = lambda *args, **kw: None
    return a


def start(a, ego_speed=8.0):
    w = a.world
    w.advance(0.05)
    a.on_reset(Episode(pose=pose_dict(0.0, 0.0, 0.0, 0.0), parameters={"ego_speed": ego_speed}))
    a.on_goal(pose_dict(200.0, 0.0, 0.0, 0.0), [])
    # in lockstep a goal waits for the storyboard's start: the next frame
    a.on_story_start(round((w.t + w.TICK) * 1e9), round(w.TICK * 1e9), 0)
    return w


def wall(x):
    return [(x, y / 10, z / 10) for y in range(-3, 4) for z in range(3, 15)]


def test_each_frame_logs_the_gap_the_ttc_and_the_latch():
    a = agent()
    try:
        w = start(a)
        w.obstacles = wall(80.0)
        seen_open = seen_closed = False
        for _ in range(int(20 / 0.05)):
            w.advance(0.05)
            if a.mode != "drive":
                continue
            rec = a.world.log_fields["aeb"]
            json.dumps(a.world.log_fields, allow_nan=False)      # strict JSON
            st = a.world.state()
            front = a.aeb.box[0] + a.aeb.box[1] / 2
            gap = 80.0 - st.x - front
            if gap > 1.0:
                # the law's own numbers, and the wall's distance within a frame's travel
                assert rec["corridor_gap"] == round(a.aeb.corridor_gap, 4)
                assert rec["corridor_gap"] == pytest.approx(gap, abs=0.5)
                assert rec["gap"] == rec["corridor_gap"]
                if st.v > 1.0:
                    assert rec["ttc"] == pytest.approx(rec["gap"] / st.v, rel=0.05)
            assert rec["braking"] is a.aeb.braking
            seen_open |= not rec["braking"]
            seen_closed |= rec["braking"]
        assert seen_open and seen_closed
    finally:
        a.close()


def test_nothing_ahead_is_logged_as_null_not_infinity():
    a = agent()
    try:
        w = start(a)
        for _ in range(40):
            w.advance(0.05)
        rec = a.world.log_fields["aeb"]
        assert rec["ttc"] is None and rec["gap"] is None and rec["corridor_gap"] is None
        assert rec["braking"] is False
        assert "crossing" not in rec              # predict is off
        json.dumps(a.world.log_fields, allow_nan=False)
    finally:
        a.close()


def test_the_crossing_track_is_logged_per_side():
    a = agent(predict="crossing")
    try:
        w = start(a)
        for _ in range(60):                       # up to speed, nothing near
            w.advance(0.05)
        half = a.aeb.box[2] / 2 + A.CORRIDOR_MARGIN
        y0 = -(half + 2.5)                        # right side, 2.5 m off the corridor's edge
        x = w.x + 30.0
        for k in range(6):                        # a walker 30 m ahead, 1 m/s toward it
            w.obstacles = [(x, y0 + 0.05 * k + dy / 20, z / 10)
                           for dy in range(-2, 3) for z in range(3, 15)]
            w.advance(0.05)
        rec = a.world.log_fields["aeb"]
        right = rec["crossing"]["right"]
        assert right["n"] >= A.TRACK_N
        # the tracker's own number, and the walker's edge nearest the corridor at the last sweep
        # (k = 5: y0 + 0.25 + 0.1) in base_link as the pilot placed it: from its pose estimate,
        # whose heading error turns a point 30 m out by about 0.3 m per 0.01 rad
        assert right["d"] == round(a.aeb.crossing.last[-1][0], 4)
        st = a.world.state()
        lateral = -(x - st.x) * math.sin(st.yaw) + (y0 + 0.35 - st.y) * math.cos(st.yaw)
        assert right["d"] == pytest.approx(-lateral - half, abs=0.01)
        assert right["vlat"] == pytest.approx(1.0, abs=0.15)
        assert rec["crossing"]["left"] is None
        json.dumps(a.world.log_fields, allow_nan=False)
    finally:
        a.close()


def test_a_pilot_without_aeb_logs_no_aeb_field():
    a = agent(aeb=False)
    try:
        w = start(a)
        for _ in range(10):
            w.advance(0.05)
        assert "aeb" not in a.world.log_fields
    finally:
        a.close()


def test_the_log_does_not_change_the_commands():
    def accels(log):
        a = agent()
        try:
            if not log:
                a.aeb.diagnostics = lambda *args, **kw: None
            w = start(a)
            w.obstacles = wall(60.0)
            out = []
            for _ in range(200):
                w.advance(0.05)
                out.append(w.command.accel)
            return out
        finally:
            a.close()
    assert accels(True) == accels(False)
    assert not math.isnan(sum(accels(True)))
