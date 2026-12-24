"""simple_pilot in lockstep (scensim #201 item 3): the goal takes effect on a frame named from the
storyboard's start, not on whichever frame the pilot reaches when the goal's message arrives.

The relay sends the goal when SSv2's concealer gets to it, on wall time; SSv2 starts its
storyboard on the first step on which the ego is engaged, also on wall time. So the bridge,
which sees SSv2's npc_logic_started in step, names the storyboard's start frame (`story_start`,
its stamp and the frame period), and the pilot holds a goal it took before that until
`start + frames * period`, then plans on that frame's pose. A goal taken after the story has
started takes effect on arrival, as before."""

import math

from scensim_agent import protocol as P
from scensim_agent.adapters.simple_pilot import SimplePilotAgent

PERIOD_NS = 50_000_000
GOAL = {"x": 60.0, "y": 0.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}


def pilot():
    # truth_debug: the fake world's true pose, so the test reads the planned start exactly
    a = SimplePilotAgent({"world": "fake", "fake_realtime": False, "lockstep": True,
                          "pose_source": "truth_debug", "route": "direct"})
    a.report = lambda *args, **kw: None
    return a


def frame_ns(a):
    return round(a.world.t * 1e9)


def step(a, n=1):
    """n frames; returns the relay commands logged on each, by frame stamp."""
    out = {}
    for _ in range(n):
        a.world.advance(a.world.TICK)
        out[frame_ns(a)] = list(a.world.log_fields.get("relay", []))
    return out


def goal_frames(log):
    return [k for k, relay in log.items() if "set_goal" in relay]


def test_the_goal_takes_effect_on_the_named_frame_whenever_the_frames_ran():
    # T1: the same named frame, whether the pilot ticked 0 or 3 frames between the goal's
    # arrival and story_start's
    for frames_between in (0, 3):
        a = pilot()
        log = step(a, 2)
        a.on_goal(GOAL, [])
        log.update(step(a, frames_between))
        start_ns = frame_ns(a) + PERIOD_NS          # the next frame is the story's first
        a.on_story_start(start_ns, PERIOD_NS, 4)
        log.update(step(a, 12))
        assert goal_frames(log) == [start_ns + 4 * PERIOD_NS], frames_between
        assert a.mode == "drive"
        assert a.command_late == 0


def test_the_goal_is_held_until_its_frame():
    a = pilot()
    a.on_goal(GOAL, [])
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    for _ in range(4):        # frames start .. start + 3: held
        step(a)
        assert a.mode == "hold" and a.ctl.path is None
    step(a)                   # start + 4
    assert a.mode == "drive"


def test_a_goal_whose_frame_has_passed_is_applied_next_and_counted_late():
    # T2: story_start arrives after start + 4 has gone by
    a = pilot()
    a.on_goal(GOAL, [])
    step(a, 10)
    start_ns = frame_ns(a) - 8 * PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    log = step(a, 1)
    assert goal_frames(log) == [frame_ns(a)]
    assert a.command_late == 1
    assert a.world.log_fields.get("command_late") is True


def test_the_goal_plans_on_the_pose_of_its_frame():
    # T3: the car is moved between the goal's arrival and its frame; the route starts where
    # the car is on that frame, not where it was when the goal came
    a = pilot()
    a.on_goal(GOAL, [])
    a.world.x, a.world.y = 7.0, 0.5
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    step(a, 5)
    x0, y0 = a.ctl.path.x[0], a.ctl.path.y[0]
    assert math.hypot(x0 - 7.0, y0 - 0.5) < 0.05


def test_no_goal_takes_effect_before_story_start():
    # T5: however many frames pass
    a = pilot()
    a.on_goal(GOAL, [])
    log = step(a, 200)
    assert goal_frames(log) == []
    assert a.mode == "hold"


def test_a_goal_after_the_story_has_started_takes_effect_on_arrival():
    a = pilot()
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    step(a, 10)
    a.on_goal(GOAL, [])
    log = step(a, 1)
    assert goal_frames(log) == [frame_ns(a)]
    assert a.command_late == 0


def test_commands_behind_a_held_goal_do_not_overtake_it():
    a = pilot()
    a.on_goal(GOAL, [])
    a.on_speed_limit(3.0)
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    log = step(a, 5)
    assert log[start_ns + 4 * PERIOD_NS] == ["set_goal", "speed_limit 3"]
    assert a.ctl.limit == 3.0


def test_a_stop_behind_a_held_goal_follows_it_on_its_frame():
    a = pilot()
    a.on_goal(GOAL, [])
    a.on_stop()
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    log = step(a, 5)
    assert log[start_ns + 4 * PERIOD_NS] == ["set_goal", "stop"]
    assert a.mode == "hold"


def test_a_reset_drops_a_held_goal_and_the_story():
    from scensim_agent.agent import Episode
    a = pilot()
    a.on_goal(GOAL, [])
    a.on_story_start(frame_ns(a) + PERIOD_NS, PERIOD_NS, 4)
    a.on_reset(Episode(episode="next"))
    log = step(a, 10)
    assert goal_frames(log) == []
    assert a.mode == "hold"


def test_a_lockstep_pilot_offers_at_frame_and_story_start():
    a = pilot()
    assert P.AT_FRAME in a.capabilities() and P.STORY_START in a.capabilities()
    assert a.lockstep is True
    free = SimplePilotAgent({"world": "fake", "fake_realtime": False})
    assert P.AT_FRAME not in free.capabilities()
    assert free.lockstep is False


# scensim #201 round 4 (the user's ruling, 2026-12-24): until the goal's frame the pilot keeps
# the ego's initial speed instead of braking, so a scenario that starts the ego moving is not
# slowed by the wait for the named frame


def moving_pilot(v):
    a = pilot()
    a.world.v = v
    return a


def test_a_held_goal_after_story_start_keeps_the_speed():
    # U1: acceleration 0 at the ego's own speed, logged as keep, on every frame before the goal's
    a = moving_pilot(8.4)
    a.on_goal(GOAL, [])
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    for _ in range(4):        # frames start .. start + 3: the goal waits
        step(a)
        cmd = a.world.command
        assert cmd.accel == 0.0
        assert cmd.velocity == a.world.v
        assert a.world.log_fields["mode"] == "keep"
    assert math.isclose(a.world.v, 8.4)
    step(a)                   # start + 4: the goal
    assert a.mode == "drive"


def test_before_story_start_a_held_goal_still_holds():
    # U2: no story start yet: the hold, as before
    a = moving_pilot(8.4)
    a.on_goal(GOAL, [])
    step(a)
    assert a.world.command.accel < 0.0
    assert a.world.log_fields["mode"] == "hold"


def test_the_goal_frame_drives_after_keeping():
    # U3: on the goal's frame the pilot drives
    a = moving_pilot(5.0)
    a.on_goal(GOAL, [])
    start_ns = frame_ns(a) + PERIOD_NS
    a.on_story_start(start_ns, PERIOD_NS, 4)
    log = step(a, 6)
    assert goal_frames(log) == [start_ns + 4 * PERIOD_NS]
    assert a.mode == "drive" and a.world.log_fields["mode"] == "drive"


def test_without_a_held_goal_after_story_start_the_pilot_holds():
    # keep only while a goal waits for its frame: a stop after the story started brakes
    a = moving_pilot(8.4)
    a.on_story_start(frame_ns(a) + PERIOD_NS, PERIOD_NS, 4)
    step(a)
    assert a.world.command.accel < 0.0
    assert a.world.log_fields["mode"] == "hold"


def test_without_lockstep_a_goal_drives_at_once_and_never_keeps():
    # U4
    a = SimplePilotAgent({"world": "fake", "fake_realtime": False, "pose_source": "truth_debug",
                          "route": "direct"})
    a.report = lambda *args, **kw: None
    a.world.v = 8.4
    a.on_goal(GOAL, [])
    assert a.mode == "drive"
    a.world.advance(a.world.TICK)
    assert a.world.command.accel != 0.0 or a.world.command.velocity != a.world.v
