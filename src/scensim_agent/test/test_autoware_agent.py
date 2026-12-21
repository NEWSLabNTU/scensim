"""AutowareAgent on a fake Autoware and a fake clock (the acb_pilot core's tests, moved with
it in roadmap 030 step 6), and through `scensim-agent check`."""

import math
import threading

import pytest

from scensim_agent import Episode, Failed
from scensim_agent import protocol as P
from scensim_agent.adapters import autoware as C
from scensim_agent.check import run_check
from fake_autoware import Clock, FakeAutoware

GOAL = {"x": 50.0, "y": 0.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}
START = {"x": 190.8, "y": -130.1, "z": 0.3, "qx": 0.0, "qy": 0.0,
         "qz": math.sin(1.5708), "qw": math.cos(1.5708)}


@pytest.fixture
def rig():
    clock = Clock()
    autoware = FakeAutoware(clock)
    autoware.true_pose = dict(START)  # where SSv2 puts the car; the reset pose names it
    agent = C.AutowareAgent({"step_period": 0}, port=autoware, clock=clock,
                            sleep=clock.sleep)
    return clock, autoware, agent


@pytest.fixture
def agent_log(rig):
    """The agent's own log lines (a handler on its logger: caplog misses them under ROS's
    pytest plugins, which rewire the logging tree)."""
    import logging
    lines = []

    class Keep(logging.Handler):
        def emit(self, record):
            lines.append(record.getMessage())

    handler = Keep(level=logging.DEBUG)
    log = rig[2].log
    log.addHandler(handler)
    old = log.level
    log.setLevel(logging.DEBUG)
    yield lines
    log.removeHandler(handler)
    log.setLevel(old)


def run(clock, agent, seconds, dt=0.1):
    for _ in range(int(seconds / dt)):
        clock.advance(dt)
        agent.step()


def test_phase_derivation_table():
    s = C.Snapshot(ready=False)
    assert C.derive_phase(s, False, False) == P.UNAVAILABLE
    s = C.Snapshot(ready=True, localization=C.LOC_INITIALIZING)
    assert C.derive_phase(s, False, False) == P.INITIALIZING
    s = C.Snapshot(ready=True, localization=C.LOC_INITIALIZED, route=C.ROUTE_UNSET)
    assert C.derive_phase(s, False, False) == P.IDLE
    assert C.derive_phase(s, True, False) == P.INITIALIZING  # re-localizing
    s.route, s.mode = C.ROUTE_SET, C.MODE_STOP
    assert C.derive_phase(s, False, False) == P.PLANNING
    s.autonomous_available = True
    assert C.derive_phase(s, False, False) == P.READY
    assert C.derive_phase(s, False, True) == P.STOPPED
    s.mode, s.control_enabled = C.MODE_AUTONOMOUS, True
    assert C.derive_phase(s, False, False) == P.DRIVING
    s.route = C.ROUTE_ARRIVED
    assert C.derive_phase(s, False, False) == P.ARRIVED


def test_reset_goal_engage_arrive(rig):
    clock, autoware, agent = rig
    agent.on_reset(Episode(episode="ego-1", pose=START))
    assert "initialize" in autoware.calls
    assert autoware.init_stamp > 50.0  # stamped with a scan newer than the old estimate
    assert agent.phase == P.IDLE
    assert C.consistent(START, agent.state_message()["pose"])
    agent.on_goal(GOAL, [])
    assert agent.phase in (P.PLANNING, P.READY)
    run(clock, agent, 2.0)
    assert autoware.calls.count("change_to_autonomous") >= 1
    assert agent.phase == P.DRIVING
    autoware.arrive()
    agent.step()
    assert agent.phase == P.ARRIVED


def test_reset_drops_a_driven_route_first(rig):
    clock, autoware, agent = rig
    agent.on_goal(GOAL, [])
    run(clock, agent, 2.0)
    assert agent.phase == P.DRIVING
    agent.on_reset(Episode(pose=START))
    calls = autoware.calls
    assert calls.index("change_to_stop") < calls.index("clear_route") < calls.index("initialize")
    assert agent.goal is None and agent.phase == P.IDLE


def test_reset_waits_for_fresh_scans_but_not_forever(rig):
    clock, autoware, agent = rig
    autoware.publish_scans = False
    started = clock()
    agent.on_reset(Episode(pose=START))
    assert "initialize" in autoware.calls
    assert clock() - started >= agent.cfg["scan_wait"]


def test_reset_ignores_a_gnss_fix_stamped_before_the_reset(rig):
    # scensim #368: Autoware's pose initializer aligns on the newest GNSS fix it holds. A fix
    # from before the reset (the previous run's position) must not release the initialization;
    # only fixes stamped after the reset do.
    clock, autoware, agent = rig
    started = clock()
    autoware.publish_gnss = lambda t: 49.0 if t < started + 3.0 else t
    agent.on_reset(Episode(pose=START))
    assert autoware.init_times and autoware.init_times[0] >= started + 3.0
    assert autoware.init_times[0] < started + 3.0 + 1.0
    assert agent.phase == P.IDLE


def test_reset_needs_a_gnss_fix_newer_than_the_one_held_at_the_reset(rig):
    # the fix Autoware already holds may be stamped after the old estimate; it is still stale
    clock, autoware, agent = rig
    autoware.s.gnss_stamp = 60.0  # newer than the estimate (50.0), but held before the reset
    started = clock()
    autoware.publish_gnss = lambda t: 60.0 if t < started + 2.0 else t
    agent.on_reset(Episode(pose=START))
    assert autoware.init_times[0] >= started + 2.0


def test_reset_fails_loudly_without_a_fresh_gnss_fix(rig):
    clock, autoware, agent = rig
    autoware.publish_gnss = lambda t: 49.0  # only the stale fix, repeated
    started = clock()
    with pytest.raises(Failed, match=r"no GNSS fix stamped after the reset in 20 s.*#368"):
        agent.on_reset(Episode(pose=START))
    assert "initialize" not in autoware.calls
    assert clock() - started >= agent.cfg["gnss_timeout"]
    assert "no GNSS fix" in agent.state_message()["detail"]
    assert agent.state_message()["phase"] != P.IDLE


def test_reset_without_gnss_when_the_stack_has_none(rig):
    clock, autoware, agent0 = rig
    autoware.publish_gnss = False
    agent = C.AutowareAgent({"step_period": 0, "gnss_required": False}, port=autoware,
                            clock=clock, sleep=clock.sleep)
    agent.on_reset(Episode(pose=START))
    assert "initialize" in autoware.calls and agent.phase == P.IDLE


def test_reset_fails_when_localization_does_not_converge(rig):
    clock, autoware, agent = rig
    autoware.CONVERGE_TIME = 1e9
    with pytest.raises(Failed, match="not INITIALIZED"):
        agent.on_reset(Episode(pose=START))
    assert "not INITIALIZED" in agent.state_message()["detail"]


def test_after_a_failed_reset_the_agent_refuses_a_goal(rig):
    # issue 197: the reset failed, the agent went IDLE and took the goal 72 ms later
    clock, autoware, agent = rig
    autoware.CONVERGE_TIME = 1e9
    with pytest.raises(Failed, match="not INITIALIZED"):
        agent.on_reset(Episode(pose=START))
    assert agent.state_message()["phase"] != P.IDLE
    with pytest.raises(Failed, match="no goal after a failed reset: .*not INITIALIZED"):
        agent.on_goal(GOAL, [])
    assert "set_route" not in autoware.calls
    assert "not INITIALIZED" in agent.state_message()["detail"]


def test_a_new_reset_clears_the_failed_state(rig):
    clock, autoware, agent = rig
    autoware.CONVERGE_TIME = 1e9
    with pytest.raises(Failed):
        agent.on_reset(Episode(pose=START))
    autoware.CONVERGE_TIME = 1.0
    agent.on_reset(Episode(pose=START))
    assert agent.state_message()["phase"] == P.IDLE
    agent.on_goal(GOAL, [])
    assert "set_route" in autoware.calls


def test_reset_checks_the_scan_matcher_score_on_a_healthy_start(rig):
    clock, autoware, agent = rig
    started = clock()
    agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 1
    assert agent.phase == P.IDLE
    assert clock() - started < autoware.CONVERGE_TIME + 1.0  # no wait beyond one score


def test_reset_initializes_again_when_the_scan_is_lost(rig):
    # roadmap 072, leg 63: the align converges, then NDT scores every scan at exactly 0
    clock, autoware, agent = rig
    autoware.score_value = [0.0, 3.0]
    agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 2
    assert agent.phase == P.IDLE


def test_reset_fails_loudly_when_the_scan_stays_lost(rig):
    clock, autoware, agent = rig
    autoware.score_value = 0.0
    with pytest.raises(Failed, match="at 0 or below"):
        agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 1 + agent.cfg["reinitialize_attempts"]
    assert "gave up after 4 initialization(s)" in agent.state_message()["detail"]


def test_lost_score_forces_the_retry(rig):
    # how the retry is exercised on a live stack: every real score counts as lost
    clock = Clock()
    autoware = FakeAutoware(clock)
    agent = C.AutowareAgent({"step_period": 0, "lost_score": 100.0}, port=autoware,
                            clock=clock, sleep=clock.sleep)
    with pytest.raises(Failed, match="at 100 or below"):
        agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 4


def test_reset_without_a_scan_matcher_score_does_not_hold(rig):
    clock, autoware, agent = rig
    autoware.score_value = None
    started = clock()
    agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 1
    assert agent.phase == P.IDLE
    assert clock() - started <= autoware.CONVERGE_TIME + agent.cfg["verify_window"] + 0.5


def test_reset_retries_a_refused_initialize(rig):
    clock, autoware, agent = rig
    autoware.refuse.add("initialize")
    calls = []
    original = autoware.initialize

    def initialize(stamp):  # refused twice, then accepted
        calls.append(clock())
        if len(calls) == 3:
            autoware.refuse.clear()
        return original(stamp)

    autoware.initialize = initialize
    agent.on_reset(Episode(pose=START))
    assert len(calls) == 3 and agent.phase == P.IDLE


TIMED_OUT = f"/api/localization/initialize: {C.NO_RESPONSE} 60.0 s"


def _timing_out_first(autoware, then=None):
    """The first initialize call times out while its align goes on in Autoware (issue 046):
    the fake's align runs as for an accepted call, the agent sees no answer. `then(autoware)`
    shapes that align."""
    calls = []
    original = autoware.initialize

    def initialize(stamp):
        calls.append(stamp)
        ok, message = original(stamp)
        if len(calls) == 1:
            if then is not None:
                then(autoware)
            return False, TIMED_OUT
        return ok, message

    autoware.initialize = initialize
    return calls


def test_a_timed_out_initialize_whose_align_takes_the_pose_is_not_sent_again(rig):
    clock, autoware, agent = rig
    calls = _timing_out_first(autoware)
    agent.on_reset(Episode(pose=START))
    assert len(calls) == 1 and agent.phase == P.IDLE


def test_a_timed_out_initialize_is_taken_where_its_align_lands(rig):
    # issue 195: the agent no longer judges an align by the reset pose; an align that ends
    # INITIALIZED with a fresh estimate is Autoware's answer, wherever it landed
    clock, autoware, agent = rig
    autoware.CONVERGE_TIME = 5.0
    agent.cfg["initialize_retry"] = 0.5
    elsewhere = dict(START, x=START["x"] + 40.0)
    calls = _timing_out_first(autoware, lambda a: setattr(a, "init_pose", elsewhere))
    agent.on_reset(Episode(pose=START))
    assert len(calls) == 1 and agent.phase == P.IDLE


def test_no_initialize_is_queued_while_a_timed_out_align_runs(rig):
    clock, autoware, agent = rig
    agent.cfg["align_wait"] = 10.0

    def stuck(a):   # the align never ends
        a.initialized_at = None

    calls = _timing_out_first(autoware, stuck)
    with pytest.raises(Failed, match="stayed INITIALIZING 10 s"):
        agent.on_reset(Episode(pose=START))
    assert len(calls) == 1


def test_a_refused_initialize_is_not_taken_for_an_align_in_flight(rig):
    clock, autoware, agent = rig
    autoware.refuse.add("initialize")
    with pytest.raises(Failed, match="refused"):
        agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == agent.cfg["initialize_attempts"]


def test_the_initialize_timeout_is_a_setting_the_port_gets():
    clock = Clock()
    autoware = FakeAutoware(clock)
    C.AutowareAgent({"step_period": 0, "initialize_timeout": 90.0}, port=autoware,
                    clock=clock, sleep=clock.sleep)
    assert autoware.initialize_timeout == 90.0
    assert C.DEFAULTS["initialize_timeout"] == 120.0   # SSv2's initialize_duration (issue 046)


def test_reset_gives_up_after_the_initialize_attempts(rig):
    clock, autoware, agent = rig
    autoware.refuse.add("initialize")
    with pytest.raises(Failed, match="refused"):
        agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == agent.cfg["initialize_attempts"]


def test_reset_waits_out_services_restarting_mid_reset(rig):
    # The ADAPI container restarting under a healer: initialize is unavailable, not
    # refused, for longer than the attempts would last; no attempt is spent on it.
    clock, autoware, agent = rig
    original = autoware.initialize
    down = []

    def initialize(stamp):
        if not down:
            down.append(clock())
            autoware.s.ready = False
            return False, "/api/localization/initialize: service not available"
        return original(stamp)

    def back():
        if down and clock() - down[0] > 40.0:
            autoware.s.ready = True

    autoware.initialize = initialize
    clock.hooks.append(back)
    agent.on_reset(Episode(pose=START))
    assert agent.phase == P.IDLE and autoware.calls.count("initialize") == 1


def test_reset_waits_for_autoware(rig):
    clock, autoware, agent = rig
    autoware.s.ready = False
    agent.cfg["ready_timeout"] = 3.0
    with pytest.raises(Failed, match="did not answer"):
        agent.on_reset(Episode(pose=START))


def test_overridden_step():
    clock = Clock()
    autoware = FakeAutoware(clock)
    seen = []

    class Quick(C.AutowareAgent):
        def relocalize(self, pose):  # trust the simulator's teleport
            seen.append(pose)

    agent = Quick({"step_period": 0}, port=autoware, clock=clock, sleep=clock.sleep)
    agent.on_reset(Episode(pose=START))
    assert seen == [START] and "initialize" not in autoware.calls


def test_duplicate_goal_is_not_resent(rig):
    clock, autoware, agent = rig
    agent.on_goal(GOAL, [])
    calls = autoware.calls.count("set_route")
    agent.on_goal(GOAL, [])
    assert autoware.calls.count("set_route") == calls


def test_new_goal_while_driving_stops_clears_and_reroutes(rig):
    clock, autoware, agent = rig
    agent.on_goal(GOAL, [])
    run(clock, agent, 2.0)
    assert agent.phase == P.DRIVING
    other = dict(GOAL, x=80.0)
    agent.on_goal(other, [])
    assert autoware.calls[-3:] == ["change_to_stop", "clear_route", "set_route"]
    run(clock, agent, 2.0)
    assert agent.phase == P.DRIVING and autoware.goal == other


def test_stop_holds_until_the_next_goal(rig):
    clock, autoware, agent = rig
    agent.on_goal(GOAL, [])
    run(clock, agent, 2.0)
    agent.on_stop()
    run(clock, agent, 5.0)
    assert agent.phase == P.STOPPED  # no re-engage
    assert autoware.calls.count("change_to_autonomous") == 1


def test_engage_retries_while_autoware_refuses(rig):
    clock, autoware, agent = rig
    autoware.refuse.add("change_to_autonomous")
    agent.on_goal(GOAL, [])
    run(clock, agent, 8.0)
    assert autoware.calls.count("change_to_autonomous") >= 2
    assert agent.phase == P.READY
    autoware.refuse.clear()
    run(clock, agent, 4.0)
    assert agent.phase == P.DRIVING


def test_goal_refused_by_autoware_fails(rig):
    clock, autoware, agent = rig
    autoware.refuse.add("set_route")
    with pytest.raises(Failed, match="refused"):
        agent.on_goal(GOAL, [])


def test_unavailable_autoware(rig):
    clock, autoware, agent = rig
    autoware.s.ready = False
    agent.step()
    assert agent.phase == P.UNAVAILABLE
    with pytest.raises(Failed):
        agent.on_goal(GOAL, [])


def test_speed_limit(rig):
    clock, autoware, agent = rig
    agent.on_speed_limit(8.0)
    assert autoware.velocity_limit == 8.0
    agent.on_speed_limit(None)  # no limit: nothing sent
    assert autoware.calls.count("velocity_limit") == 1


def test_rtc_only_with_the_services(rig):
    clock, autoware, agent = rig
    assert P.COOPERATE not in agent.capabilities()
    with pytest.raises(Failed):
        agent.on_cooperate("INTERSECTION", "ACTIVATE")
    autoware.s.rtc = True
    agent.on_cooperate("INTERSECTION", "ACTIVATE")
    assert P.COOPERATE in agent.capabilities()


@pytest.mark.parametrize("emergency, mrm, behavior, fault, progress", [
    (False, C.MRM_NORMAL, 1, P.FAULT_NONE, None),
    (False, C.MRM_OPERATING, 2, P.MINIMAL_RISK_MANEUVER, P.OPERATING),
    (False, C.MRM_SUCCEEDED, 3, P.MINIMAL_RISK_MANEUVER, P.SUCCEEDED),
    (True, C.MRM_OPERATING, 2, P.EMERGENCY, None),
])
def test_fault_reporting(rig, emergency, mrm, behavior, fault, progress):
    clock, autoware, agent = rig
    autoware.s.emergency, autoware.s.mrm_state, autoware.s.mrm_behavior = (emergency, mrm,
                                                                          behavior)
    agent.step()
    message = agent.state_message()
    assert message["fault"] == fault
    assert message.get("fault_progress") == progress
    P.validate(message)


def test_state_message_is_valid_protocol(rig):
    clock, autoware, agent = rig
    autoware.s.turn_indicators = 2
    agent.step()
    message = agent.state_message()
    assert message["turn_indicators"] == P.LEFT
    P.decode(P.encode(message))


class _RealTimeFake(C.AutowareAgent):
    """For `scensim-agent check`: a fake Autoware on its own real-time clock."""

    def make_port(self):
        clock = Clock()
        port = FakeAutoware(clock)
        port.CONVERGE_TIME = 0.3

        def tick():
            while not self._closing.wait(0.05):
                clock.advance(0.05)
        threading.Thread(target=tick, daemon=True).start()
        return port


def test_passes_check_on_a_fake_autoware():
    report = run_check(_RealTimeFake, {"step_period": 0.05, "settle": 0.5}, 15.0)
    assert report.passed, report.text()


# --- issue 195: the reset gives Autoware no pose ----------------------------------------------

def test_reset_initializes_without_a_pose(rig):
    clock, autoware, agent = rig
    agent.on_reset(Episode(pose=START))
    assert autoware.init_args and all(len(a) == 1 for a in autoware.init_args)  # the stamp only
    assert agent.phase == P.IDLE
    assert C.consistent(START, agent.state_message()["pose"])  # the car's own pose, found


def test_an_estimate_off_the_reset_pose_is_accepted_and_logged(rig, agent_log):
    clock, autoware, agent = rig
    autoware.align_error = (0.4, -0.3, 0.12)
    agent.on_reset(Episode(pose=START))
    assert autoware.calls.count("initialize") == 1 and agent.phase == P.IDLE
    line = next(x for x in agent_log if "from the reset pose" in x)
    assert "yaw +0.1200 rad" in line and "0.50 m" in line and "not used" in line


def test_reset_waits_out_an_initialization_already_running(rig):
    # issue 046: the automatic initializer (gnss_enabled) started before SSv2 placed the car
    clock, autoware, agent = rig
    autoware.true_pose = dict(START, x=0.0, y=0.0)   # where the car stood at stack start
    autoware.CONVERGE_TIME = 5.0
    autoware.begin_initialization()
    started = clock()
    autoware.true_pose = dict(START)                  # SSv2 places it
    at = []
    original = autoware.initialize

    def initialize(stamp):
        at.append(clock())
        return original(stamp)

    autoware.initialize = initialize
    agent.on_reset(Episode(pose=START))
    assert len(at) == 1 and at[0] >= started + 5.0  # ours, after the automatic one ended
    assert agent.phase == P.IDLE
    assert C.consistent(START, agent.state_message()["pose"])


def test_an_initialization_that_never_ends_fails_the_reset(rig):
    clock, autoware, agent = rig
    agent.cfg["align_wait"] = 10.0
    autoware.begin_initialization()
    autoware.initialized_at = None                   # it never ends
    with pytest.raises(Failed, match="INITIALIZING"):
        agent.on_reset(Episode(pose=START))
    assert "initialize" not in autoware.calls


@pytest.mark.parametrize("key", ["yaw_tolerance", "position_tolerance"])
def test_the_reset_pose_tolerances_are_refused_by_name(key):
    clock = Clock()
    with pytest.raises(ValueError, match=key):
        C.AutowareAgent({"step_period": 0, key: 0.5}, port=FakeAutoware(clock), clock=clock,
                        sleep=clock.sleep)
