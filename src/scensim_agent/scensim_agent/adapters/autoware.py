"""`AutowareAgent`: Autoware as a `scensim_agent.Agent`, through its ADAPI (roadmap 030 step 6).

What SSv2's concealer used to do across domains, done on the vehicle side against
Autoware's own clock and sensors (moved here from autoware_carla_bridge's acb_pilot):

- reset (v2) / teleported (v1): stop and drop the route; wait until Autoware's services
  answer; wait for two LiDAR scans newer than the current estimate (the first after a
  respawn can belong to the previous vehicle) and two GNSS fixes newer than both the estimate
  and the fix Autoware held at the reset (scensim #368: its pose initializer aligns on the
  newest fix it holds, which may be the previous run's); initialize localization; report
  INITIALIZING until the estimate agrees with it (1 m, 0.2 rad, newer than before), and
  until the scan matcher scores a scan above 0 there (NDT's NVTL). An estimate that agrees
  while every score is exactly 0 has lost the scan (roadmap 072, leg 63): initialize again at
  the same pose, up to `reinitialize_attempts` times, then fail. Only then IDLE.
- goal: (stop and clear, then) set the route; once Autoware reports autonomous mode
  available, engage by itself, retrying while availability flickers.
- the state the relay sees: the phase derived from Autoware's localization, routing and
  operation-mode states, its MRM and emergency as faults, turn indicators, RTC statuses,
  the localization estimate as the pose.

The steps are methods a subclass overrides -- `wait_ready(timeout)`, `relocalize(pose)`,
`set_route(goal, waypoints, allow_goal_modification, segments)`, `engage()` -- and the
bounds are config keys (DEFAULTS). The Autoware side is an `AutopilotPort`: the ROS one
(`autoware_ros.AutowarePort`, ADAPI in the vehicle's ROS domain) by default, a fake in the
tests. This module needs no ROS; the port does.

    ros2 run scensim_agent autoware_agent --relay tcp://sim-host:5560 --entity ego
    (with use_sim_time: `--ros-args -p use_sim_time:=true`; see autoware_ros.main)
"""

import math
import threading
import time
from dataclasses import dataclass, field

import scensim_agent
from scensim_agent import protocol as P

# autoware_adapi_v1_msgs constants (duplicated so this module needs no ROS)
LOC_UNKNOWN, LOC_UNINITIALIZED, LOC_INITIALIZING, LOC_INITIALIZED = 0, 1, 2, 3
# a port's message for a call that got no answer in its time (the request may still run)
NO_RESPONSE = "no response in"
ROUTE_UNKNOWN, ROUTE_UNSET, ROUTE_SET, ROUTE_ARRIVED, ROUTE_CHANGING = 0, 1, 2, 3, 4
MODE_UNKNOWN, MODE_STOP, MODE_AUTONOMOUS, MODE_LOCAL, MODE_REMOTE = 0, 1, 2, 3, 4
MRM_UNKNOWN, MRM_NORMAL, MRM_OPERATING, MRM_SUCCEEDED, MRM_FAILED = 0, 1, 2, 3, 4
MRM_BEHAVIORS = {1: "NONE", 2: "EMERGENCY_STOP", 3: "COMFORTABLE_STOP", 4: "PULL_OVER"}
# autoware_vehicle_msgs/TurnIndicatorsCommand
TURN = {1: P.INDICATORS_NONE, 2: P.LEFT, 3: P.RIGHT}

# Issue 195: Autoware runs as a real car would; it is given no pose, and the agent does not judge
# its estimate against the reset pose. These keys set that judgement and are refused by name.
RETIRED = {
    "position_tolerance": "the agent no longer compares the estimate with the reset pose",
    "yaw_tolerance": "the agent no longer compares the estimate with the reset pose",
}

DEFAULTS = {
    "scans_required": 2,  # fresh LiDAR scans before initializing localization
    "scan_wait": 10.0,  # s: initialize anyway after this without them
    # scensim #368: Autoware's pose initializer aligns on the newest GNSS fix it holds. Right
    # after a reset that can be the previous run's last fix, still inside its
    # gnss_pose_timeout, and Autoware then localizes where the last run ended. So the agent
    # initializes only after `gnss_fixes_required` fixes stamped after the reset (stamps only:
    # Autoware is given no pose), and fails the reset after `gnss_timeout` s without them.
    # A stack without GNSS (gnss_enabled false) sets gnss_required false.
    "gnss_required": True,
    "gnss_fixes_required": 2,
    "gnss_timeout": 20.0,
    # Localization has this long to agree with the pose; the concealer allowed 10 s after
    # WAITING_FOR_ROUTE, but that clock now only starts once the agent reports IDLE.
    "converge_timeout": 30.0,
    "initialize_attempts": 5,
    # s one /api/localization/initialize may take (issue 046): the call returns when NDT's
    # align server has searched its particles, CPU-bound wall time that a loaded host
    # stretches: 76.5 s at load 56 (issue 046). 120 s, SSv2's initialize_duration, as the
    # relay's reset_timeout, which bounds the whole reset.
    "initialize_timeout": 120.0,
    # s to wait for an align still running after its initialize call timed out (issue 046):
    # the request is not cancelled, so a fresh call would only queue a second align behind it
    "align_wait": 60.0,
    # After the estimate agrees: the scan matcher's score (NVTL) must leave exactly 0 within
    # `lost_scores` scores, or the initialization is repeated (roadmap 072: an align that
    # converges and then matches nothing leaves Autoware in PLANNING for good). A stack whose
    # matcher publishes no score (ndt:=none) is not held: `verify_window` s without a score.
    "lost_scores": 10,
    "lost_score": 0.0,  # a score at or below this is a lost scan (raise it to force a retry)
    "verify_window": 5.0,
    "reinitialize_attempts": 3,
    "initialize_retry": 2.0,  # s between refused initialize calls
    "ready_timeout": 60.0,  # s at a reset for Autoware's services to answer
    "engage_retry": 3.0,  # s between engage attempts while availability flickers
    "settle": 2.0,  # s a command waits for its effect; below the relay's 2.5 s window
    "step_period": 0.1,  # s; 0: no background thread (the tests step by hand)
}


@dataclass
class Snapshot:
    """What the autopilot reports, at one instant. Stamps are in the autopilot's time."""

    ready: bool = False  # the autopilot's core services are callable
    localization: int = LOC_UNKNOWN
    route: int = ROUTE_UNKNOWN
    mode: int = MODE_UNKNOWN
    control_enabled: bool = False
    autonomous_available: bool = False
    pose: dict | None = None  # localization estimate, protocol pose
    pose_stamp: float = 0.0
    scan_stamp: float = 0.0  # newest localization scan
    scan_count: int = 0
    gnss_stamp: float = 0.0  # newest GNSS pose (/sensing/gnss/pose_with_covariance)
    gnss_count: int = 0
    score: float | None = None  # the scan matcher's newest score (NDT's NVTL)
    score_count: int = 0  # scores received
    score_above: int = 0  # of which above the agent's lost_score
    mrm_state: int = MRM_UNKNOWN
    mrm_behavior: int = 0
    emergency: bool = False
    turn_indicators: int = 0  # 0 = no command
    rtc_status: list | None = None
    rtc: bool = False  # cooperate / cooperate_auto services exist


class AutopilotPort:
    """The Autoware interface the agent drives. Each call returns (ok, message)."""

    lost_score = 0.0  # a scan-matcher score at or below this does not count in score_above
    initialize_timeout = 120.0  # s one initialize call may take (the agent's initialize_timeout)

    def snapshot(self) -> Snapshot:
        raise NotImplementedError

    def initialize(self, stamp):
        raise NotImplementedError

    def set_route(self, goal, waypoints, allow_goal_modification, segments):
        raise NotImplementedError

    def clear_route(self):
        raise NotImplementedError

    def change_to_autonomous(self):
        raise NotImplementedError

    def change_to_stop(self):
        raise NotImplementedError

    def set_velocity_limit(self, mps):
        raise NotImplementedError

    def cooperate(self, module, command, uuid):
        raise NotImplementedError

    def cooperate_auto(self, module, enable):
        raise NotImplementedError

    #: whether the vehicle side serves sensor faults (scensim #198): the agent offers
    #: `sensor_fault` only then
    sensor_faults_offered = False
    #: set by the agent: called (fault_id, sensor, affected, **record) when the vehicle side
    #: says a fault ended; record: an actuator fault's value and approximation, where the
    #: vehicle side's record has them (scensim #196)
    on_sensor_fault_done = None

    def sensor_fault(self, fault_id, kind, sensor, duration_s, value=None):
        """The vehicle side's answer: {applied, reason, onset_sim_ns, end_sim_ns}. `value`: an
        actuator fault's parameter, None for none (scensim #196)."""
        raise NotImplementedError

    def close(self):
        pass


def yaw_of(pose):
    return math.atan2(2.0 * (pose["qw"] * pose["qz"] + pose["qx"] * pose["qy"]),
                      1.0 - 2.0 * (pose["qy"] ** 2 + pose["qz"] ** 2))


def consistent(expected, actual, position_tolerance=1.0, yaw_tolerance=0.2):
    """The concealer's isLocalizationConsistentWith: planar distance and yaw."""
    yaw = math.remainder(yaw_of(actual) - yaw_of(expected), 2.0 * math.pi)
    return (math.hypot(actual["x"] - expected["x"], actual["y"] - expected["y"])
            <= position_tolerance and abs(yaw) <= yaw_tolerance)


def same_pose(a, b, tolerance=0.05):
    return a is not None and b is not None and all(
        abs(a[k] - b[k]) <= tolerance for k in P.POSE_KEYS)


def derive_phase(s: Snapshot, relocalizing: bool, stopped: bool) -> str:
    if not s.ready:
        return P.UNAVAILABLE
    if relocalizing or s.localization != LOC_INITIALIZED:
        return P.INITIALIZING
    if s.route == ROUTE_ARRIVED:
        return P.ARRIVED
    if s.route in (ROUTE_SET, ROUTE_CHANGING):
        if s.mode in (MODE_AUTONOMOUS, MODE_LOCAL, MODE_REMOTE) and s.control_enabled:
            return P.DRIVING
        if stopped:
            return P.STOPPED
        return P.READY if s.autonomous_available else P.PLANNING
    if s.route == ROUTE_UNSET:
        return P.IDLE
    return P.INITIALIZING


@dataclass
class Relocalization:
    pose: dict
    before: float  # estimate stamp at the start
    scan_count: int
    started: float
    stage: str = "scans"  # scans -> initialize -> converge -> verify -> done | failed
    fresh_scans: int = 0
    gnss_before: float = 0.0  # a fix must be newer than this: the reset's estimate and fix
    gnss_count: int = 0
    fresh_fixes: int = 0
    attempts: int = 0
    next_try: float = 0.0
    unready_since: float | None = None  # Autoware's services went away mid-reset
    align_pending: bool = False  # an initialize call timed out; its align may still run
    align_since: float | None = None  # when the agent began waiting for that align
    other_since: float | None = None  # waiting out an initialization it did not start
    deadline: float = 0.0
    last_scan_count: int = field(default=0)
    failure: str = ""
    reinits: int = 0  # initializations repeated after losing the scan
    verify_until: float = 0.0
    score_count0: int = 0
    score_above0: int = 0


class AutowareAgent(scensim_agent.Agent):
    """Autoware through an `AutopilotPort`. See the module docstring."""

    name = "autoware"
    initial_phase = P.UNAVAILABLE  # until Autoware's services answer

    def __init__(self, config=None, port: AutopilotPort | None = None, clock=time.monotonic,
                 sleep=time.sleep):
        super().__init__(config)
        retired = sorted(k for k in self.config if k in RETIRED)
        if retired:
            raise ValueError("agent config: " + "; ".join(
                f"{k} is retired ({RETIRED[k]}; issue 195)" for k in retired))
        self.cfg = {**DEFAULTS, **{k: v for k, v in self.config.items() if k in DEFAULTS}}
        self.clock, self.sleep = clock, sleep
        self._closing = threading.Event()
        self.port = port if port is not None else self.make_port()
        self.port.lost_score = float(self.cfg["lost_score"])
        self.port.initialize_timeout = float(self.cfg["initialize_timeout"])
        self._core = threading.RLock()
        self.relocalization: Relocalization | None = None
        self.resetting = False  # on_reset runs: INITIALIZING whatever Autoware shows
        # Issue 197: the last reset's failure, until the next reset. The ego was never placed:
        # INITIALIZING (not IDLE) whatever Autoware shows, and no goal is taken.
        self.reset_failure: str | None = None
        self.goal = None  # the active route's arguments
        self.stopped = False
        self.detail = ""
        self._last_engage = -math.inf
        self.port.on_sensor_fault_done = self.sensor_fault_done   # scensim #198
        self._thread = None
        if self.cfg["step_period"] > 0:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def make_port(self) -> AutopilotPort:
        """The ROS port over ADAPI (needs rclpy and Autoware's messages)."""
        from .autoware_ros import make_ros_port
        return make_ros_port(self)

    # -- state ----------------------------------------------------------------------------
    def derived_phase(self, snapshot=None) -> str:
        s = snapshot or self.port.snapshot()
        with self._core:
            return derive_phase(s, self.resetting or self.relocalization is not None
                                or self.reset_failure is not None, self.stopped)

    def publish_state(self, snapshot=None):
        """Report what Autoware shows now: phase, faults, indicators, RTC, pose."""
        s = snapshot or self.port.snapshot()
        if s.emergency:
            fault, behavior, progress = P.EMERGENCY, MRM_BEHAVIORS.get(s.mrm_behavior), None
        elif s.mrm_state in (MRM_OPERATING, MRM_SUCCEEDED, MRM_FAILED):
            fault = P.MINIMAL_RISK_MANEUVER
            behavior = MRM_BEHAVIORS.get(s.mrm_behavior)
            progress = {MRM_OPERATING: P.OPERATING, MRM_SUCCEEDED: P.SUCCEEDED,
                        MRM_FAILED: P.FAILED}[s.mrm_state]
        else:
            fault, behavior, progress = P.FAULT_NONE, None, None
        with self._core:
            detail = self.detail
        self.report(self.derived_phase(s), fault=fault, fault_behavior=behavior,
                    fault_progress=progress, turn_indicators=TURN.get(s.turn_indicators),
                    detail=detail, pose=s.pose,
                    rtc_status=s.rtc_status if s.rtc else None)

    def _wait_for(self, predicate, timeout=None):
        """Let Autoware's state show a command's effect before replying (bounded).

        Not at all while Autoware has published no state yet: its ADAPI state is latched
        but only appears once /clock runs, i.e. once a scenario ticks the simulator, and a
        command that waited for it here would outlive the relay's reply window every time.
        """
        first = self.port.snapshot()
        if first.mode == MODE_UNKNOWN and first.route == ROUTE_UNKNOWN:
            return predicate(first)
        end = self.clock() + (self.cfg["settle"] if timeout is None else timeout)
        while self.clock() < end:
            if predicate(self.port.snapshot()):
                return True
            self.sleep(0.05)
        return predicate(self.port.snapshot())

    # -- steps a subclass may override --------------------------------------------------
    def wait_ready(self, timeout):
        """Until Autoware's core services answer, or Failed."""
        end = self.clock() + timeout
        while not self.port.snapshot().ready:
            if self.clock() >= end:
                raise scensim_agent.Failed(f"Autoware's services did not answer in {timeout:.0f} s")
            self.sleep(0.2)

    def relocalize(self, pose):
        """Re-localize at `pose`; return when the estimate agrees with it, or Failed."""
        s = self.port.snapshot()
        with self._core:
            self.relocalization = Relocalization(
                pose=pose, before=s.pose_stamp, scan_count=s.scan_count,
                started=self.clock(), last_scan_count=s.scan_count,
                gnss_before=max(s.pose_stamp, s.gnss_stamp), gnss_count=s.gnss_count)
            self.detail = "re-localizing"
        self.log.info(f"re-localizing; Autoware is given no pose (the reset's is ({pose['x']:.2f}, "
                      f"{pose['y']:.2f}, yaw {yaw_of(pose):.2f}), for the record)")
        while True:
            with self._core:
                r = self.relocalization
            if r is None or r.stage in ("done", "failed"):
                break
            self._step_relocalization(r)
            if r.stage not in ("done", "failed"):
                self.sleep(0.1)
        with self._core:
            self.relocalization = None
            self.detail = r.failure if r is not None else ""
        if r is not None and r.stage == "failed":
            raise scensim_agent.Failed(r.failure)

    def set_route(self, goal, waypoints, allow_goal_modification=False, segments=None):
        """Set Autoware's route (clearing a previous one first), or Failed."""
        s = self.port.snapshot()
        if s.route in (ROUTE_SET, ROUTE_ARRIVED, ROUTE_CHANGING):
            ok, message = self._clear(s)
            if not ok:
                raise scensim_agent.Failed(f"could not clear the previous route: {message}")
        ok, message = self.port.set_route(goal, list(waypoints), allow_goal_modification,
                                          segments)
        if not ok:
            raise scensim_agent.Failed(message)
        self._wait_for(lambda s: s.route in (ROUTE_SET, ROUTE_ARRIVED, ROUTE_CHANGING))

    def engage(self):
        """Ask Autoware for autonomous mode: (ok, message). Called while the goal is wanted
        and Autoware is READY, every `engage_retry` s until it drives."""
        return self.port.change_to_autonomous()

    # -- hooks ------------------------------------------------------------------------------
    def on_reset(self, ep):
        with self._core:
            self.goal = None
            self.stopped = False
            self.resetting = True
            self.reset_failure = None
        try:
            self._reset(ep)
        except scensim_agent.Failed as e:
            with self._core:
                self.reset_failure = str(e)
                self.detail = str(e)
            raise
        finally:
            with self._core:
                self.resetting = False
            self.publish_state()

    def _reset(self, ep):
        self.wait_ready(float(self.cfg["ready_timeout"]))
        s = self.port.snapshot()
        if s.route in (ROUTE_SET, ROUTE_ARRIVED, ROUTE_CHANGING) or s.mode in (
                MODE_AUTONOMOUS, MODE_LOCAL, MODE_REMOTE):
            ok, message = self._clear(s)
            if not ok:
                self.log.warning(f"reset: previous route not cleared ({message}); "
                                 "re-localizing drops it")
        if ep.pose is None:
            raise scensim_agent.Failed("reset without a pose")
        self.relocalize(ep.pose)

    def on_goal(self, goal, waypoints, allow_goal_modification=False, segments=None):
        with self._core:
            failure = self.reset_failure
        if failure is not None:
            raise scensim_agent.Failed(f"no goal after a failed reset: {failure}")
        s = self.port.snapshot()
        phase = self.derived_phase(s)
        if phase in (P.UNAVAILABLE, P.INITIALIZING):
            raise scensim_agent.Failed(f"not ready for a goal: {phase}")
        with self._core:
            if (self.goal is not None and same_pose(self.goal["goal"], goal)
                    and phase in (P.PLANNING, P.READY, P.DRIVING)):
                self.publish_state()
                return  # the concealer's retry of a goal already being driven to
        self.set_route(goal, waypoints, allow_goal_modification, segments)
        with self._core:
            self.goal = {"goal": goal, "waypoints": list(waypoints), "segments": segments}
            self.stopped = False
            self.detail = ""
            self._last_engage = -math.inf
        self.log.info(f"goal set: ({goal['x']:.2f}, {goal['y']:.2f}); engaging once ready")
        self.publish_state()

    def on_clear_goal(self):
        with self._core:
            self.goal = None
        s = self.port.snapshot()
        if s.route != ROUTE_UNSET:
            ok, message = self._clear(s)
            if not ok:
                raise scensim_agent.Failed(message)
        self.publish_state()

    def on_stop(self):
        with self._core:
            self.stopped = True
        if self.port.snapshot().mode != MODE_STOP:
            ok, message = self.port.change_to_stop()
            if not ok:
                raise scensim_agent.Failed(message)
            self._wait_for(lambda s: s.mode == MODE_STOP)
        self.publish_state()

    def on_speed_limit(self, mps):
        if mps is None:
            return
        ok, message = self.port.set_velocity_limit(float(mps))
        if not ok:
            raise scensim_agent.Failed(message)

    def on_cooperate(self, module, command, uuid=None):
        if not self.port.snapshot().rtc:
            raise scensim_agent.Failed("this Autoware offers no RTC commands")
        ok, message = self.port.cooperate(module, command, uuid)
        if not ok:
            raise scensim_agent.Failed(message)

    def on_cooperate_auto(self, module, enable):
        if not self.port.snapshot().rtc:
            raise scensim_agent.Failed("this Autoware offers no RTC auto mode")
        ok, message = self.port.cooperate_auto(module, enable)
        if not ok:
            raise scensim_agent.Failed(message)

    def on_sensor_fault(self, fault_id, kind, sensor, duration_s, value=None):
        """A sensor or actuator fault for the vehicle side (scensim #198, #196), through the
        port's fault service; `value` the actuator fault's parameter (None: none)."""
        if not self.port.sensor_faults_offered:
            raise scensim_agent.Failed("the vehicle side serves no sensor faults "
                                       "(/scensim/vehicle/fault)")
        # a port written for #198 takes no value, and gets none when there is none
        return self.port.sensor_fault(fault_id, kind, sensor, duration_s,
                                      **({} if value is None else {"value": value}))

    def capabilities(self):
        """RTC only when this Autoware offers its services; sensor_fault only when the
        vehicle side serves faults."""
        caps = super().capabilities()
        if not self.port.snapshot().rtc:
            caps = [c for c in caps if c not in (P.COOPERATE, P.COOPERATE_AUTO)]
        if not self.port.sensor_faults_offered:
            caps = [c for c in caps if c != P.SENSOR_FAULT]
        return caps

    def close(self, timeout=1.0):
        """Stop the step thread (waiting up to ``timeout``), then the port."""
        self._closing.set()
        t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(timeout=timeout)
        self.port.close()

    # -- internals ------------------------------------------------------------------------
    def _clear(self, s):
        """Clear Autoware's route, stopping first: the routing API refuses it while
        autonomous."""
        if s.mode in (MODE_AUTONOMOUS, MODE_LOCAL, MODE_REMOTE):
            ok, message = self.port.change_to_stop()
            if not ok:
                return False, f"change_to_stop: {message}"
            self._wait_for(lambda s: s.mode == MODE_STOP)
        ok, message = self.port.clear_route()
        if not ok and self.port.snapshot().route != ROUTE_UNSET:
            return False, message
        self._wait_for(lambda s: s.route == ROUTE_UNSET)
        return True, ""

    def _run(self):
        while not self._closing.wait(self.cfg["step_period"]):
            try:
                self.step()
            except Exception as e:  # pragma: no cover - keep the loop alive
                self.log.warning(f"step failed: {e}")

    def step(self):
        """Engage a ready goal and report the state. A few times a second."""
        s = self.port.snapshot()
        with self._core:
            relocalizing = self.relocalization is not None
            want = self.goal is not None and not self.stopped
        if not relocalizing and want and self.derived_phase(s) == P.READY and \
                self.clock() - self._last_engage >= self.cfg["engage_retry"]:
            self._last_engage = self.clock()
            ok, message = self.engage()
            self.log.info("engaged" if ok else f"engage refused ({message}); retrying")
        self.publish_state()

    def _step_relocalization(self, r: Relocalization):
        c = self.cfg
        now = self.clock()
        s = self.port.snapshot()
        if r.stage == "scans":
            if s.scan_count != r.last_scan_count:
                if s.scan_stamp > r.before:
                    r.fresh_scans += s.scan_count - r.last_scan_count
                r.last_scan_count = s.scan_count
            if s.gnss_count != r.gnss_count:
                if s.gnss_stamp > r.gnss_before:
                    r.fresh_fixes += s.gnss_count - r.gnss_count
                r.gnss_count = s.gnss_count
            scans = r.fresh_scans >= c["scans_required"] or now - r.started >= c["scan_wait"]
            fixes = not c["gnss_required"] or r.fresh_fixes >= c["gnss_fixes_required"]
            if not fixes and now - r.started >= c["gnss_timeout"]:
                r.stage = "failed"
                r.failure = (f"no GNSS fix stamped after the reset in {c['gnss_timeout']:.0f} s "
                             f"({r.fresh_fixes} of {c['gnss_fixes_required']}; newest fix "
                             f"stamped {s.gnss_stamp:.2f}, the reset at {r.gnss_before:.2f}): "
                             "localization not initialized on a stale fix (scensim #368)")
                self.log.warning(r.failure)
                return
            if scans and fixes:
                if r.fresh_scans < c["scans_required"]:
                    self.log.info(f"only {r.fresh_scans} fresh scan(s) in "
                                  f"{c['scan_wait']:.0f} s; initializing localization anyway")
                r.stage, r.next_try = "initialize", now
        if r.stage == "initialize" and now >= r.next_try and r.align_pending:
            self._await_align(r, s, now)
            if r.stage != "initialize" or r.align_pending:
                return
        if r.stage == "initialize" and now >= r.next_try and not s.ready:
            # Not a refusal: the services are restarting (a healer restarting a hung
            # ADAPI container takes about half a minute). Wait for them, up to
            # ready_timeout, without spending an attempt.
            if r.unready_since is None:
                r.unready_since = now
                self.log.info("Autoware's services went away; waiting for them")
            if now - r.unready_since >= c["ready_timeout"]:
                r.stage = "failed"
                r.failure = (f"Autoware's services did not come back in "
                             f"{c['ready_timeout']:.0f} s")
                self.log.warning(r.failure)
                return
            r.next_try = now + c["initialize_retry"]
        if (r.stage == "initialize" and now >= r.next_try and s.localization == LOC_INITIALIZING
                and r.attempts == 0 and r.reinits == 0):  # before this reset's first call
            self._await_other(r, now)
            if r.stage != "initialize" or now < r.next_try:
                return
        if r.stage == "initialize" and now >= r.next_try:
            r.unready_since, r.other_since = None, None
            r.attempts += 1
            ok, message = self.port.initialize(s.scan_stamp or None)
            r.align_pending = not ok and NO_RESPONSE in (message or "")
            if ok:
                r.stage, r.deadline = "converge", self.clock() + c["converge_timeout"]
                # only an estimate newer than the call's return is this initialization's
                r.before = max(r.before, self.port.snapshot().pose_stamp)
            elif r.attempts >= c["initialize_attempts"]:
                r.stage = "failed"
                r.failure = f"localization initialize refused: {message}"
                self.log.warning(f"localization initialize refused {r.attempts} times: "
                                 f"{message}")
                return
            else:
                r.next_try = now + c["initialize_retry"]
        if r.stage == "converge":
            s = self.port.snapshot()
            if (s.localization == LOC_INITIALIZED and s.pose is not None
                    and s.pose_stamp > r.before):
                self._record_error(r, s)
                r.stage, r.verify_until = "verify", self.clock() + c["verify_window"]
                r.score_count0, r.score_above0 = s.score_count, s.score_above
            elif self.clock() >= r.deadline:
                where = ("no estimate" if s.pose is None else
                         f"last estimate at ({s.pose['x']:.2f}, {s.pose['y']:.2f})")
                self._reinitialize(r, s, f"localization was not INITIALIZED with a fresh "
                                         f"estimate in {c['converge_timeout']:.0f} s ({where})")
                return
        if r.stage == "verify":
            s = self.port.snapshot()
            scores = s.score_count - r.score_count0
            if s.score_above > r.score_above0 or (
                    scores == 0 and self.clock() >= r.verify_until):
                self.log.info(f"localized after "
                              f"{self.clock() - r.started:.1f} s"
                              + ("" if scores else " (no scan-matcher score)"))
                r.stage = "done"
            elif scores >= c["lost_scores"] or self.clock() >= r.verify_until:
                self._reinitialize(r, s, f"the scan matcher scored {scores} scan(s) at "
                                         f"{c['lost_score']:g} or below after localizing")

    def _await_align(self, r: Relocalization, s: Snapshot, now: float):
        """Issue 046: an initialize call that timed out is not cancelled; its align runs on
        in Autoware's pose_initializer, and another call would queue a second align behind
        it. Wait while localization reports INITIALIZING (up to `align_wait`); once it ends,
        an estimate at the reset pose means that align took it (converge from there), else
        call again."""
        c = self.cfg
        if s.localization == LOC_INITIALIZING:
            if r.align_since is None:
                r.align_since = now
                self.log.info("the timed-out initialize is still aligning; waiting for it "
                              "rather than queueing another")
            if now - r.align_since >= c["align_wait"]:
                r.stage = "failed"
                r.failure = (f"localization stayed INITIALIZING {c['align_wait']:.0f} s after "
                             "an initialize call timed out")
                self.log.warning(r.failure)
                return
            r.next_try = now + min(c["initialize_retry"], 0.5)
            return
        r.align_pending, r.align_since = False, None
        if (s.localization == LOC_INITIALIZED and s.pose is not None
                and s.pose_stamp > r.before):
            self.log.info("the timed-out initialize ended INITIALIZED after all")
            r.stage, r.deadline = "converge", now + c["converge_timeout"]

    def _await_other(self, r: Relocalization, now: float):
        """Issue 046: an initialization the agent did not start (the automatic initializer,
        which gnss_enabled runs once at stack start, before SSv2 places the car) is waited
        out, up to `align_wait`, so the agent's own call is the last and comes after the car
        is placed."""
        c = self.cfg
        if r.other_since is None:
            r.other_since = now
            self.log.info("an initialization the agent did not start is running; waiting for "
                          "it to end before initializing")
        if now - r.other_since >= c["align_wait"]:
            r.stage = "failed"
            r.failure = (f"localization stayed INITIALIZING {c['align_wait']:.0f} s in an "
                         "initialization the agent did not start")
            self.log.warning(r.failure)
            return
        r.next_try = now + min(c["initialize_retry"], 0.5)

    def _record_error(self, r: Relocalization, s: Snapshot):
        """The estimate against the reset pose, logged for the record as a judge would; the
        agent does not act on it (issue 195)."""
        yaw = math.remainder(yaw_of(s.pose) - yaw_of(r.pose), 2.0 * math.pi)
        d = math.hypot(s.pose["x"] - r.pose["x"], s.pose["y"] - r.pose["y"])
        score = "none" if s.score is None else f"{s.score:.3f}"
        self.log.info(f"initialized: the estimate is {d:.2f} m and yaw {yaw:+.4f} rad from the "
                      f"reset pose (NVTL {score}; for the record, not used)")

    def _reinitialize(self, r: Relocalization, s: Snapshot, why: str):
        """Initialize again, or fail once the repeats are spent."""
        c = self.cfg
        if r.reinits >= c["reinitialize_attempts"]:
            r.stage = "failed"
            r.failure = (f"{why}; gave up after {r.reinits + 1} initialization(s) "
                         f"(the reset at ({r.pose['x']:.2f}, {r.pose['y']:.2f}))")
            self.log.warning(r.failure)
            return
        r.reinits += 1
        self.log.warning(f"{why}; initializing again ({r.reinits} of "
                         f"{c['reinitialize_attempts']})")
        r.stage, r.attempts, r.next_try = "initialize", 0, self.clock()
        r.before = s.pose_stamp
