"""`simple_pilot`: a small autopilot on the vehicle interface, no Autoware (roadmap 070 D).

The SDK's reference for a non-Autoware autopilot, and the agent of the `simple` pilot kind. On
a goal it routes along the scenario's lanelet2 map from where the car is to the goal (through
the waypoints; simple_route.py) and drives the route: pure pursuit for the steering, a speed PID
for the acceleration, stopping at the goal. It drives through the vehicle interface every
vehicle bridge offers (acb on CARLA, aib on Isaac Sim), as Autoware's control would:

- `/control/command/control_cmd` (autoware_control_msgs/Control): the road wheels' angle, the
  acceleration and the target speed, `rate_hz` (30) times a second of simulation time;
- `/control/command/gear_cmd` (GearCommand): DRIVE, at the same rate;
- `/control/command/turn_indicators_cmd`, `/control/command/hazard_lights_cmd`: NO_COMMAND.

It localises from the car's own sensors, as a car with an RTK receiver does (issue 202): the
GNSS fix (`gnss_topic`, NavSatFix of the antenna, through the map's projector: gnss_projector),
the receiver's dual-antenna heading (`ins_topic`, GnssInsOrientationStamped) and the car's
velocity report (`/vehicle/status/velocity_status`: speed, lateral speed, heading rate), fused
in a small filter (pose_filter) at each input's own stamp; the antenna's mount comes from TF
(base_link <- `gnss_frame`). No ground truth: until the first fix and heading there is no pose,
and the pilot holds. Every vehicle bridge publishes these (acb on CARLA, aib on Isaac).

`pose_source: truth_debug` is a DEBUG pilot that drives on the car's TRUE pose instead:
`odom_topic`, nav_msgs/Odometry of base_link in the map frame (empty: acb's
`/carla/ground_truth/odom` on CARLA, aib's `/ground_truth/odom` on Isaac). It warns, names
itself `simple_pilot (truth_debug)`, and scensim marks its runs debug, never an evaluation.

It ignores traffic: no lights, no other vehicles, no pedestrians. It follows the lanes and the
speed limits and stops at the scenario's goal; for a car that obeys the road, use Autoware.
It does not yield to a pedestrian crossing its path, and drives through one at its speed
(issue 346). Only the optional `aeb_ttc` block (off by default) reacts to anything ahead: it
brakes on the time to collision from the car's lidar (aeb_ttc.py). Without that block the
pilot reads no sensor that could see a pedestrian.

    ros2 run scensim_agent simple_pilot --relay tcp://localhost:5560 --entity ego \\
        --config simple_pilot.yaml

Config (JSON or YAML, all optional):

    map_path: <map dir>            # the scenario's map (lanelet2_map.osm, map_projector_info.yaml)
    sim: carla                     # carla | isaac: picks odom_topic's default
    pose_source: sensors           # sensors | truth_debug (a debug pilot on the true pose)
    gnss_topic: /sensing/gnss/gnss_link/nav_sat_fix
    ins_topic: /autoware_orientation
    gnss_frame: gnss_link          # the antenna's TF frame
    odom_topic: ""                 # truth_debug only: the true pose; empty:
                                   # /carla/ground_truth/odom (carla), /ground_truth/odom (isaac)
    vehicle: tesla_model3          # the car: its spec (sim_vehicle_spec) gives the wheelbase
    spec: ""                       # a spec file instead of the vehicle's
    wheel_base: null               # m; over the spec's
    max_steer_angle: null          # rad, the road wheels'; over the spec's
    rate_hz: 30                    # control commands per simulated second (>= 20)
    max_speed_kmh: 50              # never faster, whatever the map says
    default_speed_limit_kmh: 30    # a lanelet with no speed limit lanelet2 knows
    lateral_accel: 2.0             # m/s^2 in curves: the curvature speed limit
    accel_max: 1.5                 # m/s^2
    decel: 2.0                     # m/s^2, planned (to the goal, into curves, at a stop)
    brake_max: 5.0                 # m/s^2, the most it ever asks for
    kp: 0.8                        # speed PID, (m/s^2) per (m/s)
    ki: 0.15
    lookahead_min: 3.5             # m; pure pursuit's lookahead is min + time * speed
    lookahead_time: 0.6            # s
    lookahead_max: 20.0            # m
    arrive_tolerance: 1.0          # m from the goal, and below 0.3 m/s: ARRIVED
    pose_timeout: 45.0             # s at a reset to wait for the first pose
    route: auto                    # lanelet (needs map_path) | direct (straight lines through
                                   # the points) | auto: lanelet, direct in the fake world
                                   # without a map
    world: ros                     # fake: a kinematic car and no ROS (scensim-agent check, tests)
    pose_log: ""                   # a JSONL file of the pose it drives on, each tick: {t, x, y,
                                   # yaw, v} (an acceptance's record; empty: none)
    gnss_seed: null                # fake: the fake receiver's noise seed
    fake_gnss: true                # fake: the fake receiver on
    fake_realtime: true            # the fake car ticks itself (false: the caller advances it)
    lockstep: false                # true: one command per frame, on that frame's inputs,
                                   # stamped with the frame's stamp, acb's velocity report
                                   # naming the frame, whatever the pose source (#201; acb
                                   # applies it before answering the tick gate); rate_hz is
                                   # refused with it, the rate is the frame rate
    lockstep_input_wait_ms: 300    # how long a frame waits for its pose and lidar
    lockstep_log: ""               # one JSON line per command in lockstep, empty for none

Phases: IDLE after a reset, DRIVING once a goal has a route, ARRIVED at the goal, STOPPED on
stop, IDLE on clear_goal. A goal with no route (off the map, unreachable) fails the command
with the reason.
"""

import json
import math
import sys
import threading
import time
from dataclasses import dataclass

import scensim_agent
from scensim_agent import protocol as P
from scensim_agent.closing import JOIN_TIMEOUT, close_in_order, spin_steps, start_spinner

from .simple_route import Path, RouteError, Router

DEFAULTS = {
    "map_path": "",
    "sim": "carla",
    "pose_source": "sensors",   # issue 202: sensors | truth_debug
    "odom_topic": "",
    "gnss_topic": "/sensing/gnss/gnss_link/nav_sat_fix",
    "ins_topic": "/autoware_orientation",
    "gnss_frame": "gnss_link",
    "gnss_seed": None,          # the fake receiver's noise seed (world: fake)
    "fake_gnss": True,          # the fake world's receiver on (false: no fix ever)
    "pose_log": "",             # a JSONL file: the pose the pilot drives on, each tick
    "vehicle": "tesla_model3",
    "spec": "",
    "wheel_base": None,
    "max_steer_angle": None,
    "rate_hz": 30.0,
    "max_speed_kmh": 50.0,
    "default_speed_limit_kmh": 30.0,
    "aeb_ttc": None,   # 092 E1b row 2: {source, target_speed, ...}; see aeb_ttc.py
    "lateral_accel": 2.0,
    "accel_max": 1.5,
    "decel": 2.0,
    "brake_max": 5.0,
    "kp": 0.8,
    "ki": 0.15,
    "lookahead_min": 3.5,
    "lookahead_time": 0.6,
    "lookahead_max": 20.0,
    "arrive_tolerance": 1.0,
    "pose_timeout": 45.0,
    "route": "auto",
    "world": "ros",
    "fake_realtime": True,
    "use_sim_time": True,
    "lockstep": False,
    "lockstep_input_wait_ms": 300.0,
    "lockstep_log": "",
}
ODOM_TOPICS = {"carla": "/carla/ground_truth/odom", "isaac": "/ground_truth/odom"}
POSE_SOURCES = ("sensors", "truth_debug")
# the fake world's receiver: the bridges' RTK-like defaults (issue-doc 195 A9, L1b) and the
# Model 3's antenna (gnss_link 0.797 m ahead of base_link, 1.80 m up)
FAKE_GNSS_SIGMA = 0.02
FAKE_HEADING_SIGMA = math.radians(0.2)
FAKE_LEVER = (0.797, 0.0, 1.80)
FIX_VARIANCE_UNKNOWN = 0.02 ** 2   # m^2: a fix without a covariance (the receiver's noise off)
# the Tesla Model 3's, when no spec can be read
FALLBACK_WHEEL_BASE = 3.005
FALLBACK_MAX_STEER = 0.70
HOLD_DECEL = 1.5  # m/s^2 asked for while holding still
POSE_STALE = 0.5  # s of sim time: an older pose is not driven on
FEEDFORWARD_TIME = 1.0  # s: how far ahead along the speed profile the feedforward looks
POSE_PERIOD = 0.2  # s between pose reports
SETTLE_DISTANCE = 3.0  # m: at a reset, the pose counts as the scenario's within this
# #323: the scenario's speed limit is a bound, never a target: SSv2's out-of-range job allows
# the ego 0.01 m/s over its maxSpeed. The pilot drives at the limit less SPEED_MARGIN and, near
# it, asks for no more than closes the gap in LIMIT_LAND_TIME, longer than the acceleration's
# lag, so the speed lands on the cap without overshooting it.
SPEED_MARGIN = 0.1  # m/s below the scenario's limit
LIMIT_LAND_TIME = 1.0  # s


# --- the car -------------------------------------------------------------------------------

def spec_geometry(cfg):
    """The car's spec `geometry` block (sim_vehicle_spec), {} when it cannot be read."""
    path = cfg.get("spec") or ""
    if not path and cfg.get("vehicle"):
        try:
            from ament_index_python.packages import get_package_share_directory
            path = f"{get_package_share_directory('sim_vehicle_spec')}/vehicles/{cfg['vehicle']}.yaml"
        except Exception:  # noqa: BLE001 -- no ROS environment, or not installed
            path = ""
    if not path:
        return {}
    try:
        import yaml
        with open(path) as f:
            return (yaml.safe_load(f) or {}).get("geometry") or {}
    except OSError:
        return {}


def vehicle_geometry(cfg, log=None):
    """(wheel_base, max_steer_angle, spec_hash) from the config's overrides, else the car's
    spec (sim_vehicle_spec's vehicles/<vehicle>.yaml, or `spec`), else the Tesla's."""
    wheel_base, max_steer, spec_hash = None, None, ""
    path = cfg.get("spec") or ""
    if not path and cfg.get("vehicle"):
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory("sim_vehicle_spec")
            path = f"{share}/vehicles/{cfg['vehicle']}.yaml"
        except Exception:  # noqa: BLE001 -- no ROS environment, or not installed
            path = ""
    if path:
        try:
            import yaml
            with open(path) as f:
                doc = yaml.safe_load(f) or {}
            geometry = doc.get("geometry") or {}
            wheel_base = geometry.get("wheel_base")
            max_steer = geometry.get("max_steer_angle")
            try:
                from sim_vehicle_spec import spec as specmod
                spec_hash = specmod.spec_hash(specmod.load(path))
            except Exception:  # noqa: BLE001 -- the hash is optional
                spec_hash = ""
        except OSError as e:
            if log:
                log.warning(f"spec {path}: {e}; the Tesla Model 3's geometry")
    if cfg.get("wheel_base") is not None:
        wheel_base = cfg["wheel_base"]
    if cfg.get("max_steer_angle") is not None:
        max_steer = cfg["max_steer_angle"]
    return (float(wheel_base or FALLBACK_WHEEL_BASE), float(max_steer or FALLBACK_MAX_STEER),
            spec_hash)


@dataclass
class Command:
    steer: float = 0.0  # rad, the road wheels'
    accel: float = 0.0  # m/s^2
    velocity: float = 0.0  # m/s, the speed it is heading for
    arrived: bool = False


# --- the controller ------------------------------------------------------------------------

class Controller:
    """Pure pursuit and a speed PID along one `Path`; no ROS, no clock of its own."""

    def __init__(self, cfg, wheel_base, max_steer):
        self.cfg = cfg
        self.L = wheel_base
        self.max_steer = max_steer
        self.path = None
        self.s = 0.0
        self.limit = None  # m/s, the scenario's; None: none
        self.integral = 0.0
        self.last_steer = 0.0

    def set_path(self, path):
        self.path = path
        self.s = 0.0
        self.integral = 0.0

    def clear(self):
        self.path = None
        self.integral = 0.0

    def hold(self, v):
        """Brake to a stop and stay."""
        self.integral = 0.0
        if v > 0.3:
            return Command(self.last_steer, -float(self.cfg["decel"]) * 1.5, 0.0)
        return Command(self.last_steer, -HOLD_DECEL, 0.0)

    def keep(self, v):
        """Keep the speed: no acceleration at v (lockstep, a goal waiting for its frame)."""
        self.integral = 0.0
        return Command(self.last_steer, 0.0, v)

    def limit_cap(self):
        """The speed the scenario's limit lets the pilot drive at: the limit less the margin."""
        return max(self.limit - SPEED_MARGIN, 0.0)

    def target_speed(self, s, v):
        """The speed to drive at s: the map's limit, the scenario's, the config's maximum, each
        curve ahead and the goal, each reachable at `decel`."""
        c, path = self.cfg, self.path
        cap = float(c["max_speed_kmh"]) / 3.6
        if self.limit is not None:
            cap = min(cap, self.limit_cap())
        decel, lat = float(c["decel"]), float(c["lateral_accel"])
        ref = min(cap, path.limit[path.index(s)])
        horizon = s + cap * cap / (2.0 * decel) + 5.0
        i = path.index(s)
        while i < len(path.s) and path.s[i] <= horizon:
            if path.s[i] > path.end:
                break
            vi = min(path.limit[i], cap)
            k = abs(path.curvature[i])
            if k > 1e-4:
                vi = min(vi, math.sqrt(lat / k))
            ref = min(ref, math.sqrt(vi * vi + 2.0 * decel * max(path.s[i] - s, 0.0)))
            i += 1
        remaining = max(path.end - s, 0.0)
        return min(ref, math.sqrt(2.0 * decel * remaining))

    def step(self, x, y, yaw, v, dt):
        """The command for a car at (x, y, yaw) at speed v, dt after the last step."""
        path, c = self.path, self.cfg
        if path is None:
            return self.hold(v)
        i = path.index(self.s)
        lo, hi = max(i - 3, 0), min(i + 40, len(path.s) - 1)
        self.s = max(self.s - 1.0, path.locate(x, y, lo, hi))
        remaining = path.end - self.s
        tol = float(c["arrive_tolerance"])
        if remaining <= tol and v < 0.3:
            self.last_steer = self.steer(x, y, yaw, v)
            return Command(self.last_steer, -HOLD_DECEL, 0.0, arrived=True)

        ref = 0.0 if remaining <= tol else self.target_speed(self.s, v)
        # feedforward: the acceleration the speed profile itself asks for here (slowing for a
        # curve or the goal), so the PID only corrects; without it the car lags the profile
        ds = max(v * FEEDFORWARD_TIME, 1.0)
        ahead = 0.0 if remaining - ds <= tol else self.target_speed(self.s + ds, v)
        feedforward = min((ahead * ahead - ref * ref) / (2.0 * ds), 0.0)
        err = ref - v
        self.integral = max(-2.0, min(2.0, self.integral + err * dt))
        accel = feedforward + float(c["kp"]) * err + float(c["ki"]) * self.integral
        decel = float(c["decel"])
        if remaining <= v * v / (2.0 * decel) + 1.0:  # the stop: brake for it, never pass it
            accel = min(accel, -v * v / (2.0 * max(remaining, 0.2)))
        landing = False
        if self.limit is not None:  # land on the limit's cap, never past it (#323)
            land = (self.limit_cap() - v) / LIMIT_LAND_TIME
            if accel > land:
                accel, landing = land, True
        accel = max(-float(c["brake_max"]), min(float(c["accel_max"]), accel))
        if landing or accel >= float(c["accel_max"]) or accel <= -float(c["brake_max"]):
            self.integral -= err * dt  # anti-windup: no integration at the limits
        self.last_steer = self.steer(x, y, yaw, v)
        return Command(self.last_steer, accel, ref)

    def steer(self, x, y, yaw, v):
        """Pure pursuit from the rear axle (base_link) to the path point a lookahead ahead."""
        c = self.cfg
        ld = max(float(c["lookahead_min"]),
                 min(float(c["lookahead_max"]),
                     float(c["lookahead_min"]) + float(c["lookahead_time"]) * max(v, 0.0)))
        tx, ty = self.path.point(self.s + ld)
        dx, dy = tx - x, ty - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        d = math.hypot(lx, ly)
        if d < 1e-3:
            return 0.0
        alpha = math.atan2(ly, lx)
        delta = math.atan2(2.0 * self.L * math.sin(alpha), d)
        return max(-self.max_steer, min(self.max_steer, delta))


# --- the world: ROS, or a fake car -----------------------------------------------------------

def yaw_of(q):
    """Yaw of a quaternion (x, y, z, w)."""
    qx, qy, qz, qw = q
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def pose_dict(x, y, z, yaw):
    return {"x": x, "y": y, "z": z, "qx": 0.0, "qy": 0.0,
            "qz": math.sin(yaw / 2.0), "qw": math.cos(yaw / 2.0)}


@dataclass
class State:
    x: float
    y: float
    z: float
    yaw: float
    v: float
    stamp: float  # s, the world's clock


class FakeWorld:
    """A kinematic bicycle (rear axle) with a lag on the acceleration and the steering, ticked
    on a thread: what `scensim-agent check` and the tests drive. No ROS."""

    TICK = 0.05

    def __init__(self, cfg, wheel_base, log, realtime=True):
        import random
        from .gnss_projector import CARLA_DEFAULT
        from .pose_filter import PoseFilter
        self.L = wheel_base
        self.log = log
        self.pose_source = cfg.get("pose_source", "sensors")
        self.gnss_on = bool(cfg.get("fake_gnss", True))
        seed = cfg.get("gnss_seed")
        self._rng = random.Random(seed)
        self._projector = CARLA_DEFAULT
        self.filter = PoseFilter(lever=FAKE_LEVER)
        self._ticks = 0
        self.x = self.y = self.z = self.yaw = 0.0
        self.v = 0.0
        self.accel = 0.0
        self.steer = 0.0
        self.command = Command()
        self.t = 0.0
        self.commands = 0
        self.on_tick = None
        self.obstacles = []   # (x, y, z) in the map frame: the fake lidar's returns (aeb_ttc)
        self._stop = threading.Event()
        if realtime:
            threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop.wait(self.TICK):
            self.advance(self.TICK)

    def advance(self, dt):
        """Move the car by dt, then let the pilot command it."""
        c = self.command
        self.accel += (c.accel - self.accel) * min(dt / 0.2, 1.0)
        self.steer += (c.steer - self.steer) * min(dt / 0.1, 1.0)
        self.v = max(0.0, self.v + self.accel * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        yaw_rate = self.v / self.L * math.tan(self.steer)
        self.yaw += yaw_rate * dt
        self.t += dt
        self._ticks += 1
        self.filter.velocity(self.t, self.v, 0.0, yaw_rate)
        if self._ticks % 2 == 1:   # the receiver at 10 Hz
            self._receive()
        if self.on_tick:
            self.on_tick(self.t)

    def _receive(self):
        """The fake receiver: the antenna's fix (through CARLA's projector and back, as a
        bridge's fix and the pilot's projection) and the dual-antenna heading, both noisy."""
        if not self.gnss_on:
            return
        lx, ly, lz = FAKE_LEVER
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ax = self.x + c * lx - s * ly + self._rng.gauss(0.0, FAKE_GNSS_SIGMA)
        ay = self.y + s * lx + c * ly + self._rng.gauss(0.0, FAKE_GNSS_SIGMA)
        lat, lon, alt = self._projector.from_map(ax, ay, self.z + lz)
        x, y, z = self._projector.to_map(lat, lon, alt)
        yaw = self.yaw + self._rng.gauss(0.0, FAKE_HEADING_SIGMA)
        self.filter.heading(self.t, yaw, FAKE_HEADING_SIGMA ** 2)
        self.filter.fix(self.t, x, y, z, FAKE_GNSS_SIGMA ** 2)

    def place(self, pose):
        self.x, self.y, self.z = pose["x"], pose["y"], pose["z"]
        self.yaw = yaw_of((pose["qx"], pose["qy"], pose["qz"], pose["qw"]))
        self.v = self.accel = 0.0
        self.filter.reset()
        self._receive()   # the receiver sees the car where it was put

    def truth(self):
        """The car's true state: the tests' judge, never the pilot's input (issue 202)."""
        return State(self.x, self.y, self.z, self.yaw, self.v, self.t)

    def state(self):
        if self.pose_source == "truth_debug":
            return self.truth()
        e = self.filter.estimate(self.t)
        return None if e is None else State(e.x, e.y, e.z, e.yaw, self.v, self.t)

    def aeb_ttc(self, aeb, st):
        """aeb_ttc's (ttc, gap) from the fake obstacles, moved into base_link (both sources)."""
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        pts = [((x - st.x) * c + (y - st.y) * s, -(x - st.x) * s + (y - st.y) * c, z)
               for x, y, z in self.obstacles]
        return aeb.lidar_ttc(pts, self.t, (st.x, st.y, st.yaw), st.v)

    def now(self):
        return self.t

    def publish(self, cmd):
        self.command = cmd
        self.commands += 1

    def close(self):
        self._stop.set()


class FrameTrigger:
    """Lockstep's clock (scensim #201): a new stamp on acb's velocity report names a frame
    (acb publishes it once per frame, stamped with the frame, whatever the pose comes from);
    the frame is computed once, when every other input named in `inputs` (the pose, a
    lidar) carries a stamp at least the frame's, or when `wait_s` has run out, the late ones
    then named as misses. Stamps are integer nanoseconds, the header's, never a float."""

    CLOCK = "velocity"

    def __init__(self, inputs, wait_s, clock=time.monotonic):
        self.inputs = tuple(inputs)
        self.wait_s = float(wait_s)
        self.clock = clock
        self._latest = {}
        self._done = None
        self._cv = threading.Condition()

    def seen(self, name, stamp_ns):
        with self._cv:
            if stamp_ns > self._latest.get(name, -1):
                self._latest[name] = stamp_ns
                self._cv.notify_all()

    def latest(self, name):
        with self._cv:
            return self._latest.get(name)

    def _new_frame(self):
        k = self._latest.get(self.CLOCK)
        return k is not None and (self._done is None or k > self._done)

    def next_frame(self, timeout=None):
        """(frame stamp, late inputs), or None when no new frame came within `timeout`."""
        with self._cv:
            if not self._cv.wait_for(self._new_frame, timeout=timeout):
                return None
            k = self._latest[self.CLOCK]
            deadline = self.clock() + self.wait_s

            def ready():
                return all(self._latest.get(n, -1) >= k for n in self.inputs)
            while not ready():
                left = deadline - self.clock()
                if left <= 0:
                    break
                self._cv.wait(left)
            self._done = k
            return k, [n for n in self.inputs if self._latest.get(n, -1) < k]


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class RosWorld:
    """The vehicle interface in the pilot's ROS domain: the pose and speed in, Autoware's
    control commands out, on a sim-time timer."""

    def __init__(self, cfg, entity, log, aeb=None):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from autoware_control_msgs.msg import Control
        from autoware_vehicle_msgs.msg import (GearCommand, HazardLightsCommand,
                                               TurnIndicatorsCommand, VelocityReport)
        from nav_msgs.msg import Odometry

        self.log = log
        self.on_tick = None
        self.m = {"Control": Control, "GearCommand": GearCommand,
                  "HazardLightsCommand": HazardLightsCommand,
                  "TurnIndicatorsCommand": TurnIndicatorsCommand}
        # the context is ours to end only when we start it (scensim #401)
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # issue 156
        name = "simple_pilot" if entity == "ego" else f"simple_pilot_{entity}"
        self.node = rclpy.create_node(name, parameter_overrides=[
            Parameter("use_sim_time", value=bool(cfg["use_sim_time"]))])
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.pose_source = cfg["pose_source"]
        self._lock = threading.Lock()
        self._odom = None  # (x, y, z, yaw, speed from the twist, stamp)
        self._speed = None  # (longitudinal velocity, stamp)
        self._warned = set()
        n = self.node
        if self.pose_source == "truth_debug":
            self.topic = cfg["odom_topic"] or ODOM_TOPICS.get(cfg["sim"], ODOM_TOPICS["carla"])
            n.create_subscription(Odometry, self.topic, self._on_odom, reliable)
            pose_from = self.topic
        else:
            self._sensors(cfg, n)
            pose_from = (f"the car's sensors ({cfg['gnss_topic']}, {cfg['ins_topic']}, "
                         f"/vehicle/status/velocity_status; the map's {self.projector.kind} "
                         f"projector)")
        n.create_subscription(VelocityReport, "/vehicle/status/velocity_status",
                              self._on_velocity, reliable)
        self.pub = {
            "control": n.create_publisher(Control, "/control/command/control_cmd", reliable),
            "gear": n.create_publisher(GearCommand, "/control/command/gear_cmd", reliable),
            "turn": n.create_publisher(TurnIndicatorsCommand,
                                       "/control/command/turn_indicators_cmd", reliable),
            "hazard": n.create_publisher(HazardLightsCommand,
                                         "/control/command/hazard_lights_cmd", reliable),
        }
        rate = max(float(cfg["rate_hz"]), 20.0)
        self.period = 1.0 / rate   # s between control commands (at most 50 ms)
        # lockstep (scensim #201): one command per frame, on the frame's inputs, instead of
        # the timer; the frame thread starts with the executor's
        self.trigger = None
        self.frame_errors = 0    # lockstep: frames whose computation raised (logged at ERROR)
        self.frame = None        # lockstep: (the frame's stamp in ns, its late inputs)
        self.log_fields = {}     # lockstep: the agent's state for this command's log line
        self._lock_log = None
        if cfg.get("lockstep"):
            inputs = ["pose"] + (["lidar"] if aeb is not None and aeb.source == "lidar"
                                     else [])
            self.trigger = FrameTrigger(inputs, float(cfg["lockstep_input_wait_ms"]) / 1e3)
            if cfg.get("lockstep_log"):
                self._lock_log = open(cfg["lockstep_log"], "a", buffering=1)
        else:
            n.create_timer(self.period, self._timer)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(n)
        self.entity = entity
        self._cloud = None   # aeb_ttc lidar: ([N, 3] in base_link, stamp)
        self._truth = {"boxes": {}, "poses": {}, "stamp": None}
        if aeb is not None and aeb.source == "lidar":
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import PointCloud2
            from tf2_ros import Buffer, TransformListener
            if not hasattr(self, "_tf"):
                self._tf = Buffer()
                self._tf_listener = TransformListener(self._tf, n)
            self._mounts = {}
            n.create_subscription(PointCloud2, aeb.lidar_topic, self._on_cloud,
                                  qos_profile_sensor_data)
            log.info(f"{aeb.label}: obstacles from {aeb.lidar_topic}, moved into base_link")
        elif aeb is not None:
            self._truth_node(aeb, cfg, log)
        self._spinner = start_spinner(self._executor)
        self._stopping = threading.Event()
        self._frame_thread = None
        if self.trigger is not None:
            self._frame_thread = threading.Thread(target=self._frames, daemon=True)
            self._frame_thread.start()
            log.info(f"pose from {pose_from}; lockstep: one command per frame named by acb's "
                     f"velocity report, on its {', '.join(self.trigger.inputs)}, stamped "
                     f"with the frame's stamp (waiting up to {self.trigger.wait_s * 1e3:.0f} ms; "
                     "scensim #201)")
        else:
            log.info(f"pose from {pose_from}; commands at {rate:.0f} Hz of "
                     f"{'simulation' if cfg['use_sim_time'] else 'wall'} time")

    def _frames(self):
        """Lockstep: each new frame, once, when its inputs are in. A frame that raises is
        logged and counted (`frame_errors`), and the next frame is computed: a dead thread
        would leave acb missing every frame with nothing in the log."""
        while not self._stopping.is_set():
            r = self.trigger.next_frame(timeout=0.5)
            if r is None:
                continue
            self.frame = r
            if r[1]:
                self._warn_once(f"late-{','.join(r[1])}",
                                f"lockstep: frame {r[0]}: {', '.join(r[1])} not in within "
                                f"{self.trigger.wait_s * 1e3:.0f} ms; computed on the newest "
                                "(logged per frame)")
            try:
                if self.on_tick:
                    self.on_tick(r[0] * 1e-9)
            except Exception as e:  # noqa: BLE001 -- any error: logged, counted, next frame
                self.frame_errors += 1
                self.log.error(f"lockstep: frame {r[0]} failed ({self.frame_errors} so far): "
                               f"{type(e).__name__}: {e}")

    @staticmethod
    def _seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def _on_odom(self, msg):
        if self.trigger is not None:
            self.trigger.seen("pose", _stamp_ns(msg.header.stamp))
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        tw = msg.twist.twist.linear
        with self._lock:
            self._odom = (p.x, p.y, p.z, yaw_of((q.x, q.y, q.z, q.w)),
                          math.hypot(tw.x, tw.y), self.now())

    def _on_velocity(self, msg):
        if self.trigger is not None:
            self.trigger.seen("velocity", _stamp_ns(msg.header.stamp))
        with self._lock:
            self._speed = (float(msg.longitudinal_velocity), self.now())
            if self.filter is not None:
                self.filter.velocity_ns(_stamp_ns(msg.header.stamp),
                                        float(msg.longitudinal_velocity),
                                        float(msg.lateral_velocity), float(msg.heading_rate))
        if self.filter is not None and self.trigger is not None:
            # on its sensors the pose of frame k is the filter's with k's velocity report in
            # (#201's lockstep waits for it; truth_debug's comes in _on_odom)
            self.trigger.seen("pose", _stamp_ns(msg.header.stamp))

    # -- the pose from the car's sensors (issue 202) ----------------------------------------
    filter = None

    def _sensors(self, cfg, n):
        """The GNSS fix, the receiver's heading and (in _on_velocity) the velocity report into
        the pose filter; gnss_link's mount from TF."""
        from autoware_sensing_msgs.msg import GnssInsOrientationStamped
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import NavSatFix
        from tf2_ros import Buffer, TransformListener
        from .gnss_projector import Projector
        from .pose_filter import PoseFilter
        self.projector = Projector.from_map_dir(cfg["map_path"])
        self.filter = PoseFilter()
        self.gnss_frame = cfg["gnss_frame"]
        self._lever = None
        if not hasattr(self, "_tf"):
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, n)
        self.topic = cfg["gnss_topic"]
        n.create_subscription(NavSatFix, cfg["gnss_topic"], self._on_fix,
                              qos_profile_sensor_data)
        n.create_subscription(GnssInsOrientationStamped, cfg["ins_topic"], self._on_ins,
                              qos_profile_sensor_data)

    def _gnss_lever(self):
        """base_link -> gnss_link (TF, static), once; None until it is published."""
        if self._lever is None:
            import rclpy.time
            try:
                t = self._tf.lookup_transform("base_link", self.gnss_frame, rclpy.time.Time())
            except Exception as e:  # noqa: BLE001 -- not published yet
                self._warn_once("tf-gnss", f"no transform base_link <- {self.gnss_frame} yet "
                                           f"({type(e).__name__}): no pose until there is")
                return None
            tr, q = t.transform.translation, t.transform.rotation
            self._lever = (tr.x, tr.y, tr.z)
            self.filter.set_lever(self._lever, yaw_of((q.x, q.y, q.z, q.w)))
            self.log.info(f"GNSS antenna {self.gnss_frame} at ({tr.x:.3f}, {tr.y:.3f}, "
                          f"{tr.z:.3f}) m from base_link")
        return self._lever

    def _on_fix(self, msg):
        if msg.status.status < 0:   # NO_FIX
            return
        if self._gnss_lever() is None:
            return
        x, y, z = self.projector.to_map(msg.latitude, msg.longitude, msg.altitude)
        c = msg.position_covariance
        var = (max(c[0], c[4]) if msg.position_covariance_type != 0 and max(c[0], c[4]) > 0
               else FIX_VARIANCE_UNKNOWN)
        with self._lock:
            self.filter.fix_ns(_stamp_ns(msg.header.stamp), x, y, z, var)

    def _on_ins(self, msg):
        o = msg.orientation
        q = o.orientation
        sd = float(o.rmse_rotation_z)
        with self._lock:
            self.filter.heading_ns(_stamp_ns(msg.header.stamp), yaw_of((q.x, q.y, q.z, q.w)),
                                   sd * sd if sd > 0 else 1e-10)

    def forget_pose(self):
        """A new episode: the pose starts again from the next fix and heading."""
        if self.filter is not None:
            with self._lock:
                self.filter.reset()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # -- aeb_ttc's sources (092 E1b row 2) ----------------------------------------------------
    def _warn_once(self, key, msg):
        if key not in self._warned:
            self._warned.add(key)
            self.log.warning(msg)

    def _mount(self, frame):
        """TF's base_link <- frame (static: the lidar's mount), cached; None until known."""
        if frame in self._mounts:
            return self._mounts[frame]
        import rclpy.time
        try:
            t = self._tf.lookup_transform("base_link", frame, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001 -- not published yet
            self._warn_once(f"tf-{frame}", f"aeb_ttc lidar: no transform base_link <- {frame} "
                                           f"yet ({type(e).__name__}): the cloud is not used")
            return None
        tr, q = t.transform.translation, t.transform.rotation
        self._mounts[frame] = ((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
        return self._mounts[frame]

    def _on_cloud(self, msg):
        # a raise here would end the executor's spin, the odometry's with it: log, drop the cloud
        try:
            self._take_cloud(msg)
        except Exception as e:  # noqa: BLE001
            self._warn_once(f"cloud-{type(e).__name__}",
                            f"aeb_ttc lidar: a cloud could not be read ({type(e).__name__}: {e});"
                            f" such clouds are dropped")

    def _take_cloud(self, msg):
        from . import aeb_ttc
        pts = aeb_ttc.cloud_xyz(msg)
        frame = msg.header.frame_id
        if frame != "base_link":
            mount = self._mount(frame)
            if mount is None:
                return
            pts = aeb_ttc.to_base_link(pts, *mount)
        with self._lock:
            self._cloud = (pts, self.now())
        if self.trigger is not None:
            self.trigger.seen("lidar", _stamp_ns(msg.header.stamp))

    def _truth_node(self, aeb, cfg, log):
        """truth_debug: the scenario domain's truth stream, on a second context (the pilot's
        node is in the ego domain). A debug source: the walker's true box, not perception."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from scensim_interfaces.msg import TruthEntities, TruthFrame
        dom = aeb.truth_domain
        if dom is None:
            raise ValueError("aeb_ttc truth_debug: no truth_domain (scensim gives a truth_debug "
                             "simple pilot the scenario domain; by hand, truth_domain:=)")
        ctx = rclpy.Context()
        rclpy.init(context=ctx, domain_id=int(dom),
                   signal_handler_options=SignalHandlerOptions.NO)   # issue 156
        tn = rclpy.create_node(f"aeb_ttc_truth_{self.entity}", context=ctx)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tn.create_subscription(TruthEntities, "/scensim/truth/entities", self._on_entities,
                               latched)
        tn.create_subscription(TruthFrame, "/scensim/truth",
                               self._on_frame, QoSProfile(depth=5,
                                                          reliability=ReliabilityPolicy.RELIABLE))
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(tn)
        self._truth_ctx = (ctx, tn, ex, start_spinner(ex))
        log.warning(f"{aeb.label}: a DEBUG pilot: the walker's box from the truth stream in "
                    f"domain {dom}, not from perception")

    def _on_entities(self, msg):
        boxes = {e.name: (float(e.declared_center[0]), float(e.declared_dimensions[0]),
                          float(e.declared_dimensions[1])) for e in msg.entities}
        with self._lock:
            self._truth["boxes"] = boxes

    def _on_frame(self, msg):
        poses = {}
        for i, name in enumerate(msg.names):
            if i < len(msg.present) and msg.present[i]:
                p = msg.poses[6 * i:6 * i + 6]
                poses[name] = (p[0], p[1], p[5])
        with self._lock:
            self._truth["poses"], self._truth["stamp"] = poses, self.now()

    def aeb_ttc(self, aeb, st):
        """aeb_ttc's (ttc, gap) from its source: inf when the source has nothing fresh."""
        from . import aeb_ttc
        with self._lock:
            cloud, truth = self._cloud, dict(self._truth)
        now = self.now()
        if aeb.source == "lidar":
            if cloud is None or now - cloud[1] > 0.5:
                self._warn_once("stale", "aeb_ttc lidar: no cloud in the last 0.5 s")
                return math.inf, None
            return aeb.lidar_ttc(cloud[0], cloud[1], (st.x, st.y, st.yaw), st.v)
        if truth["stamp"] is None or now - truth["stamp"] > 0.5:
            self._warn_once("stale-truth", "aeb_ttc truth_debug: no truth frame in the last 0.5 s")
            return math.inf, None
        return aeb_ttc.truth_ttc(truth["boxes"], truth["poses"], self.entity, aeb.walker,
                                 st.v), None

    def state(self):
        if self.filter is not None:
            frame = getattr(self, "frame", None) if getattr(self, "trigger", None) else None
            if frame is not None:
                # lockstep (#218): the frame's pose, at its stamp, on the receiver stamped
                # before it, not /clock's, which may still be the previous frame's
                now = frame[0] * 1e-9
                with self._lock:
                    e = self.filter.estimate_frame_ns(frame[0])
                self.folded_ns = {} if e is None else {"gnss": e.fix_stamp_ns,
                                                       "ins": e.heading_stamp_ns}
            else:
                now = self.now()
                with self._lock:
                    e = self.filter.estimate(now)
            return None if e is None else State(e.x, e.y, e.z, e.yaw, e.v, now)
        with self._lock:
            odom, speed = self._odom, self._speed
        if odom is None:
            return None
        x, y, z, yaw, v_twist, stamp = odom
        v = speed[0] if speed is not None and abs(speed[1] - stamp) < 1.0 else v_twist
        return State(x, y, z, yaw, v, stamp)

    def _timer(self):
        if self.on_tick:
            self.on_tick(self.now())

    def place(self, pose):
        """Nothing: the bridge placed the car."""

    def publish(self, cmd):
        m = self.m
        stamp = self.node.get_clock().now().to_msg()
        if self.trigger is not None and self.frame is not None:
            # the frame's own stamp, the velocity report's to the nanosecond: acb matches it
            # exactly
            from builtin_interfaces.msg import Time
            k = self.frame[0]
            stamp = Time(sec=k // 1_000_000_000, nanosec=k % 1_000_000_000)
            if self._lock_log is not None:
                import json
                t = self.trigger
                self._lock_log.write(json.dumps({
                    "frame_ns": k, "late": self.frame[1],
                    "inputs_ns": {**{n: t.latest(n) for n in (t.CLOCK, *t.inputs)},
                                  # on its sensors: the fix and heading the pose folded in
                                  **getattr(self, "folded_ns", {})},
                    # inputs older than the filter's history, dropped (#218: would show here)
                    **({"filter_dropped": self.filter.dropped}
                       if getattr(self, "filter", None) is not None else {}),
                    "steer": cmd.steer, "accel": cmd.accel, "velocity": cmd.velocity,
                    **self.log_fields}) + "\n")
        c = m["Control"]()
        c.stamp = c.control_time = stamp
        c.lateral.stamp = c.lateral.control_time = stamp
        c.lateral.steering_tire_angle = float(cmd.steer)
        c.lateral.steering_tire_rotation_rate = 0.0
        c.longitudinal.stamp = c.longitudinal.control_time = stamp
        c.longitudinal.velocity = float(cmd.velocity)
        c.longitudinal.acceleration = float(cmd.accel)
        self.pub["control"].publish(c)
        g = m["GearCommand"]()
        g.stamp, g.command = stamp, m["GearCommand"].DRIVE
        self.pub["gear"].publish(g)
        t = m["TurnIndicatorsCommand"]()
        t.stamp, t.command = stamp, m["TurnIndicatorsCommand"].NO_COMMAND
        self.pub["turn"].publish(t)
        h = m["HazardLightsCommand"]()
        h.stamp, h.command = stamp, m["HazardLightsCommand"].NO_COMMAND
        self.pub["hazard"].publish(h)

    def close(self):
        """In vehicle_agent's order (scensim #401): the frame thread, then each executor with its
        spin thread joined before its node and its context go, so none is left in rclpy when
        the interpreter finalizes."""
        import rclpy
        self._stopping.set()
        steps = []
        if self._frame_thread is not None:
            steps.append(("frame thread", lambda: self._frame_thread.join(timeout=JOIN_TIMEOUT)))
        steps += spin_steps(self._executor, self._spinner, self.node)
        truth = getattr(self, "_truth_ctx", None)
        if truth is not None:
            ctx, tn, ex, spinner = truth
            steps += spin_steps(ex, spinner, tn, shutdown=ctx.try_shutdown)
        if self._owns_context:
            steps.append(("rclpy shutdown", rclpy.try_shutdown))
        close_in_order(steps, log=self.log)
        if self._lock_log is not None:
            self._lock_log.close()


# --- the agent -----------------------------------------------------------------------------

class SimplePilotAgent(scensim_agent.Agent):
    """Route on the lanelet map, pure pursuit, a speed PID. See the module docstring."""

    name = "simple_pilot"

    def __init__(self, config=None):
        super().__init__(config)
        self.cfg = {**DEFAULTS, **{k: v for k, v in self.config.items() if k in DEFAULTS}}
        source = self.cfg["pose_source"]
        if source not in POSE_SOURCES:
            raise ValueError(f"simple_pilot: pose_source {source!r}: sensors or truth_debug")
        if self.cfg["odom_topic"] and source != "truth_debug":
            raise ValueError("simple_pilot: odom_topic is the true pose: it is read only with "
                             "pose_source: truth_debug (a debug pilot)")
        if self.cfg["lockstep"] and "rate_hz" in self.config:
            raise ValueError("simple_pilot: rate_hz with lockstep: in lockstep the pilot "
                             "answers each frame once, so its rate is the frame rate; drop "
                             "rate_hz (scensim #201)")
        self._relay = []   # lockstep: relay commands taken since the last frame (logged)
        # scensim #201 item 3: in lockstep a goal taken before SSv2 started its storyboard is
        # held until the frame story_start names (its stamp + frames * period), so the ego
        # departs on the same frame of the story in every repeat; commands taken behind it
        # follow it on that frame, in order
        self.lockstep = self.at_frame = bool(self.cfg["lockstep"])
        self._story = None        # (at_ns, period_ns, frames) of this episode's story_start
        self._held_goal = None    # (goal, waypoints, stamp of the frame it arrived after)
        self._held = []           # [(hook, args)] behind the held goal
        self.command_late = 0     # held goals applied after their frame had gone by
        self.wheel_base, self.max_steer, self.spec_hash = vehicle_geometry(self.cfg, self.log)
        if source == "truth_debug":
            self.name = "simple_pilot (truth_debug)"
            self.log.warning("pose_source truth_debug: a DEBUG pilot: it drives on the car's "
                             "TRUE pose, not on its sensors; its runs are never an evaluation")
        self.aeb = None
        if self.cfg.get("aeb_ttc"):
            from . import aeb_ttc
            self.aeb = aeb_ttc.Mode(self.cfg["aeb_ttc"], spec_geometry(self.cfg))
            self.name = f"{self.name} {self.aeb.label}"
        self.ctl = Controller(self.cfg, self.wheel_base, self.max_steer)
        self.router = None
        if self.cfg["route"] in ("lanelet", "auto") and self.cfg["map_path"]:
            default = float(self.cfg["default_speed_limit_kmh"]) / 3.6
            self.router = Router.load(self.cfg["map_path"], default_speed=default)
            self.log.info(f"map {self.cfg['map_path']}: {len(self.router.lmap.laneletLayer)} "
                          "lanelets")
        if self.cfg["world"] == "fake":
            self.world = FakeWorld(self.cfg, self.wheel_base, self.log,
                                   realtime=bool(self.cfg["fake_realtime"]))
        else:
            self.world = RosWorld(self.cfg, self.entity, self.log, aeb=self.aeb)
        self.mode = "hold"  # hold | drive
        self._ctl = threading.RLock()
        self._last = None  # the world's clock at the last tick
        self._last_pose = 0.0
        self._stale_logged = False
        # issue 202's acceptance: the estimate by simulation time, for the judge to set against
        # the truth afterwards
        self._pose_log = open(self.cfg["pose_log"], "a") if self.cfg["pose_log"] else None
        self.world.on_tick = self._tick
        self.log.info(f"wheel base {self.wheel_base:.3f} m, steering up to "
                      f"{math.degrees(self.max_steer):.0f} deg")

    # -- the control loop (the world's ticks) ----------------------------------------------
    def capabilities(self):
        caps = super().capabilities()
        return caps if self.lockstep else [c for c in caps if c != P.STORY_START]

    def _tick(self, now):
        with self._ctl:
            dt = 0.0 if self._last is None else max(now - self._last, 0.0)
            self._last = now
            released = self._release_held(now)
            st = self.world.state()
            aeb_seen = None   # what aeb_ttc saw this frame, for the lockstep log (#411)
            if self._pose_log is not None and st is not None:
                self._pose_log.write(json.dumps({"t": round(now, 4), "x": round(st.x, 4),
                                                 "y": round(st.y, 4), "yaw": round(st.yaw, 5),
                                                 "v": round(st.v, 3)}) + "\n")
                self._pose_log.flush()
            if st is None or now - st.stamp > POSE_STALE:
                if not self._stale_logged and self.mode == "drive":
                    self.log.warning("no fresh pose: holding")
                    self._stale_logged = True
                cmd = self.ctl.hold(0.0 if st is None else st.v)
            else:
                self._stale_logged = False
                if self.mode == "drive":
                    cmd = self.ctl.step(st.x, st.y, st.yaw, st.v, dt)
                elif self._keeping():
                    cmd = self.ctl.keep(st.v)
                else:
                    cmd = self.ctl.hold(st.v)
                if self.aeb is not None and self.mode == "drive" and not cmd.arrived:
                    # the longitudinal law is aeb_ttc's; route and steering stay the pilot's
                    ttc_now, gap = self.world.aeb_ttc(self.aeb, st)
                    cmd.accel = self.aeb.accel(now, st.v, ttc_now, gap)
                    aeb_seen = self.aeb.diagnostics(ttc_now, gap)
                    cmd.velocity = 0.0 if self.aeb.braking else self.aeb.law.target
                    if self.aeb.events and len(self.aeb.events) == 1 and \
                            self.aeb.events[0]["t"] == round(now, 3):
                        self.log.info(f"{self.aeb.label}: braking at gap "
                                      f"{self.aeb.events[0]['gap_m']} m, ttc "
                                      f"{self.aeb.events[0]['ttc_s']} s, "
                                      f"{self.aeb.events[0]['v']} m/s")
            if self.cfg["lockstep"]:
                mode = "keep" if self.mode == "hold" and self._keeping() else self.mode
                self.world.log_fields = {
                    "mode": mode, "integral": self.ctl.integral,
                    "limit": self.ctl.limit, "relay": self._relay}
                if released is not None:
                    self.world.log_fields.update(released)
                if self.aeb is not None:
                    # outside drive the law does not run: nothing seen, the latch as it stands
                    self.world.log_fields["aeb"] = aeb_seen or {
                        "ttc": None, "gap": None, "braking": bool(self.aeb.braking)}
                self._relay = []
            self.world.publish(cmd)
            if self.mode == "drive" and cmd.arrived:
                self.mode = "hold"
                self.ctl.clear()
                self.report(P.ARRIVED, detail="")
                self.log.info("arrived")
        if st is not None and time.monotonic() - self._last_pose >= POSE_PERIOD:
            self._last_pose = time.monotonic()
            self.report(pose=pose_dict(st.x, st.y, st.z, st.yaw))

    # -- hooks -----------------------------------------------------------------------------
    def on_reset(self, ep):
        with self._ctl:
            self.mode = "hold"
            self.ctl.clear()
            self.ctl.limit = None
            self._story = self._held_goal = None   # a new episode: a new story start
            self._held = []
            if ep.pose is not None:
                self.world.place(ep.pose)
            elif hasattr(self.world, "forget_pose"):
                self.world.forget_pose()
            if self.aeb is not None:
                try:
                    self.aeb.reset(ep.parameters, self.run_dir or self.config.get("run_dir"))
                except KeyError as e:
                    raise scensim_agent.Failed(str(e.args[0])) from None
                self.ctl.limit = self.aeb.law.target   # the hold's speed, never more
        end = time.monotonic() + float(self.cfg["pose_timeout"])
        where = (f"on {getattr(self.world, 'topic', 'the fake world')}"
                 if self.cfg["pose_source"] == "truth_debug"
                 else "from the car's sensors (GNSS fix and heading)")
        while self.world.state() is None:
            if time.monotonic() > end:
                raise scensim_agent.Failed(f"no pose {where} after "
                                       f"{float(self.cfg['pose_timeout']):.0f} s")
            time.sleep(0.1)
        if ep.pose is not None:  # the bridge has teleported the car: wait for it to show
            settle = time.monotonic() + 5.0
            while time.monotonic() < settle:
                st = self.world.state()
                if math.hypot(st.x - ep.pose["x"], st.y - ep.pose["y"]) < SETTLE_DISTANCE:
                    break
                time.sleep(0.1)
            else:
                st = self.world.state()
                self.log.warning(f"the pose ({st.x:.1f}, {st.y:.1f}) is not the scenario's "
                                 f"({ep.pose['x']:.1f}, {ep.pose['y']:.1f}) after 5 s")
        self.report(P.IDLE, detail="")

    def plan(self, goal, waypoints):
        """The `Path` from the car to `goal` through `waypoints`."""
        st = self.world.state()
        if st is None:
            raise scensim_agent.Failed("no pose yet: cannot plan from where the car is")
        points = [(p["x"], p["y"], yaw_of((p["qx"], p["qy"], p["qz"], p["qw"])))
                  for p in list(waypoints) + [goal]]
        if self.router is None:
            if self.cfg["route"] == "lanelet" or (self.cfg["route"] == "auto"
                                                   and self.cfg["world"] != "fake"):
                raise scensim_agent.Failed("no map: give map_path (the scenario's map directory), "
                                       "or route: direct")
            limit = float(self.cfg["default_speed_limit_kmh"]) / 3.6
            return Path.from_points([(st.x, st.y)] + [(x, y) for x, y, _ in points], limit)
        try:
            return self.router.route((st.x, st.y, st.yaw), points)
        except RouteError as e:
            raise scensim_agent.Failed(f"no route: {e}") from None

    def on_goal(self, goal, waypoints):
        path = self.plan(goal, waypoints)   # a goal with no route is refused now, held or not
        with self._ctl:
            hold = self.lockstep and self._story is None
            if hold:
                self._held_goal = (goal, list(waypoints),
                                   None if self._last is None else round(self._last * 1e9))
                self._held = []
            else:
                self._take_goal(path)
        # DRIVING either way: SSv2 starts its storyboard once the ego is engaged
        self.report(P.DRIVING, detail="")
        if hold:
            self.log.info(f"goal ({goal['x']:.1f}, {goal['y']:.1f}) held until the storyboard's "
                          "start names its frame (story_start)")
        else:
            self.log.info(f"driving {path.end:.0f} m to ({goal['x']:.1f}, {goal['y']:.1f}) "
                          f"through {len(waypoints)} waypoint(s)")

    def _take_goal(self, path):
        """The caller holds _ctl."""
        self.ctl.set_path(path)
        self.mode = "drive"
        self._relayed("set_goal")   # lockstep: takes effect from the next frame

    def on_story_start(self, at_ns, period_ns, frames):
        with self._ctl:
            self._story = (int(at_ns), int(period_ns), int(frames))
        if self.lockstep:
            self.log.info(f"storyboard started on the frame stamped {int(at_ns)} ns; a held goal "
                          f"takes effect {int(frames)} frame(s) later")

    def _keeping(self):
        """Lockstep, #201 round 4 (the user's ruling, 2026-12-24): the storyboard has started and
        a goal waits for its frame, so the pilot keeps the ego's speed (a scenario may start the
        ego moving) instead of braking. The caller holds _ctl."""
        return self._story is not None and self._held_goal is not None

    def _release_held(self, now):
        """Lockstep: the held goal, and what came behind it, on the frame story_start named;
        the log fields to add for that frame, else None. The caller holds _ctl."""
        if self._held_goal is None or self._story is None:
            return None
        at_ns, period_ns, frames = self._story
        target = at_ns + frames * period_ns
        k = round(now * 1e9)
        if k < target - period_ns // 2:
            return None
        goal, waypoints, arrived = self._held_goal
        held, self._held_goal, self._held = self._held, None, []
        late = k > target + period_ns // 2
        if late:
            self.command_late += 1
            self.log.warning(f"the held goal's frame ({target} ns) had gone by when its "
                             f"storyboard start arrived: it takes effect at {k} ns, "
                             f"{round((k - target) / period_ns)} frame(s) late")
        try:
            self._take_goal(self.plan(goal, waypoints))   # on this frame's pose
        except scensim_agent.Failed as e:
            self.log.error(f"the held goal: {e}; holding")
        for hook, args in held:
            hook(*args)
        fields = {"held_goal": {"target_ns": target, "arrived_after_ns": arrived}}
        if late:
            fields["command_late"] = True
        return fields

    def _behind_held(self, hook, *args):
        """Lockstep: queue a command behind a held goal (the caller holds _ctl); True when
        queued, so it does not overtake the goal."""
        if self._held_goal is None:
            return False
        self._held.append((hook, args))
        return True

    def _relayed(self, what):
        """Lockstep: a relay command for the next frame's log line (the caller holds _ctl)."""
        if self.cfg["lockstep"]:
            self._relay.append(what)

    def on_speed_limit(self, mps):
        with self._ctl:
            if not self._behind_held(self._apply_speed_limit, mps):
                self._apply_speed_limit(mps)

    def _apply_speed_limit(self, mps):
        self.ctl.limit = None if mps is None else max(float(mps), 0.0)
        self._relayed(f"speed_limit {'none' if mps is None else f'{float(mps):g}'}")

    def on_stop(self):
        with self._ctl:
            if not self._behind_held(self._apply_stop, "stop"):
                self._apply_stop("stop")

    def _apply_stop(self, what):
        self.mode = "hold"
        self.ctl.clear()
        self._relayed(what)

    def on_clear_goal(self):
        with self._ctl:
            if not self._behind_held(self._apply_stop, "clear_goal"):
                self._apply_stop("clear_goal")
        self.report(P.IDLE)

    def close(self):
        self.world.close()
        if self._pose_log is not None:
            self._pose_log.close()
            self._pose_log = None


def main(argv=None):
    return scensim_agent.main(SimplePilotAgent, argv)


if __name__ == "__main__":
    sys.exit(main())
