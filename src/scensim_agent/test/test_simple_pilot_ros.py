"""simple_pilot's ROS side against a stand-in vehicle bridge: it reads the pose and speed and
publishes Autoware's control, gear, indicator and hazard commands at its rate. Wall time (no
/clock), its own ROS domain on localhost so it never meets a live stack; skipped without
Autoware's message packages."""

import _dds_domain

_dds_domain.take()   # a domain of this run's own, on localhost (issue 155)

import os  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import pytest  # noqa: E402

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("autoware_control_msgs")
pytest.importorskip("autoware_vehicle_msgs")

from autoware_control_msgs.msg import Control  # noqa: E402
from autoware_vehicle_msgs.msg import (GearCommand, HazardLightsCommand,  # noqa: E402
                                       TurnIndicatorsCommand, VelocityReport)
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402

from scensim_agent import Episode  # noqa: E402
from scensim_agent import protocol as P  # noqa: E402
from scensim_agent import ros  # noqa: E402
from scensim_agent.adapters.simple_pilot import SimplePilotAgent, pose_dict  # noqa: E402

ODOM = "/test_simple_pilot/odom"
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class FakeBridge:
    """Publishes the car's odometry and speed at 20 Hz; records the commands."""

    def __init__(self):
        if not rclpy.ok():
            ros.init()   # rclpy's signal handlers off (issue 156)
        self.node = rclpy.create_node("test_simple_pilot_bridge")
        self.x = 0.0
        self.controls, self.gears, self.turns, self.hazards = [], [], [], []
        n = self.node
        self.odom = n.create_publisher(Odometry, ODOM, RELIABLE)
        self.speed = n.create_publisher(VelocityReport, "/vehicle/status/velocity_status",
                                        RELIABLE)
        n.create_subscription(Control, "/control/command/control_cmd",
                              lambda m: self.controls.append((time.monotonic(), m)), RELIABLE)
        n.create_subscription(GearCommand, "/control/command/gear_cmd",
                              lambda m: self.gears.append(m), RELIABLE)
        n.create_subscription(TurnIndicatorsCommand, "/control/command/turn_indicators_cmd",
                              lambda m: self.turns.append(m), RELIABLE)
        n.create_subscription(HazardLightsCommand, "/control/command/hazard_lights_cmd",
                              lambda m: self.hazards.append(m), RELIABLE)
        n.create_timer(0.05, self._publish)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def _publish(self):
        o = Odometry()
        o.header.stamp = self.node.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = "map", "base_link"
        o.pose.pose.position.x = self.x
        o.pose.pose.orientation.w = 1.0
        self.odom.publish(o)
        v = VelocityReport()
        v.header.stamp = o.header.stamp
        v.longitudinal_velocity = 0.0
        self.speed.publish(v)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()


def ceiling(base):
    """A wait that grows with the host's load per core, above 1 (scensim's
    src/scensim/test/_ceiling.py; issue 237)."""
    try:
        per_core = os.getloadavg()[0] / (os.cpu_count() or 1)
    except OSError:
        per_core = 1.0
    return base * max(1.0, per_core)


def wait_for(predicate, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.05)
    return predicate()


def test_commands_on_the_vehicle_interface():
    bridge = FakeBridge()
    agent = SimplePilotAgent({"pose_source": "truth_debug", "odom_topic": ODOM,
                              "use_sim_time": False, "route": "direct", "pose_timeout": 10.0})
    try:
        agent.on_reset(Episode(pose=pose_dict(0.0, 0.0, 0.0, 0.0)))
        assert agent.phase == P.IDLE
        assert wait_for(lambda: len(bridge.controls) > 5)
        assert all(m.longitudinal.velocity == 0.0 and m.longitudinal.acceleration < 0
                   for _, m in bridge.controls[-5:])  # holding before a goal
        agent.on_goal(pose_dict(40.0, 0.0, 0.0, 0.0), [])
        assert agent.phase == P.DRIVING
        # at least 20 Hz: the pilot's control period, then 20 commands arrive (issue 237: a rate
        # in wall time is not asserted; a loaded host slows the timer and the test alike)
        assert agent.world.period <= 0.05
        start = len(bridge.controls)
        assert wait_for(lambda: len(bridge.controls) - start >= 20, timeout=ceiling(10.0))
        driving = bridge.controls[start:]
        assert all(m.longitudinal.acceleration > 0 and m.longitudinal.velocity > 0
                   for _, m in driving[2:])
        assert all(abs(m.lateral.steering_tire_angle) < 1e-6 for _, m in driving)
        assert bridge.gears and all(g.command == GearCommand.DRIVE for g in bridge.gears)
        assert bridge.turns[-1].command == TurnIndicatorsCommand.NO_COMMAND
        assert bridge.hazards[-1].command == HazardLightsCommand.NO_COMMAND
        assert agent.state_message()["pose"]["x"] == pytest.approx(0.0)
        agent.on_stop()
        n = len(bridge.controls)
        assert wait_for(lambda: len(bridge.controls) > n + 3)
        assert all(m.longitudinal.velocity == 0.0 and m.longitudinal.acceleration < 0
                   for _, m in bridge.controls[n + 1:])
    finally:
        agent.close()
        bridge.close()


def test_reset_fails_without_a_pose():
    agent = SimplePilotAgent({"pose_source": "truth_debug",
                              "odom_topic": "/test_simple_pilot/nothing", "use_sim_time": False,
                              "pose_timeout": 1.0})
    try:
        import scensim_agent
        with pytest.raises(scensim_agent.Failed, match="/test_simple_pilot/nothing"):
            agent.on_reset(Episode(pose=None))
    finally:
        agent.close()


# --- issue 202: the pose from the car's sensors -------------------------------------------

GNSS = "/test_simple_pilot/nav_sat_fix"
INS = "/test_simple_pilot/autoware_orientation"
LEVER = (0.797, 0.0, 1.80)


class FakeReceiver:
    """A vehicle bridge's receiver at 10 Hz for a still car at (x, 0), yaw 0: the antenna's fix
    through CARLA's projector (TM at 0, 0, scale 1), the dual-antenna heading, the velocity
    report, and gnss_link's mount on /tf_static."""

    def __init__(self, x=12.0):
        from autoware_sensing_msgs.msg import GnssInsOrientationStamped
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import NavSatFix
        from tf2_ros import StaticTransformBroadcaster
        if not rclpy.ok():
            ros.init()
        self.node = rclpy.create_node("test_simple_pilot_receiver")
        self.x = x
        n = self.node
        self.m = (NavSatFix, GnssInsOrientationStamped)
        self.fix = n.create_publisher(NavSatFix, GNSS, RELIABLE)
        self.ins = n.create_publisher(GnssInsOrientationStamped, INS, RELIABLE)
        self.speed = n.create_publisher(VelocityReport, "/vehicle/status/velocity_status",
                                        RELIABLE)
        self.tf = StaticTransformBroadcaster(n)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "base_link", "gnss_link"
        t.transform.translation.x, t.transform.translation.z = LEVER[0], LEVER[2]
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)
        n.create_timer(0.1, self._publish)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def _publish(self):
        from scensim_agent.adapters.gnss_projector import CARLA_DEFAULT
        NavSatFix, Ins = self.m
        stamp = self.node.get_clock().now().to_msg()
        v = VelocityReport()
        v.header.stamp = stamp
        self.speed.publish(v)
        o = Ins()
        o.header.stamp, o.header.frame_id = stamp, "gnss_link"
        o.orientation.orientation.w = 1.0
        o.orientation.rmse_rotation_z = 0.0035
        self.ins.publish(o)
        f = NavSatFix()
        f.header.stamp, f.header.frame_id = stamp, "gnss_link"
        f.latitude, f.longitude, f.altitude = CARLA_DEFAULT.from_map(self.x + LEVER[0], 0.0,
                                                                     LEVER[2])
        f.position_covariance = [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0016]
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix.publish(f)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()


def test_the_pose_comes_from_the_cars_sensors_not_the_truth():
    pytest.importorskip("autoware_sensing_msgs")
    pytest.importorskip("tf2_ros")
    receiver = FakeReceiver(x=12.0)
    agent = SimplePilotAgent({"use_sim_time": False, "route": "direct", "pose_timeout": 10.0,
                              "gnss_topic": GNSS, "ins_topic": INS})
    try:
        topics = {sub.topic_name for sub in agent.world.node.subscriptions}
        assert GNSS in topics and INS in topics
        assert not any("ground_truth" in t or t == ODOM for t in topics), topics
        agent.on_reset(Episode(pose=None))
        assert agent.phase == P.IDLE
        st = agent.world.state()
        assert st.x == pytest.approx(12.0, abs=0.01) and st.y == pytest.approx(0.0, abs=0.01)
        assert st.yaw == pytest.approx(0.0, abs=1e-6)
    finally:
        agent.close()
        receiver.close()


def test_reset_fails_without_the_receiver():
    pytest.importorskip("autoware_sensing_msgs")
    agent = SimplePilotAgent({"use_sim_time": False, "pose_timeout": 1.0,
                              "gnss_topic": "/test_simple_pilot/no_fix",
                              "ins_topic": "/test_simple_pilot/no_ins"})
    try:
        import scensim_agent
        with pytest.raises(scensim_agent.Failed,
                           match="no pose from the car's sensors .GNSS fix and heading."):
            agent.on_reset(Episode(pose=None))
    finally:
        agent.close()
