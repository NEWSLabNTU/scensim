"""Issue 195: the ROS port asks Autoware to initialize its localization with no pose, so the
pose initializer takes the GNSS pose and NDT's align, as on a real car."""

import inspect

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("autoware_adapi_v1_msgs")

from scensim_agent.adapters import autoware_ros  # noqa: E402


def test_the_initialize_request_carries_no_pose():
    request = autoware_ros.initialize_request()
    assert list(request.pose) == []


def test_the_port_cannot_be_given_a_pose():
    params = list(inspect.signature(autoware_ros.AutowarePort.initialize).parameters)
    assert params == ["self", "stamp"]


def test_the_port_reads_only_the_gnss_fix_stamp():
    # scensim #368: the agent waits for a GNSS fix stamped after a reset; it reads the stamp
    # from the raw message, and nothing of the pose
    import threading
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.serialization import serialize_message
    assert autoware_ros.GNSS_TOPIC == "/sensing/gnss/pose_with_covariance"
    msg = PoseWithCovarianceStamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = 1127, 720_000_000
    msg.pose.pose.position.x = 320.0
    port = autoware_ros.AutowarePort.__new__(autoware_ros.AutowarePort)
    port._lock, port._s = threading.Lock(), autoware_ros.Snapshot()
    port._on_gnss(serialize_message(msg))
    port._on_gnss(b"\x00")  # a truncated message is skipped
    assert port._s.gnss_stamp == pytest.approx(1127.72)
    assert port._s.gnss_count == 1
    assert port._s.pose is None
