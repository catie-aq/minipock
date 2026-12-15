"""Tests of the messages built by raw_data_transformer and of its stamp warning."""

from collections.abc import Iterator

import pytest
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan

from minipock_bringup.odometry import POSE_VARIANCES, TWIST_VARIANCES
from minipock_bringup.raw_data_transformer import (
    RawDataTransformer,
    odometry_message,
    scan_message,
    transform_message,
)

ODOM = "minipock_0/odom"
BASE = "minipock_0/base_footprint"


def _pose(sec: int, x: float = 0.0, nanosec: int = 0) -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp = TimeMsg(sec=sec, nanosec=nanosec)
    msg.header.frame_id = "firmware_frame"
    msg.pose.position.x = x
    msg.pose.orientation.w = 1.0
    return msg


def test_odometry_message() -> None:
    odom = odometry_message(_pose(3, x=1.5), (0.2, 0.1, 0.3), ODOM, BASE)
    assert odom.header.stamp == TimeMsg(sec=3)
    assert odom.header.frame_id == ODOM
    assert odom.child_frame_id == BASE
    assert odom.pose.pose.position.x == 1.5
    assert (odom.twist.twist.linear.x, odom.twist.twist.linear.y) == (0.2, 0.1)
    assert odom.twist.twist.angular.z == 0.3
    assert [odom.pose.covariance[7 * i] for i in range(6)] == list(POSE_VARIANCES)
    assert [odom.twist.covariance[7 * i] for i in range(6)] == list(TWIST_VARIANCES)


def test_odometry_header_not_shared_with_input() -> None:
    msg = _pose(3)
    odom = odometry_message(msg, (0.0, 0.0, 0.0), ODOM, BASE)
    assert odom.header is not msg.header
    assert msg.header.frame_id == "firmware_frame"


def test_transform_has_its_own_header() -> None:
    odom = odometry_message(_pose(3, x=1.5), (0.0, 0.0, 0.0), ODOM, BASE)
    transform = transform_message(odom)
    assert transform.header is not odom.header
    assert transform.header == odom.header
    assert transform.child_frame_id == BASE
    assert transform.transform.translation.x == 1.5
    transform.header.frame_id = "changed"
    assert odom.header.frame_id == ODOM


class _Logger:
    def __init__(self) -> None:
        self.warnings: list[str] = []

    def warning(self, message: str, **_: object) -> None:
        self.warnings.append(message)


@pytest.fixture
def node() -> Iterator[RawDataTransformer]:
    rclpy.init()
    transformer = RawDataTransformer()
    yield transformer
    transformer.destroy_node()
    rclpy.try_shutdown()


def _capture(node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch) -> tuple[list, _Logger]:
    published: list = []
    logger = _Logger()
    monkeypatch.setattr(node._odom_publisher, "publish", published.append)
    monkeypatch.setattr(node._tf_broadcaster, "sendTransform", lambda _: None)
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    return published, logger


@pytest.mark.parametrize("second_stamp", [(5, 0), (4, 900_000_000)])
def test_stamp_not_moving_forward_warns(
    node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch, second_stamp: tuple[int, int]
) -> None:
    published, logger = _capture(node, monkeypatch)
    node._on_odom(_pose(5))
    node._on_odom(_pose(second_stamp[0], x=1.0, nanosec=second_stamp[1]))
    # Dropped: Cartographer aborts on two odometries with the same time.
    assert len(published) == 1
    assert len(logger.warnings) == 1
    assert "synchronization" in logger.warnings[0]


def test_stamp_moving_forward_does_not_warn(
    node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch
) -> None:
    published, logger = _capture(node, monkeypatch)
    node._on_odom(_pose(5))
    node._on_odom(_pose(6, x=1.0))
    assert published[1].twist.twist.linear.x == pytest.approx(1.0)
    assert logger.warnings == []


def _scan(range_min: float) -> LaserScan:
    msg = LaserScan()
    msg.header.stamp = TimeMsg(sec=3)
    msg.header.frame_id = "lds_01_link"
    msg.angle_min, msg.angle_max = 1.0, 2.5
    msg.range_min, msg.range_max = range_min, 12.0
    msg.ranges = [0.14, 2.0]
    return msg


def test_scan_message_raises_range_min() -> None:
    # Points of the robot itself (0.14 m) fall under range_min: costmaps, collision_monitor and
    # AMCL skip them.
    scan = scan_message(_scan(0.02), "minipock_0/lidar_link", 0.2)
    assert scan.range_min == pytest.approx(0.2)
    assert scan.header.frame_id == "minipock_0/lidar_link"
    assert scan.header.stamp == TimeMsg(sec=3)
    assert list(scan.ranges) == pytest.approx([0.14, 2.0])


def test_scan_message_keeps_a_higher_firmware_range_min() -> None:
    assert scan_message(_scan(0.3), "minipock_0/lidar_link", 0.2).range_min == pytest.approx(0.3)


def test_scan_range_min_defaults_to_no_change(node: RawDataTransformer) -> None:
    assert node.get_parameter("scan_range_min").value == 0.0


@pytest.mark.parametrize("range_max", [0.0, 0.1])
def test_scan_with_range_max_under_range_min_dropped(
    node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch, range_max: float
) -> None:
    # The firmware sometimes sends an empty scan with range_min = range_max = 0: once range_min
    # is raised, Cartographer aborts on range_max < range_min. Such scans are dropped.
    published: list = []
    logger = _Logger()
    monkeypatch.setattr(node, "_scan_range_min", 0.2)
    monkeypatch.setattr(node._scan_publisher, "publish", published.append)
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    bad = _scan(0.0)
    bad.range_max = range_max
    node._on_scan(bad)
    node._on_scan(_scan(0.02))
    assert len(published) == 1
    assert published[0].range_min == pytest.approx(0.2)
    assert len(logger.warnings) == 1
