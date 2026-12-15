"""Tests of the messages built by raw_data_transformer and of its stamp warning."""

import math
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


def _scan(range_min: float, ranges: list[float] | None = None) -> LaserScan:
    msg = LaserScan()
    msg.header.stamp = TimeMsg(sec=3)
    msg.header.frame_id = "lds_01_link"
    # 10 points every 5 degrees from 60 degrees: 60, 65, ..., 105.
    msg.angle_min = math.radians(60.0)
    msg.angle_increment = math.radians(5.0)
    msg.angle_max = msg.angle_min + 9 * msg.angle_increment
    msg.range_min, msg.range_max = range_min, 12.0
    msg.ranges = ranges if ranges is not None else [0.14] * 10
    return msg


MASK = (math.radians(65.0), math.radians(95.0), 0.20)


def test_scan_message_masks_the_robot_sector() -> None:
    # The robot itself, seen at 0.14 m between 65 and 95 degrees, becomes "no return" (0, under
    # range_min): costmaps, collision_monitor and AMCL skip it. Nearby points outside the sector
    # stay: an obstacle touching the robot is still seen.
    scan = scan_message(_scan(0.02), "minipock_0/lidar_link", MASK)
    assert scan.header.frame_id == "minipock_0/lidar_link"
    assert scan.header.stamp == TimeMsg(sec=3)
    assert list(scan.ranges) == pytest.approx([0.14, 0, 0, 0, 0, 0, 0, 0.14, 0.14, 0.14])
    assert scan.range_min == pytest.approx(0.02)


def test_scan_message_keeps_far_points_in_the_robot_sector() -> None:
    scan = scan_message(_scan(0.02, [2.0] * 10), "minipock_0/lidar_link", MASK)
    assert list(scan.ranges) == pytest.approx([2.0] * 10)


def test_scan_message_masks_angles_past_a_full_turn() -> None:
    # Since the firmware fix, a sector crossing 0 has angle_max above 2 pi.
    msg = _scan(0.02)
    msg.angle_min += 2 * math.pi
    msg.angle_max += 2 * math.pi
    scan = scan_message(msg, "minipock_0/lidar_link", MASK)
    assert list(scan.ranges) == pytest.approx([0.14, 0, 0, 0, 0, 0, 0, 0.14, 0.14, 0.14])


def test_scan_message_without_mask_keeps_every_point() -> None:
    scan = scan_message(_scan(0.02), "minipock_0/lidar_link", None)
    assert list(scan.ranges) == pytest.approx([0.14] * 10)


def test_self_mask_defaults_to_none(node: RawDataTransformer) -> None:
    assert node._self_mask is None


@pytest.mark.parametrize("ranges", [[], None])
def test_empty_scan_dropped(
    node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch, ranges: list | None
) -> None:
    # The firmware sometimes sends an empty scan with range_min = range_max = 0: Cartographer
    # aborts on it once range_max < range_min. Such scans are dropped.
    published: list = []
    logger = _Logger()
    monkeypatch.setattr(node._scan_publisher, "publish", published.append)
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    bad = _scan(0.0, [])
    bad.range_max = 0.0
    if ranges is None:
        bad.ranges = [1.0]
    added: list = []
    monkeypatch.setattr(node._turns, "add", added.append)
    node._on_scan(bad)
    node._on_scan(_scan(0.02))
    assert len(added) == 1
    assert published == []
    assert len(logger.warnings) == 1


def test_sectors_published_as_full_turns(
    node: RawDataTransformer, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The firmware sends quarter turns: the node publishes one 360 degree scan per turn.
    published: list = []
    monkeypatch.setattr(node._scan_publisher, "publish", published.append)
    for k in range(16):
        sector = _scan(0.02, [1.0] * 10)
        sector.angle_increment = 2 * math.pi / 40
        sector.angle_min = k * 10 * sector.angle_increment
        sector.angle_max = sector.angle_min + 9 * sector.angle_increment
        node._on_scan(sector)
    assert len(published) == 4
    assert all(len(scan.ranges) == 40 for scan in published)
    assert published[0].header.frame_id == node._scan_frame
