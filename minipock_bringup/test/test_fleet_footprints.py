"""Tests of the footprints of the other robots published for the costmaps."""

import itertools
import math
from collections.abc import Iterator
from unittest.mock import MagicMock

import pytest
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from sensor_msgs_py import point_cloud2

from minipock_bringup.fleet_footprints import (
    CLOUD_HEIGHT,
    DEFAULT_CLEARING_BEAMS,
    DEFAULT_CLEARING_RANGE,
    FleetFootprints,
    clearing_scan,
    disc_points,
    footprint_cloud,
    footprint_points,
    other_robots,
    planar_velocity,
    swept_centres,
)
from minipock_bringup.odometry import Pose2D

STAMP = TimeMsg(sec=12, nanosec=500)
FRAME = "minipock_0/base_footprint"


def test_disc_points_fill_the_disc() -> None:
    radius = 0.25
    spacing = 0.025
    points = disc_points(radius, spacing)
    assert all(math.hypot(x, y) <= radius + 1e-9 for x, y in points)
    # Every point of the disc has a published point within one spacing: the costmap marks every
    # 0.05 m cell the disc covers, centre included (the planner never goes through a robot).
    for i in range(-12, 13):
        for j in range(-12, 13):
            x, y = i * 0.02, j * 0.02
            if math.hypot(x, y) <= radius:
                assert min(math.dist((x, y), p) for p in points) <= spacing
    # The rim is on the circle itself, so the marked disc is not smaller than `radius`.
    assert max(math.hypot(x, y) for x, y in points) == pytest.approx(radius)


@pytest.mark.parametrize(("radius", "spacing"), [(0.0, 0.025), (0.25, 0.0), (-0.1, 0.025)])
def test_disc_points_reject_bad_sizes(radius: float, spacing: float) -> None:
    with pytest.raises(ValueError, match="positive"):
        disc_points(radius, spacing)


def test_footprint_points_in_the_robot_frame() -> None:
    # The robot is at (1, 2) facing +y; another robot 1 m ahead of it is at (1, 3) in the map.
    own = Pose2D(1.0, 2.0, math.pi / 2)
    points = footprint_points(own, [(1.0, 3.0)], radius=0.1, spacing=0.05)
    centre_x = sum(x for x, _ in points) / len(points)
    centre_y = sum(y for _, y in points) / len(points)
    assert centre_x == pytest.approx(1.0, abs=1e-9)
    assert centre_y == pytest.approx(0.0, abs=1e-9)
    assert all(math.hypot(x - 1.0, y) <= 0.1 + 1e-9 for x, y in points)


def test_footprint_points_of_several_robots() -> None:
    own = Pose2D(0.0, 0.0, 0.0)
    disc = disc_points(0.1, 0.05)
    points = footprint_points(own, [(1.0, 0.0), (-2.0, 0.5)], radius=0.1, spacing=0.05)
    assert len(points) == 2 * len(disc)
    assert footprint_points(own, [], radius=0.1, spacing=0.05) == []


def test_other_robots_exclude_the_robot_itself() -> None:
    fleet = ["minipock_0", "minipock_1", "minipock_2"]
    assert other_robots(fleet, "minipock_1") == ["minipock_0", "minipock_2"]
    assert other_robots(["minipock_0"], "minipock_0") == []


def test_other_robots_need_the_robot_in_the_fleet() -> None:
    with pytest.raises(ValueError, match="minipock_3"):
        other_robots(["minipock_0", "minipock_1"], "minipock_3")


def test_footprint_cloud() -> None:
    points = [(1.0, 0.5), (1.05, 0.5)]
    cloud = footprint_cloud(points, FRAME, STAMP)
    assert cloud.header.frame_id == FRAME
    assert cloud.header.stamp == STAMP
    read = point_cloud2.read_points_list(cloud, field_names=("x", "y", "z"))
    flat = [float(value) for point in read for value in point]
    assert flat == pytest.approx([1.0, 0.5, CLOUD_HEIGHT, 1.05, 0.5, CLOUD_HEIGHT], abs=1e-6)
    assert point_cloud2.read_points_list(footprint_cloud([], FRAME, STAMP)) == []


def test_clearing_scan_covers_the_whole_turn() -> None:
    beams = 3600
    scan = clearing_scan(FRAME, STAMP, beams=beams, clearing_range=30.0)
    assert scan.header.frame_id == FRAME
    assert scan.header.stamp == STAMP
    assert len(scan.ranges) == beams
    assert scan.angle_min == pytest.approx(-math.pi)
    assert scan.angle_increment == pytest.approx(2 * math.pi / beams)
    assert scan.angle_min + (beams - 1) * scan.angle_increment == pytest.approx(scan.angle_max)
    # Finite ranges strictly inside [range_min, range_max]: the costmap keeps them for raytracing
    # without `inf_is_valid`.
    assert all(r == pytest.approx(30.0) for r in scan.ranges)
    assert scan.range_min < 30.0 < scan.range_max


def test_default_clearing_rays_leave_no_cell_between_them() -> None:
    # Two neighbouring rays stay closer than one 0.05 m cell up to the clearing range: no marked
    # cell of a robot that moved away is left between them.
    scan = clearing_scan(
        FRAME, STAMP, beams=DEFAULT_CLEARING_BEAMS, clearing_range=DEFAULT_CLEARING_RANGE
    )
    assert DEFAULT_CLEARING_RANGE * scan.angle_increment < 0.05


def test_swept_centres_follow_the_velocity() -> None:
    centres = swept_centres((0.0, 0.0), (0.5, 0.0), own=(0.0, 5.0), lookahead=1.0, keep_out=0.5)
    # The present position first, then up to where the robot is after `lookahead`.
    assert centres[0] == (0.0, 0.0)
    assert centres[-1] == pytest.approx((0.5, 0.0))
    # Discs of 0.25 m overlap enough to leave no gap between them.
    assert all(math.dist(a, b) <= 0.1 + 1e-9 for a, b in itertools.pairwise(centres))


def test_swept_centres_of_a_still_robot() -> None:
    still = swept_centres((1.0, 2.0), (0.0, 0.0), own=(0.0, 0.0), lookahead=1.0, keep_out=0.5)
    assert still == [(1.0, 2.0)]


def test_swept_centres_stop_before_the_robot_itself() -> None:
    # Head-on at 0.75 m/s, 0.8 m away: the prediction must not cover the robot, or every MPPI
    # trajectory would start in a collision. The present position is always kept.
    centres = swept_centres((0.8, 0.0), (-0.75, 0.0), own=(0.0, 0.0), lookahead=1.0, keep_out=0.5)
    assert len(centres) > 1
    assert all(math.hypot(x, y) >= 0.5 for x, y in centres)
    close = swept_centres((0.4, 0.0), (-0.75, 0.0), own=(0.0, 0.0), lookahead=1.0, keep_out=0.5)
    assert close == [(0.4, 0.0)]


def test_swept_centres_do_not_jump_over_the_robot() -> None:
    centres = swept_centres((1.0, 0.0), (-3.0, 0.0), own=(0.0, 0.0), lookahead=1.0, keep_out=0.5)
    assert all(x >= 0.5 for x, _ in centres)


def test_planar_velocity_is_turned_into_the_map() -> None:
    # The odometry frame is turned by +90 degrees in the map: a displacement along x of the
    # odometry is along y of the map.
    before = Pose2D(1.0, 0.0, 0.2)
    after = Pose2D(1.1, 0.0, 0.2)
    velocity = planar_velocity(before, after, 0.2, map_yaw=0.2 + math.pi / 2)
    assert velocity == pytest.approx((0.0, 0.5))


@pytest.fixture
def node(monkeypatch: pytest.MonkeyPatch) -> Iterator[FleetFootprints]:
    rclpy.init()
    node = FleetFootprints(
        parameter_overrides=[
            Parameter("robot_namespace", value="minipock_0"),
            Parameter("fleet", value=["minipock_0", "minipock_1"]),
        ]
    )
    logger = MagicMock()
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    monkeypatch.setattr(node, "footprints", MagicMock())
    monkeypatch.setattr(node, "clearing", MagicMock())
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _set_pose(node: FleetFootprints, robot: str, x: float, sec: int) -> None:
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.header.stamp.sec = sec
    transform.child_frame_id = f"{robot}/base_footprint"
    transform.transform.translation.x = x
    transform.transform.rotation.w = 1.0
    node.tf_buffer.set_transform(transform, "test")


@pytest.mark.parametrize(("other_sec", "seen"), [(100, True), (97, False)])
def test_a_robot_with_a_stale_pose_is_left_out_with_a_warning(
    node: FleetFootprints, other_sec: int, *, seen: bool
) -> None:
    _set_pose(node, "minipock_0", 0.0, 100)
    _set_pose(node, "minipock_1", 2.0, other_sec)
    node.publish()
    (cloud,) = node.footprints.publish.call_args.args
    assert (cloud.width > 0) is seen
    # The other robot is still there, seen by nobody: that must not be silent.
    warnings = [str(call.args[0]) for call in node.get_logger().warning.call_args_list]
    assert len(warnings) == (0 if seen else 1)
    assert all("minipock_1" in warning for warning in warnings)
