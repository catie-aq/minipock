"""Publish the footprints of the other robots of the fleet for the costmaps of one robot.

The LiDAR of a MiniPock sees only the LD19 housing of another MiniPock (about 8 cm wide): the
chassis is under the scan plane. Nav2 then lets two robots come within 0.21 m of each other,
centre to centre, while 0.34 m is needed to avoid a contact. Every robot pose is on the global
`/tf` (frames prefixed by the namespace), so each robot runs this node, which publishes, relative
to its namespace:

- `fleet_footprints` (`PointCloud2`): a filled disc of `footprint_radius + padding` at the pose of
  each other robot and along the path it covers in `lookahead` seconds at its present velocity,
  in the robot's own `<namespace>/base_footprint` frame (the obstacle ranges of the costmap count
  from the origin of the cloud);
- `fleet_clearing` (`LaserScan`): a full turn of rays at `clearing_range` from the robot, which
  the costmap uses for raytracing only, to clear the discs of robots that moved since.

Both costmaps read them through a dedicated obstacle layer (`fleet_layer` in
`minipock_navigation2/param/common.yaml`), before the inflation layer. A robot whose pose is
older than `max_age` (seconds, compared with the robot's own pose) is left out.

The controllers take every obstacle of the costmap as still, hence the discs along the path of the
other robot: a robot about to enter a passage blocks it, and the other one waits instead of
squeezing beside it. The swept discs stop short of the robot itself: a prediction that covers it
would leave the controller without any free trajectory.
"""

import contextlib
import math
from collections.abc import Sequence

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from minipock_bringup.odometry import Pose2D, yaw_from_quaternion

FOOTPRINTS_TOPIC = "fleet_footprints"
CLEARING_TOPIC = "fleet_clearing"
GLOBAL_FRAME = "map"
# Height of the points, that of the chassis. Not 0: the obstacle layer drops the points under its
# min_obstacle_height (0 by default), and the pose of the holonomic robot is about 1e-6 m under
# the map.
CLOUD_HEIGHT = 0.1
# Radius of the MiniPock footprint (robot_radius of the simulation costmaps).
DEFAULT_FOOTPRINT_RADIUS = 0.17
DEFAULT_PADDING = 0.08
# Half a costmap cell: every cell the disc covers gets a point.
DEFAULT_POINT_SPACING = 0.025
DEFAULT_RATE = 10.0
DEFAULT_MAX_AGE = 1.0
# About the time a robot needs to stop: 0.35 s of reaction (this node, local costmap at 5 Hz,
# control), then braking from 0.45 m/s at 0.7 m/s2.
DEFAULT_LOOKAHEAD = 1.0
# Distance between two swept discs: their edge stays within 5 mm of the full sweep.
SWEEP_STEP = 0.1
# Time over which the velocity of a robot is measured on its odometry.
VELOCITY_WINDOW = 0.2
# At least the raytrace range of the costmaps (21.5 m, which covers the office map from anywhere in
# it); 3600 rays leave less than one 0.05 m cell between two neighbours at that range.
DEFAULT_CLEARING_RANGE = 22.0
DEFAULT_CLEARING_BEAMS = 3600


def disc_points(radius: float, spacing: float) -> list[tuple[float, float]]:
    """Return points filling a disc centred on the origin.

    Concentric rings `spacing` apart, the outer one on the circle itself, each with points at
    most `spacing` apart, plus the centre.

    Args:
        radius: Disc radius, in meters.
        spacing: Largest distance between neighbouring points, in meters.

    Returns:
        The `(x, y)` points.

    Raises:
        ValueError: If `radius` or `spacing` is not positive.
    """
    if radius <= 0.0 or spacing <= 0.0:
        msg = f"radius and spacing must be positive, got {radius} and {spacing}"
        raise ValueError(msg)
    points = [(0.0, 0.0)]
    rings = math.ceil(radius / spacing)
    for ring in range(1, rings + 1):
        r = radius * ring / rings
        count = max(6, math.ceil(2 * math.pi * r / spacing))
        points += [
            (r * math.cos(2 * math.pi * k / count), r * math.sin(2 * math.pi * k / count))
            for k in range(count)
        ]
    return points


def footprint_points(
    own: Pose2D, others: Sequence[tuple[float, float]], *, radius: float, spacing: float
) -> list[tuple[float, float]]:
    """Return the discs of the other robots, expressed in the frame of the robot.

    Args:
        own: Pose of the robot in the global frame.
        others: Positions `(x, y)` of the other robots in the global frame.
        radius: Disc radius, in meters.
        spacing: Largest distance between neighbouring points, in meters.

    Returns:
        The `(x, y)` points in the robot frame, `own` being its origin.
    """
    if not others:
        return []
    disc = disc_points(radius, spacing)
    cos_yaw, sin_yaw = math.cos(own.yaw), math.sin(own.yaw)
    points = []
    for x, y in others:
        dx, dy = x - own.x, y - own.y
        cx, cy = cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy
        points += [(cx + px, cy + py) for px, py in disc]
    return points


def swept_centres(
    position: tuple[float, float],
    velocity: tuple[float, float],
    *,
    own: tuple[float, float],
    lookahead: float,
    keep_out: float,
) -> list[tuple[float, float]]:
    """Return the disc centres of another robot, from its position to where it is heading.

    Args:
        position: Present position of the other robot in the global frame.
        velocity: Its velocity in the global frame, in m/s.
        own: Position of the robot that avoids it.
        lookahead: Time over which the velocity is extended, in seconds.
        keep_out: The prediction stops before coming this close to `own`, in meters.

    Returns:
        The centres, at most `SWEEP_STEP` apart. The present position is always the first one,
        however close it is.
    """
    x, y = position
    dx, dy = velocity[0] * lookahead, velocity[1] * lookahead
    steps = math.ceil(math.hypot(dx, dy) / SWEEP_STEP)
    centres = [(x, y)]
    for step in range(1, steps + 1):
        centre = (x + dx * step / steps, y + dy * step / steps)
        if math.dist(centre, own) < keep_out:
            break
        centres.append(centre)
    return centres


def planar_velocity(
    before: Pose2D, after: Pose2D, dt: float, *, map_yaw: float
) -> tuple[float, float]:
    """Return the velocity of a robot in the map, measured on its odometry.

    The odometry has none of the jumps of the localization, which would read as speed.

    Args:
        before: Pose in the odometry frame, `dt` seconds before `after`.
        after: Latest pose in the odometry frame.
        dt: Time between the two poses, in seconds.
        map_yaw: Latest heading in the map frame.

    Returns:
        `(vx, vy)` along the axes of the map, in m/s.
    """
    turn = map_yaw - after.yaw
    vx, vy = (after.x - before.x) / dt, (after.y - before.y) / dt
    return (
        math.cos(turn) * vx - math.sin(turn) * vy,
        math.sin(turn) * vx + math.cos(turn) * vy,
    )


def other_robots(fleet: Sequence[str], robot: str) -> list[str]:
    """Return the namespaces of the fleet, without the robot itself.

    Args:
        fleet: Namespaces of every robot of the fleet.
        robot: Namespace of the robot.

    Returns:
        The other namespaces, in fleet order.

    Raises:
        ValueError: If `robot` is not part of `fleet`.
    """
    if robot not in fleet:
        msg = f"Robot {robot} is not part of the fleet {', '.join(fleet)}"
        raise ValueError(msg)
    return [name for name in fleet if name != robot]


def footprint_cloud(
    points: Sequence[tuple[float, float]], frame: str, stamp: TimeMsg
) -> PointCloud2:
    """Return the points as a cloud at `CLOUD_HEIGHT`.

    Args:
        points: `(x, y)` points in `frame`.
        frame: Frame of the cloud.
        stamp: Stamp of the cloud.

    Returns:
        The cloud (fields x, y, z as float32).
    """
    header = Header(frame_id=frame, stamp=stamp)
    return point_cloud2.create_cloud_xyz32(header, [(x, y, CLOUD_HEIGHT) for x, y in points])


def clearing_scan(frame: str, stamp: TimeMsg, *, beams: int, clearing_range: float) -> LaserScan:
    """Return a full turn of rays, all at `clearing_range`.

    The costmap raytraces along each ray and clears the cells it crosses. The ranges are finite
    and inside `[range_min, range_max]`, so the costmap keeps them without `inf_is_valid`.

    Args:
        frame: Frame of the scan, the origin of the rays.
        stamp: Stamp of the scan.
        beams: Number of rays over the turn.
        clearing_range: Length of every ray, in meters.

    Returns:
        The scan.
    """
    increment = 2 * math.pi / beams
    return LaserScan(
        header=Header(frame_id=frame, stamp=stamp),
        angle_min=-math.pi,
        angle_max=-math.pi + (beams - 1) * increment,
        angle_increment=increment,
        range_min=0.0,
        range_max=clearing_range + 1.0,
        ranges=[clearing_range] * beams,
    )


def _string_array() -> ParameterDescriptor:
    return ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY)


class FleetFootprints(Node):
    """Publish the footprints of the other robots of the fleet, and the rays that clear them."""

    def __init__(self, parameter_overrides: list[Parameter] | None = None) -> None:
        """Read the parameters, then publish at `rate` Hz.

        Args:
            parameter_overrides: Parameter values set in code (tests).
        """
        super().__init__("fleet_footprints", parameter_overrides=parameter_overrides)
        robot = self.declare_parameter("robot_namespace", "").value
        fleet = self.declare_parameter("fleet", [""], _string_array()).value
        self.radius = (
            self.declare_parameter("footprint_radius", DEFAULT_FOOTPRINT_RADIUS).value
            + self.declare_parameter("padding", DEFAULT_PADDING).value
        )
        self.spacing = self.declare_parameter("point_spacing", DEFAULT_POINT_SPACING).value
        rate = self.declare_parameter("rate", DEFAULT_RATE).value
        self.lookahead = self.declare_parameter("lookahead", DEFAULT_LOOKAHEAD).value
        self.max_age = Duration(seconds=self.declare_parameter("max_age", DEFAULT_MAX_AGE).value)
        self.clearing_range = self.declare_parameter(
            "clearing_range", DEFAULT_CLEARING_RANGE
        ).value
        self.clearing_beams = self.declare_parameter(
            "clearing_beams", DEFAULT_CLEARING_BEAMS
        ).value
        self.frame = f"{robot}/base_footprint"
        self.others = other_robots([name for name in fleet if name], robot)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.footprints = self.create_publisher(
            PointCloud2, FOOTPRINTS_TOPIC, qos_profile_sensor_data
        )
        self.clearing = self.create_publisher(LaserScan, CLEARING_TOPIC, qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(
            f"Footprints of {', '.join(self.others) or 'no other robot'} "
            f"(radius {self.radius:.2f} m) in {self.frame}"
        )

    def _pose(
        self, parent: str, frame: str, time: Time | None = None
    ) -> tuple[Time, Pose2D] | None:
        """Return the pose of `frame` in `parent` at `time` (default: latest), None if unknown."""
        try:
            transform = self.tf_buffer.lookup_transform(parent, frame, time or Time())
        except TransformException:
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        pose = Pose2D(t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        return Time.from_msg(transform.header.stamp), pose

    def _velocity(self, robot: str, map_yaw: float) -> tuple[float, float]:
        """Return the velocity of `robot` in the map, zero while its odometry is too short."""
        odom, base = f"{robot}/odom", f"{robot}/base_footprint"
        after = self._pose(odom, base)
        if after is None or after[0].nanoseconds <= VELOCITY_WINDOW * 1e9:
            return (0.0, 0.0)
        before = self._pose(odom, base, after[0] - Duration(seconds=VELOCITY_WINDOW))
        if before is None:
            return (0.0, 0.0)
        return planar_velocity(before[1], after[1], VELOCITY_WINDOW, map_yaw=map_yaw)

    def publish(self) -> None:
        """Publish the discs of the other robots and the clearing rays, from the latest TF."""
        own = self._pose(GLOBAL_FRAME, self.frame)
        if own is None:
            self.get_logger().info(
                f"Waiting for {GLOBAL_FRAME} -> {self.frame}", throttle_duration_sec=10.0
            )
            return
        stamp, pose = own
        centres = []
        stale = []
        for name in self.others:
            other = self._pose(GLOBAL_FRAME, f"{name}/base_footprint")
            if other is None:
                continue
            if abs((other[0] - stamp).nanoseconds) > self.max_age.nanoseconds:
                stale.append(name)
                continue
            centres += swept_centres(
                (other[1].x, other[1].y),
                self._velocity(name, other[1].yaw),
                own=(pose.x, pose.y),
                lookahead=self.lookahead,
                # Two padded discs: the prediction never overlaps the robot's own footprint.
                keep_out=2 * self.radius,
            )
        if stale:
            self.get_logger().warning(
                f"No recent pose of {', '.join(stale)}: not in the costmaps, not avoided",
                throttle_duration_sec=10.0,
            )
        points = footprint_points(pose, centres, radius=self.radius, spacing=self.spacing)
        stamp_msg = stamp.to_msg()
        self.clearing.publish(
            clearing_scan(
                self.frame,
                stamp_msg,
                beams=self.clearing_beams,
                clearing_range=self.clearing_range,
            )
        )
        self.footprints.publish(footprint_cloud(points, self.frame, stamp_msg))


def main(args: list[str] | None = None) -> None:
    """Run the node until shutdown."""
    rclpy.init(args=args)
    node = FleetFootprints()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        with contextlib.suppress(Exception):
            rclpy.shutdown()
