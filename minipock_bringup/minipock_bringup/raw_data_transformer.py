"""Shape the raw odometry and scan of a real MiniPock into standard ROS messages and TF."""

import contextlib
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from minipock_bringup.odometry import (
    POSE_VARIANCES,
    TWIST_VARIANCES,
    Pose2D,
    body_twist,
    diagonal_covariance,
    yaw_from_quaternion,
)

_WARN_PERIOD = 5.0


_POSE_COVARIANCE = diagonal_covariance(POSE_VARIANCES)
_TWIST_COVARIANCE = diagonal_covariance(TWIST_VARIANCES)


def _pose_2d(msg: PoseStamped) -> Pose2D:
    orientation = msg.pose.orientation
    yaw = yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w)
    return Pose2D(msg.pose.position.x, msg.pose.position.y, yaw)


def odometry_message(
    msg: PoseStamped, twist: tuple[float, float, float], odom_frame: str, base_frame: str
) -> Odometry:
    """Return the `Odometry` of a firmware pose and the body-frame twist computed from it.

    Args:
        msg: Firmware pose, stamped by the firmware.
        twist: `(vx, vy, wz)` in the robot frame.
        odom_frame: Frame of the pose.
        base_frame: Frame moved by the odometry.

    Returns:
        The message, with the stamp of `msg` and the diagonal covariances of
        `minipock_bringup.odometry`.
    """
    odom = Odometry()
    odom.header = Header(stamp=msg.header.stamp, frame_id=odom_frame)
    odom.child_frame_id = base_frame
    odom.pose.pose = msg.pose
    odom.pose.covariance = _POSE_COVARIANCE
    odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = twist
    odom.twist.covariance = _TWIST_COVARIANCE
    return odom


def transform_message(odom: Odometry) -> TransformStamped:
    """Return the `odom -> base` transform of an `Odometry`, with its own header."""
    transform = TransformStamped()
    transform.header = Header(stamp=odom.header.stamp, frame_id=odom.header.frame_id)
    transform.child_frame_id = odom.child_frame_id
    position = odom.pose.pose.position
    transform.transform.translation.x = position.x
    transform.transform.translation.y = position.y
    transform.transform.translation.z = position.z
    transform.transform.rotation = odom.pose.pose.orientation
    return transform


SelfMask = tuple[float, float, float]
"""`(min_angle, max_angle, max_range)`: the LiDAR points of the robot itself, in radians and m."""

_ANGLE_EPSILON = 1e-6


def scan_message(msg: LaserScan, frame: str, self_mask: SelfMask | None) -> LaserScan:
    """Return the firmware scan with its frame replaced and the robot's own points removed.

    Args:
        msg: Firmware scan, changed in place.
        frame: Frame written in the scan.
        self_mask: Points with an angle (modulo 2 pi) in `[min_angle, max_angle)` closer than
            `max_range` are set to 0, under `range_min`: the consumers (costmaps,
            collision_monitor, AMCL, Cartographer) skip them. `None` keeps every point.

    Returns:
        `msg`.
    """
    msg.header.frame_id = frame
    if self_mask is not None:
        min_angle, max_angle, max_range = self_mask
        ranges = list(msg.ranges)
        for i, distance in enumerate(ranges):
            angle = (msg.angle_min + i * msg.angle_increment) % (2 * math.pi)
            inside = min_angle - _ANGLE_EPSILON <= angle < max_angle - _ANGLE_EPSILON
            if inside and distance < max_range:
                ranges[i] = 0.0
        msg.ranges = ranges
    return msg


def _seconds(msg: LaserScan) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TurnAssembler:
    """Gather the LiDAR sectors of the firmware into full 360 degree turns.

    The firmware publishes the LD19 by sectors of about 94 degrees at 38 Hz. A consumer that
    keeps only the latest scan (collision_monitor) sees a quarter of the robot surroundings at a
    time. The sectors are written into fixed bins over [0, 2 pi), and a full turn is returned once
    the sectors added since the previous one span 2 pi, as the 360 degree scan of the simulation.
    """

    def __init__(self, max_gap: float = 0.5) -> None:
        """Create an empty assembler.

        Args:
            max_gap: Seconds between two sectors above which the partial turn is dropped: its
                points would be stale.
        """
        self._max_gap = max_gap
        self._bins = 0
        self._ranges: list[float] = []
        self._intensities: list[float] = []
        self._covered = 0.0
        self._first_stamp: float | None = None
        self._last_stamp: float | None = None
        self._range_min = math.inf
        self._range_max = 0.0

    def _reset(self) -> None:
        self._ranges = [0.0] * self._bins
        self._intensities = [0.0] * self._bins
        self._covered = 0.0
        self._first_stamp = None
        self._range_min = math.inf
        self._range_max = 0.0

    def add(self, msg: LaserScan) -> LaserScan | None:
        """Add one sector and return the full turn it completes, if any.

        Args:
            msg: Sector with `angle_max > angle_min`, frame already set. Its angles may exceed
                2 pi.

        Returns:
            The full turn (stamp and frame of `msg`, `angle_min` 0, one bin per firmware
            increment, 0 where no point fell in this turn), or `None`.
        """
        if not self._bins:
            self._bins = max(1, round(2 * math.pi / msg.angle_increment))
            self._reset()
        stamp = _seconds(msg)
        if self._last_stamp is not None and abs(stamp - self._last_stamp) > self._max_gap:
            self._reset()
        self._last_stamp = stamp
        if self._first_stamp is None:
            self._first_stamp = stamp

        width = 2 * math.pi / self._bins
        with_intensities = len(msg.intensities) == len(msg.ranges)
        for i, distance in enumerate(msg.ranges):
            angle = (msg.angle_min + i * msg.angle_increment) % (2 * math.pi)
            index = round(angle / width) % self._bins
            self._ranges[index] = distance
            if with_intensities:
                self._intensities[index] = msg.intensities[i]
        self._covered += msg.angle_max - msg.angle_min + msg.angle_increment
        self._range_min = min(self._range_min, msg.range_min)
        self._range_max = max(self._range_max, msg.range_max)
        if self._covered < 2 * math.pi - width / 2:
            return None

        turn = LaserScan()
        turn.header = Header(stamp=msg.header.stamp, frame_id=msg.header.frame_id)
        turn.angle_min = 0.0
        turn.angle_increment = width
        turn.angle_max = (self._bins - 1) * width
        turn.time_increment = 0.0
        turn.scan_time = stamp - self._first_stamp
        turn.range_min = self._range_min
        turn.range_max = self._range_max
        turn.ranges = self._ranges
        turn.intensities = self._intensities if with_intensities else []
        self._reset()
        return turn


class RawDataTransformer(Node):
    """Republish the firmware topics of one robot, in the robot namespace.

    Inputs: `odom_raw` (`PoseStamped`, pose of the robot in its odometry frame) and `scan_raw`
    (`LaserScan`, sectors of a turn). Outputs: `odom` (`Odometry`, pose and body-frame twist),
    `scan` (full 360 degree turns assembled from the sectors, see `TurnAssembler`, with the stamp
    of their newest sector, frame set to `scan_frame_id`, robot's own points removed, see
    `self_mask_*`) and the `<ns>/odom -> <ns>/base_footprint` transform.
    """

    def __init__(self) -> None:
        """Declare the parameters and create the subscriptions, publishers and TF broadcaster."""
        super().__init__("raw_data_transformer")
        prefix = self.get_namespace().strip("/")
        prefix = f"{prefix}/" if prefix else ""
        self._odom_frame = self._declare_frame(
            "odom_frame_id", f"{prefix}odom", "Frame of the odometry pose"
        )
        self._base_frame = self._declare_frame(
            "base_frame_id", f"{prefix}base_footprint", "Robot frame moved by the odometry"
        )
        # The firmware still stamps its scans `lds_01_link`: the frame is replaced.
        self._scan_frame = self._declare_frame(
            "scan_frame_id", f"{prefix}lidar_link", "Frame written in the republished scans"
        )
        # Part of the robot hides the LiDAR in one sector: those points are removed, closer
        # obstacles elsewhere stay visible. self_mask_range 0 keeps every point.
        mask = [
            self.declare_parameter(
                name,
                0.0,
                ParameterDescriptor(
                    description=description, type=ParameterType.PARAMETER_DOUBLE, read_only=True
                ),
            ).value
            for name, description in (
                ("self_mask_min_angle", "Start of the sector hidden by the robot, in radians"),
                ("self_mask_max_angle", "End of the sector hidden by the robot, in radians"),
                ("self_mask_range", "Points of that sector closer than this are removed, in m"),
            )
        ]
        self._self_mask: SelfMask | None = tuple(mask) if mask[2] > 0 else None

        self._odom_publisher = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self._scan_publisher = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._previous: tuple[Pose2D, Time] | None = None
        self._turns = TurnAssembler()

        self.create_subscription(PoseStamped, "odom_raw", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan_raw", self._on_scan, qos_profile_sensor_data)

    def _declare_frame(self, name: str, default: str, description: str) -> str:
        descriptor = ParameterDescriptor(
            description=description, type=ParameterType.PARAMETER_STRING, read_only=True
        )
        return self.declare_parameter(name, default, descriptor).value

    def _on_odom(self, msg: PoseStamped) -> None:
        pose = _pose_2d(msg)
        stamp = Time.from_msg(msg.header.stamp)
        twist = (0.0, 0.0, 0.0)
        if self._previous is not None:
            previous_pose, previous_stamp = self._previous
            dt = (stamp - previous_stamp).nanoseconds * 1e-9
            if dt <= 0:
                # Equal or backward stamps: the firmware clock is not synchronized (micro-ROS
                # time sync lost or not done). The message is dropped: Cartographer aborts on
                # two odometries with the same time.
                self.get_logger().warning(
                    f"Odometry stamp did not move forward (dt = {dt:.3f} s): message dropped; "
                    "check the firmware time synchronization",
                    throttle_duration_sec=_WARN_PERIOD,
                )
                return
            twist = body_twist(previous_pose, pose, dt)
        self._previous = (pose, stamp)

        odom = odometry_message(msg, twist, self._odom_frame, self._base_frame)
        self._tf_broadcaster.sendTransform(transform_message(odom))
        self._odom_publisher.publish(odom)

    def _on_scan(self, msg: LaserScan) -> None:
        if msg.angle_max <= msg.angle_min:
            self.get_logger().warning(
                "Dropping a scan with angle_max <= angle_min", throttle_duration_sec=_WARN_PERIOD
            )
            return
        if not msg.ranges or msg.range_max <= msg.range_min:
            # The firmware sometimes sends an empty scan with range_min = range_max = 0.
            self.get_logger().warning(
                "Dropping an empty scan or one with range_max <= range_min",
                throttle_duration_sec=_WARN_PERIOD,
            )
            return
        turn = self._turns.add(scan_message(msg, self._scan_frame, self._self_mask))
        if turn is not None:
            self._scan_publisher.publish(turn)


def main(args: list[str] | None = None) -> None:
    """Run the node until shutdown.

    Args:
        args: Command line arguments for rclpy.
    """
    rclpy.init(args=args)
    node = RawDataTransformer()
    with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
        rclpy.spin(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
