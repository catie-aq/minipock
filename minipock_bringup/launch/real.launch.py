"""Run the real fleet of a fleet file: micro-ROS agent, robots, shared localization and Nav2."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from minipock_bringup.config import load_config, resolve_config_path
from minipock_bringup.launch_args import include, pick, robot_launch_arguments
from minipock_bringup.localization import fleet_localization
from minipock_bringup.nav2_params import REAL_PROFILE

USE_SIM_TIME = False
MICRO_ROS_PORT = "8888"
# The LD19 firmware sends 132-point sectors of about 94 degrees at 38 Hz. Matched one by one,
# a sector fits the map at several headings: the Cartographer pose jumped by 20 degrees on a
# robot at rest (minipock_0, 15/12). Cartographer gathers 4 sectors, a full turn.
ACCUMULATED_SCANS = 4


def _is_true(value: str) -> bool:
    return value.lower() in ("true", "1")


def _fleet(context: LaunchContext) -> list[Action]:
    """Return the robot actions of the fleet file given by `config`."""
    cfg = load_config(resolve_config_path(LaunchConfiguration("config").perform(context)))
    nav2_share = Path(get_package_share_directory("minipock_navigation2"))
    # Every real robot gets the cautious profile; nav2_params of the fleet file goes on top.
    robots = [
        robot_launch_arguments(robot, cfg, use_sim_time=USE_SIM_TIME, profile=REAL_PROFILE)
        for robot in cfg.robots
    ]
    actions: list[Action] = list(
        fleet_localization(
            [(args["namespace"], args["params_file"]) for args in robots],
            str(nav2_share / "map" / f"{cfg.map}.yaml"),
            use_sim_time=USE_SIM_TIME,
            slam=_is_true(LaunchConfiguration("slam").perform(context)),
            accumulated_scans=ACCUMULATED_SCANS,
        )
    )
    actions += [
        GroupAction(
            [
                include("minipock_description", "description.launch.py", pick(args, "mode")),
                include("minipock_bringup", "robot.launch.py", pick(args)),
                include("minipock_navigation2", "robot.launch.py", pick(args, "params_file")),
            ],
            scoped=True,
        )
        for args in robots
    ]
    actions.append(
        Node(
            condition=IfCondition(LaunchConfiguration("rviz")),
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(nav2_share / "rviz" / f"{cfg.rviz}.rviz")],
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    """Generate the launch description of the real fleet.

    The fleet file is read once; every node gets `use_sim_time: false`. One micro-ROS agent
    (UDP, port 8888) serves all the robots. The Nav2 parameters of each robot are common.yaml,
    the kinematics overlay, the cautious profile `real_<mode>.yaml`, then the `nav2_params`
    override of the fleet file, if any.

    Returns:
        The launch description. Arguments: `config` (path, or name of a file installed in
        `minipock_bringup/config`), `slam` (Cartographer builds the map, single robot) and
        `rviz`.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value="minipocks_real.yaml",
                description="Fleet file: path, or name of a file of minipock_bringup/config",
            ),
            DeclareLaunchArgument(
                "slam",
                default_value="false",
                description="Map with Cartographer (one robot) instead of the map server and AMCL",
            ),
            DeclareLaunchArgument("rviz", default_value="false", description="Start RViz"),
            SetParameter(name="use_sim_time", value=USE_SIM_TIME),
            Node(
                package="micro_ros_agent",
                executable="micro_ros_agent",
                name="micro_ros_agent",
                output="screen",
                arguments=["udp4", "--port", MICRO_ROS_PORT],
            ),
            OpaqueFunction(function=_fleet),
        ]
    )
