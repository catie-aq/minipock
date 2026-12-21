"""Tests for the Nav2 parameter rendering and the shared localization actions."""

import itertools
import math
from collections.abc import Iterable
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext, LaunchDescriptionEntity
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

from minipock_bringup.fleet_footprints import (
    CLEARING_TOPIC,
    CLOUD_HEIGHT,
    DEFAULT_CLEARING_RANGE,
    FOOTPRINTS_TOPIC,
)
from minipock_bringup.launch_args import fleet_footprints_node
from minipock_bringup.localization import localization_actions
from minipock_bringup.nav2_params import REAL_PROFILE, merge_params, render_params_file
from minipock_bringup.nav_benchmark import ROBOT_RADIUS

MODES = ("differential", "holonomic")

# Real robot limits, from the firmware (minipock_mbed-rbdc).
MAX_LINEAR_VELOCITY = 2.0
MAX_LINEAR_ACCEL = 0.7
MAX_LINEAR_DECEL = 3.4
MAX_ANGULAR_VELOCITY = 3 * math.pi
MAX_ANGULAR_ACCEL = math.pi


def _render(mode: str, override: str = "", profile: str = "", **pose: float) -> dict:
    """Render the parameters of `minipock_0` and read them back as a dictionary."""
    position = {"x": 1.5, "y": -2.0, "yaw": 0.5} | pose
    path = render_params_file(mode, "minipock_0", profile=profile, override=override, **position)
    return yaml.safe_load(Path(path).read_text())


def _params(params: dict, *keys: str) -> dict:
    """Return the `ros__parameters` of the node at `keys`."""
    node = params
    for key in keys:
        node = node[key]
    return node["ros__parameters"]


def test_merge_overlay_wins() -> None:
    assert merge_params({"a": {"b": 1, "c": 2}}, {"a": {"b": 3}}) == {"a": {"b": 3, "c": 2}}


def test_merge_keeps_common_keys() -> None:
    merged = merge_params({"a": 1, "b": {"c": 2}}, {"d": 4})
    assert merged == {"a": 1, "b": {"c": 2}, "d": 4}


def test_merge_replaces_lists() -> None:
    merged = merge_params({"a": {"l": [1, 2, 3]}}, {"a": {"l": [4]}})
    assert merged == {"a": {"l": [4]}}


def test_merge_does_not_modify_inputs() -> None:
    base = {"a": {"b": 1}}
    overlay = {"a": {"c": 2}}
    merge_params(base, overlay)
    assert base == {"a": {"b": 1}}
    assert overlay == {"a": {"c": 2}}


def test_merge_rejects_none() -> None:
    with pytest.raises(ValueError, match=r"a\.b"):
        merge_params({"a": {"b": 1}}, {"a": {"b": None}})


@pytest.mark.parametrize(
    ("base", "where"),
    [({}, r"new\.sub\.c"), ({"new": 1}, r"new\.sub\.c"), ({"new": {"x": 1}}, r"new\.sub\.c")],
)
def test_merge_rejects_none_in_new_subdictionary(base: dict, where: str) -> None:
    with pytest.raises(ValueError, match=where):
        merge_params(base, {"new": {"sub": {"c": None}}})


def test_merge_copies_new_subdictionary() -> None:
    overlay = {"new": {"sub": {"c": 1}}}
    merged = merge_params({}, overlay)
    assert merged == overlay
    merged["new"]["sub"]["c"] = 2
    assert overlay["new"]["sub"]["c"] == 1


@pytest.mark.parametrize("mode", MODES)
def test_frames_are_prefixed(mode: str) -> None:
    params = _render(mode)
    amcl = _params(params, "amcl")
    assert amcl["base_frame_id"] == "minipock_0/base_footprint"
    assert amcl["odom_frame_id"] == "minipock_0/odom"
    assert amcl["map_topic"] == "/map"
    assert _params(params, "local_costmap", "local_costmap")["global_frame"] == "minipock_0/odom"
    assert _params(params, "global_costmap", "global_costmap")["global_frame"] == "map"
    assert _params(params, "smoother_server")["robot_base_frame"] == "minipock_0/base_footprint"
    dump = yaml.safe_dump(params)
    for marker in ("<robot_namespace>", "<x>", "<y>", "<yaw>"):
        assert marker not in dump


@pytest.mark.parametrize(
    ("mode", "amcl_model", "mppi_model"),
    [
        ("differential", "nav2_amcl::DifferentialMotionModel", "DiffDrive"),
        ("holonomic", "nav2_amcl::OmniMotionModel", "Omni"),
    ],
)
def test_motion_models(mode: str, amcl_model: str, mppi_model: str) -> None:
    params = _render(mode)
    assert _params(params, "amcl")["robot_model_type"] == amcl_model
    assert _params(params, "controller_server")["FollowPath"]["motion_model"] == mppi_model


def test_holonomic_allows_lateral_velocity() -> None:
    holonomic = _render("holonomic")
    smoother = _params(holonomic, "velocity_smoother")
    controller = _params(holonomic, "controller_server")
    assert smoother["max_velocity"][1] > 0
    assert smoother["max_accel"][1] > 0
    assert controller["FollowPath"]["vy_max"] > 0
    assert controller["min_y_velocity_threshold"] < controller["FollowPath"]["vy_max"]

    differential = _render("differential")
    smoother = _params(differential, "velocity_smoother")
    assert smoother["max_velocity"][1] == 0
    assert _params(differential, "controller_server")["FollowPath"]["vy_max"] == 0


def test_holonomic_critics_without_heading_preference() -> None:
    # A holonomic robot keeps its heading on lateral and backward moves.
    critics = _params(_render("holonomic"), "controller_server")["FollowPath"]["critics"]
    assert "PreferForwardCritic" not in critics
    assert "PathAngleCritic" not in critics
    assert "TwirlingCritic" in critics
    differential = _params(_render("differential"), "controller_server")["FollowPath"]
    assert "PreferForwardCritic" in differential["critics"]


def test_initial_pose_rendered() -> None:
    amcl = _params(_render("differential", x=3.25, y=-1.5, yaw=1.2), "amcl")
    assert amcl["set_initial_pose"] is True
    assert amcl["initial_pose"]["x"] == pytest.approx(3.25)
    assert amcl["initial_pose"]["y"] == pytest.approx(-1.5)
    assert amcl["initial_pose"]["yaw"] == pytest.approx(1.2)


@pytest.mark.parametrize("mode", MODES)
def test_limits_within_robot_capabilities(mode: str) -> None:
    params = _render(mode)
    smoother = _params(params, "velocity_smoother")
    linear_max = [*smoother["max_velocity"][:2], *(-v for v in smoother["min_velocity"][:2])]
    assert all(v <= MAX_LINEAR_VELOCITY for v in linear_max)
    assert abs(smoother["max_velocity"][2]) <= MAX_ANGULAR_VELOCITY
    assert abs(smoother["min_velocity"][2]) <= MAX_ANGULAR_VELOCITY
    assert all(a <= MAX_LINEAR_ACCEL for a in smoother["max_accel"][:2])
    assert smoother["max_accel"][2] <= MAX_ANGULAR_ACCEL
    assert all(-d <= MAX_LINEAR_DECEL for d in smoother["max_decel"][:2])
    assert -smoother["max_decel"][2] <= MAX_ANGULAR_ACCEL

    mppi = _params(params, "controller_server")["FollowPath"]
    assert mppi["vx_max"] <= MAX_LINEAR_VELOCITY
    assert -mppi["vx_min"] <= MAX_LINEAR_VELOCITY
    assert mppi["vy_max"] <= MAX_LINEAR_VELOCITY
    assert mppi["wz_max"] <= MAX_ANGULAR_VELOCITY
    assert mppi["ax_max"] <= MAX_LINEAR_ACCEL
    assert mppi["ay_max"] <= MAX_LINEAR_ACCEL
    assert -mppi["ax_min"] <= MAX_LINEAR_DECEL
    assert -mppi["ay_min"] <= MAX_LINEAR_DECEL
    assert mppi["az_max"] <= MAX_ANGULAR_ACCEL

    behavior = _params(params, "behavior_server")
    assert behavior["max_rotational_vel"] <= MAX_ANGULAR_VELOCITY
    assert behavior["rotational_acc_lim"] <= MAX_ANGULAR_ACCEL


@pytest.mark.parametrize("mode", MODES)
def test_mppi_acceleration_symmetric(mode: str) -> None:
    # MPPI clips each sampled control to [v + ax_min * dt, v + ax_max * dt] around the measured
    # speed v; with |ax_min| > ax_max the averaged command falls below v at every cycle and the
    # robot stays near zero speed.
    mppi = _params(_render(mode), "controller_server")["FollowPath"]
    assert mppi["ax_min"] == -mppi["ax_max"]
    assert mppi["ay_min"] == -mppi["ay_max"]


# Simulated LD19 points per scan, and largest AMCL position error measured in simulation with the
# tuned parameters (office benchmark, docs/superpowers/specs/2026-11-25-nav2-tuning.md).
LIDAR_SAMPLES = 132
AMCL_POSITION_ERROR = 0.07


@pytest.mark.parametrize("mode", MODES)
def test_amcl_localization_settings(mode: str) -> None:
    params = _render(mode)
    amcl = _params(params, "amcl")
    assert amcl["max_beams"] == LIDAR_SAMPLES
    # Translation noise per radian of rotation: 0.2 spread the particles beyond what the laser
    # pulls back during turns in place.
    assert amcl["alpha4"] <= 0.05
    # likelihood_field adds up pz^3 per beam: with sigma_hit 0.2 a particle 0.1 m off kept 70 % of
    # the weight of an exact one and the estimate drifted up to 1.0 m in the office.
    assert amcl["sigma_hit"] <= 0.1
    assert amcl["update_min_d"] <= 0.1
    assert amcl["update_min_a"] <= 0.1
    checker = _params(params, "controller_server")["general_goal_checker"]
    assert checker["xy_goal_tolerance"] > AMCL_POSITION_ERROR


def test_real_collision_monitor_with_base_shift_correction() -> None:
    # Stops the robot when the odometry stalls: the TF lookup of the scan shift then fails.
    for mode in ("differential", "holonomic"):
        params = _render(mode, profile=REAL_PROFILE)
        assert _params(params, "collision_monitor")["base_shift_correction"] is True


# 2 cm of margin on each side of the real robot: its pose on the Cartographer map and the
# odometry err by a few cm, and MPPI drove the 0.17 m simulation radius along the walls.
REAL_ROBOT_RADIUS = 0.20


def test_real_holonomic_costmaps_keep_a_margin() -> None:
    params = _render("holonomic", profile=REAL_PROFILE)
    for costmap in ("local_costmap", "global_costmap"):
        node = _params(params, costmap, costmap)
        assert node["robot_radius"] == REAL_ROBOT_RADIUS
        inflation = node["inflation_layer"]
        clearance = NARROWEST_DOOR / 2.0 - node["robot_radius"]
        assert 252.0 * math.exp(-inflation["cost_scaling_factor"] * clearance) < 100.0, costmap


def test_real_collision_monitor_looks_as_far_as_simulation() -> None:
    # 2 s ahead slowed the robot near every wall of the office (0.6 m at 0.3 m/s).
    real = _params(_render("holonomic", profile=REAL_PROFILE), "collision_monitor")
    sim = _params(_render("holonomic"), "collision_monitor")
    key = "time_before_collision"
    assert real["FootprintApproach"][key] == sim["FootprintApproach"][key]


def test_real_holonomic_goal_tolerance_tighter_than_simulation() -> None:
    real = _params(_render("holonomic", profile=REAL_PROFILE), "controller_server")
    sim = _params(_render("holonomic"), "controller_server")
    tolerance = real["general_goal_checker"]["xy_goal_tolerance"]
    assert AMCL_POSITION_ERROR < tolerance < sim["general_goal_checker"]["xy_goal_tolerance"]


@pytest.mark.parametrize("mode", MODES)
def test_real_profile_keeps_cautious_amcl(mode: str) -> None:
    # Simulated odometry is exact and the simulated LiDAR has 0.01 m of noise; the real wheels
    # slip, the LD19 is noisier and the map less clean: the real profile keeps the values from
    # before the simulation tuning until they are measured on the robot.
    sim = _params(_render(mode), "amcl")
    real = _params(_render(mode, profile=REAL_PROFILE), "amcl")
    for key in ("alpha1", "alpha2", "alpha3", "alpha5", "sigma_hit", "update_min_a"):
        assert sim[key] <= 0.1, key
        assert real[key] == pytest.approx(0.2), key
    assert sim["update_min_d"] <= 0.1
    assert real["update_min_d"] == pytest.approx(0.25)
    assert sim["laser_model_type"] == "likelihood_field_prob"
    assert real["laser_model_type"] == "likelihood_field"


@pytest.mark.parametrize("mode", MODES)
def test_velocity_smoother_open_loop(mode: str) -> None:
    # In closed loop the smoother output is the measured velocity plus a bounded change, never
    # clamped to max_velocity: a glitch of the odometry twist (gz-sim OdometryPublisher reports
    # about 62 rad/s when the yaw crosses -2*pi/3) reaches cmd_vel as is.
    assert _params(_render(mode), "velocity_smoother")["feedback"] == "OPEN_LOOP"


@pytest.mark.parametrize("mode", MODES)
def test_controller_and_smoother_agree(mode: str) -> None:
    params = _render(mode)
    mppi = _params(params, "controller_server")["FollowPath"]
    smoother = _params(params, "velocity_smoother")
    assert [mppi["vx_max"], mppi["vy_max"], mppi["wz_max"]] == smoother["max_velocity"]
    assert mppi["vx_min"] == smoother["min_velocity"][0]
    assert mppi["wz_max"] == _params(params, "behavior_server")["max_rotational_vel"]


@pytest.mark.parametrize("mode", MODES)
def test_override_applied(mode: str, tmp_path: Path) -> None:
    override = tmp_path / "slow.yaml"
    override.write_text(
        yaml.safe_dump({"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.3}}}})
    )
    params = _render(mode, override=str(override))
    mppi = _params(params, "controller_server")["FollowPath"]
    assert mppi["vx_max"] == pytest.approx(0.3)
    assert "motion_model" in mppi


def test_override_by_installed_name() -> None:
    params = _render("differential", override="holonomic.yaml")
    assert _params(params, "amcl")["robot_model_type"] == "nav2_amcl::OmniMotionModel"


def test_override_unknown_rejected() -> None:
    with pytest.raises(ValueError, match=r"does_not_exist\.yaml"):
        _render("differential", override="does_not_exist.yaml")


def test_unknown_mode_rejected() -> None:
    with pytest.raises(ValueError, match="ackermann"):
        _render("ackermann")


def _expand(entities: Iterable[LaunchDescriptionEntity], context: LaunchContext) -> list[Node]:
    """Visit launch entities like `ros2 launch` would, without starting any process."""
    nodes = []
    for entity in entities:
        if isinstance(entity, Node):
            entity._perform_substitutions(context)
            nodes.append(entity)
        else:
            nodes.extend(_expand(entity.visit(context) or [], context))
    return nodes


class _LaunchParamsLoader(yaml.SafeLoader):
    """Safe loader that also reads the tuples launch_ros writes in parameter files."""


_LaunchParamsLoader.add_constructor(
    "tag:yaml.org,2002:python/tuple",
    lambda loader, node: loader.construct_sequence(node),
)


def _param_files(node: Node, context: LaunchContext) -> list[dict]:
    """Return the content of every parameter file passed to a node."""
    context.extend_locals({"ros_specific_arguments": {"name": "", "ns": ""}})
    args = [perform_substitutions(context, part) for part in node.cmd]
    contents = []
    for flag, value in itertools.pairwise(args):
        if flag == "--params-file":
            loader = _LaunchParamsLoader(Path(value).read_text())
            try:
                contents.append(loader.get_single_data())
            finally:
                loader.dispose()
    return contents


def _dict_parameters(node: Node, context: LaunchContext) -> dict:
    """Return the parameters a node receives through generated parameter files."""
    params: dict = {}
    for content in _param_files(node, context):
        for rules in content.values():
            params.update(rules.get("ros__parameters", {}))
    return params


def test_localization_actions(tmp_path: Path) -> None:
    robots = [
        (namespace, render_params_file("differential", namespace, 0.0, 0.0, 0.0))
        for namespace in ("minipock_0", "minipock_1")
    ]
    map_yaml = str(tmp_path / "map.yaml")
    context = LaunchContext()
    nodes = _expand(localization_actions(robots, map_yaml, use_sim_time=True), context)

    map_servers = [node for node in nodes if node.node_executable == "map_server"]
    assert [node.node_name for node in map_servers] == ["/map_server"]
    map_params = _dict_parameters(map_servers[0], context)
    assert map_params["yaml_filename"] == map_yaml
    assert map_params["topic_name"] == "/map"
    assert map_params["frame_id"] == "map"

    amcls = [node for node in nodes if node.node_executable == "amcl"]
    assert [node.node_name for node in amcls] == ["/minipock_0/amcl", "/minipock_1/amcl"]
    assert [node.expanded_node_namespace for node in amcls] == ["/minipock_0", "/minipock_1"]
    for amcl, namespace in zip(amcls, ("minipock_0", "minipock_1"), strict=True):
        assert ("/tf", "/tf") in amcl.expanded_remapping_rules
        assert ("/tf_static", "/tf_static") in amcl.expanded_remapping_rules
        nested = [
            content[namespace]["amcl"]["ros__parameters"]
            for content in _param_files(amcl, context)
            if namespace in content
        ]
        assert len(nested) == 1
        assert nested[0]["map_topic"] == "/map"
        assert nested[0]["base_frame_id"] == f"{namespace}/base_footprint"
        assert nested[0]["odom_frame_id"] == f"{namespace}/odom"

    managers = {
        node.node_name: _dict_parameters(node, context)
        for node in nodes
        if node.node_executable == "lifecycle_manager"
    }
    assert sorted(managers) == [
        "/lifecycle_manager_map",
        "/minipock_0/lifecycle_manager_localization",
        "/minipock_1/lifecycle_manager_localization",
    ]
    assert managers["/lifecycle_manager_map"]["node_names"] == ["map_server"]
    assert managers["/minipock_0/lifecycle_manager_localization"]["node_names"] == ["amcl"]
    assert managers["/minipock_1/lifecycle_manager_localization"]["node_names"] == ["amcl"]
    for params in managers.values():
        assert params["autostart"] is True
        assert "bond_timeout" not in params
    assert all(_dict_parameters(node, context)["use_sim_time"] is True for node in nodes)


@pytest.mark.parametrize("mode", MODES)
def test_benchmark_robot_radius_matches_costmaps(mode: str) -> None:
    # The benchmark clearance column is the scan range minus this radius.
    params = _render(mode)
    for costmap in ("local_costmap", "global_costmap"):
        assert _params(params, costmap, costmap)["robot_radius"] == ROBOT_RADIUS


# Narrowest door of the office benchmark, free width on the map.
NARROWEST_DOOR = 0.65


@pytest.mark.parametrize("mode", MODES)
def test_inflation_cost_low_in_doors(mode: str) -> None:
    # With a cost of about 150 at the centre of a 0.65 to 0.70 m door (factor 3.0), MPPI stayed at
    # a standstill before the door. Nav2 inflation: 252 * exp(-factor * (distance - radius)).
    params = _render(mode)
    for costmap in ("local_costmap", "global_costmap"):
        node = _params(params, costmap, costmap)
        inflation = node["inflation_layer"]
        distance = NARROWEST_DOOR / 2.0
        clearance = distance - node["robot_radius"]
        cost = 252.0 * math.exp(-inflation["cost_scaling_factor"] * clearance)
        assert cost < 100.0, costmap
        assert inflation["inflation_radius"] > distance, costmap


# Top speeds of the real robots: the firmware keeps the last command when the commands stop, so a
# lost link leaves the robot this far further per second. Both robots run at 0.5 m/s with Regulated
# Pure Pursuit (validated on the robots, 15/12).
REAL_MAX_LINEAR_VELOCITY = {"differential": 0.5, "holonomic": 0.5}
REAL_MAX_ANGULAR_VELOCITY = 1.0
RPP_PLUGIN = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"


def _is_rpp(follow_path: dict) -> bool:
    return follow_path.get("plugin") == RPP_PLUGIN


def test_unknown_profile_rejected() -> None:
    with pytest.raises(ValueError, match="lab"):
        _render("differential", profile="lab")


def test_override_goes_over_the_real_profile(tmp_path: Path) -> None:
    # The nav2_params override of a real fleet file still tunes one robot, over the profile.
    override = tmp_path / "slower.yaml"
    override.write_text(
        yaml.safe_dump({"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.2}}}})
    )
    params = _render("holonomic", override=str(override), profile=REAL_PROFILE)
    assert _params(params, "controller_server")["FollowPath"]["vx_max"] == pytest.approx(0.2)
    assert _params(params, "amcl")["laser_model_type"] == "likelihood_field"


@pytest.mark.parametrize("mode", MODES)
def test_real_profile_slower_than_simulation(mode: str) -> None:
    real = _render(mode, profile=REAL_PROFILE)
    sim = _render(mode)
    real_follow = _params(real, "controller_server")["FollowPath"]
    sim_mppi = _params(sim, "controller_server")["FollowPath"]
    top_speed = REAL_MAX_LINEAR_VELOCITY[mode]
    if _is_rpp(real_follow):
        assert real_follow["desired_linear_vel"] <= min(sim_mppi["vx_max"], top_speed)
        assert real_follow["rotate_to_heading_angular_vel"] <= REAL_MAX_ANGULAR_VELOCITY
        assert real_follow["allow_reversing"] is False
    else:
        # Upper and lower bounds alike: reversing and braking bounds compared in absolute value.
        bounds = ("vx_max", "vx_min", "vy_max", "wz_max", "ax_max", "ax_min", "ay_max", "ay_min")
        for key in bounds:
            assert abs(real_follow[key]) <= abs(sim_mppi[key]), key
        assert real_follow["vx_max"] <= top_speed
        assert real_follow["vy_max"] <= top_speed
        assert -real_follow["vx_min"] <= top_speed
        assert real_follow["wz_max"] <= REAL_MAX_ANGULAR_VELOCITY
    smoother = _params(real, "velocity_smoother")
    sim_smoother = _params(sim, "velocity_smoother")
    for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
        for axis, (value, sim_value) in enumerate(
            zip(smoother[key], sim_smoother[key], strict=True)
        ):
            assert abs(value) <= abs(sim_value), (key, axis)
    assert max(smoother["max_velocity"][:2]) <= top_speed
    assert max(-v for v in smoother["min_velocity"][:2]) <= top_speed
    assert smoother["max_velocity"][2] <= REAL_MAX_ANGULAR_VELOCITY


@pytest.mark.parametrize("mode", MODES)
def test_real_profile_consistent(mode: str) -> None:
    # The controller, the velocity smoother and the behaviors share the same limits.
    params = _render(mode, profile=REAL_PROFILE)
    follow = _params(params, "controller_server")["FollowPath"]
    smoother = _params(params, "velocity_smoother")
    max_rotational_vel = _params(params, "behavior_server")["max_rotational_vel"]
    assert max_rotational_vel == smoother["max_velocity"][2]
    if _is_rpp(follow):
        assert follow["desired_linear_vel"] == smoother["max_velocity"][0]
        assert follow["rotate_to_heading_angular_vel"] <= smoother["max_velocity"][2]
        assert follow["max_angular_accel"] <= smoother["max_accel"][2]
        return
    assert [follow["vx_max"], follow["vy_max"], follow["wz_max"]] == smoother["max_velocity"]
    assert follow["vx_min"] == smoother["min_velocity"][0]
    assert follow["wz_max"] == max_rotational_vel
    assert follow["ax_min"] == -follow["ax_max"]
    assert follow["ay_min"] == -follow["ay_max"]
    assert smoother["max_accel"][0] == follow["ax_max"]


# The real differential robot needs about 0.6 s to reverse its rotation (firmware angular
# acceleration pi rad/s2). With a 0.25 m lookahead, RPP steering saturated at +-1 rad/s and the
# robot zigzagged around the plan; MPPI never commanded more than 0.10 m/s on that robot. The real
# holonomic robot reaches a commanded speed 0.3 to 0.5 s late: MPPI overshot its goals by 0.4 to
# 0.7 m there.
RPP_MIN_LOOKAHEAD = 0.5


@pytest.mark.parametrize("mode", MODES)
def test_real_robots_use_regulated_pure_pursuit(mode: str) -> None:
    params = _render(mode, profile=REAL_PROFILE)
    follow = _params(params, "controller_server")["FollowPath"]
    assert _is_rpp(follow)
    assert follow["min_lookahead_dist"] >= RPP_MIN_LOOKAHEAD
    assert follow["min_lookahead_dist"] <= follow["lookahead_dist"] <= follow["max_lookahead_dist"]
    # In-place rotations only for large heading errors: each one overshot by 25 to 40 degrees.
    assert follow["rotate_to_heading_min_angle"] > math.pi / 4
    assert follow["use_collision_detection"] is True
    # RPP never commands a lateral velocity: the smoother keeps the holonomic robot at vy = 0.
    smoother = _params(params, "velocity_smoother")
    assert smoother["max_velocity"][1] == smoother["min_velocity"][1] == 0.0
    # The simulation keeps MPPI.
    assert not _is_rpp(_params(_render(mode), "controller_server")["FollowPath"])


# Stopping distance at the top speed: reaction time (scan period 0.1 s, local costmap update
# 0.2 s, control period 0.05 s) plus braking at the MPPI deceleration bound (|ax_min|).
REACTION_TIME = 0.35
# Smallest obstacle the 132-point LD19 must hit with at least one ray (a table or chair leg).
SMALL_OBSTACLE = 0.05


@pytest.mark.parametrize("mode", MODES)
def test_stopping_distance_within_lidar_reach(mode: str) -> None:
    params = _render(mode)
    mppi = _params(params, "controller_server")["FollowPath"]
    speed = max(mppi["vx_max"], mppi["vy_max"])
    stopping = speed * REACTION_TIME + speed**2 / (2.0 * -mppi["ax_min"])
    # Beyond this range two rays of the LD19 are farther apart than a small obstacle.
    reach = SMALL_OBSTACLE / (2.0 * math.pi / LIDAR_SAMPLES)
    assert stopping < reach
    local = _params(params, "local_costmap", "local_costmap")
    assert stopping < min(local["width"], local["height"]) / 2.0


def _assert_horizon_within_local_costmap(params: dict) -> None:
    """Check that MPPI trajectories at the top speed stay inside the local costmap.

    CostCritic scores a point outside the local costmap as a collision (the local costmap does
    not track unknown space): a horizon longer than the half-width discards the trajectories
    that keep the top speed. Worst case: top speed in x and y at once, in any heading, and the
    robot off the window centre by the distance driven between two updates plus one cell.
    """
    mppi = _params(params, "controller_server")["FollowPath"]
    local = _params(params, "local_costmap", "local_costmap")
    speed = math.hypot(max(mppi["vx_max"], -mppi["vx_min"]), mppi["vy_max"])
    horizon = mppi["time_steps"] * mppi["model_dt"] * speed
    margin = speed / local["update_frequency"] + local["resolution"]
    assert horizon + margin <= min(local["width"], local["height"]) / 2.0


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("profile", ["", REAL_PROFILE])
def test_mppi_horizon_within_local_costmap(mode: str, profile: str) -> None:
    _assert_horizon_within_local_costmap(_render(mode, profile=profile))


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("profile", ["", REAL_PROFILE])
@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_costmaps_see_the_other_robots(mode: str, profile: str, costmap: str) -> None:
    rendered = _render(mode, profile=profile)
    params = _params(rendered, costmap, costmap)
    plugins = params["plugins"]
    # Before the inflation layer, which inflates only the layers above it.
    assert plugins.index("fleet_layer") < plugins.index("inflation_layer")
    layer = params["fleet_layer"]
    assert layer["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert layer["observation_sources"].split() == ["footprints", "clearing"]
    footprints, clearing = layer["footprints"], layer["clearing"]
    assert footprints["topic"] == f"/minipock_0/{FOOTPRINTS_TOPIC}"
    assert footprints["data_type"] == "PointCloud2"
    assert (footprints["marking"], footprints["clearing"]) == (True, False)
    assert clearing["topic"] == f"/minipock_0/{CLEARING_TOPIC}"
    assert clearing["data_type"] == "LaserScan"
    assert (clearing["marking"], clearing["clearing"]) == (False, True)
    # The points are clear of the height limits of the source and of the layer itself (0 to 2 m by
    # default): at height 0, the holonomic robot, 1e-6 m under the map, dropped every disc.
    for limits in (footprints, layer):
        assert limits.get("min_obstacle_height", 0.0) + 0.05 <= CLOUD_HEIGHT
        assert limits.get("max_obstacle_height", 2.0) - 0.05 >= CLOUD_HEIGHT
    # A disc marked at one update is cleared at the next: the rays reach past the marking range
    # by the distance the robot drives between two updates, and the node's rays are long enough.
    vx, vy, _ = _params(rendered, "velocity_smoother")["max_velocity"]
    driven = math.hypot(vx, vy) / params["update_frequency"]
    assert clearing["raytrace_max_range"] >= footprints["obstacle_max_range"] + driven
    assert clearing["raytrace_max_range"] <= DEFAULT_CLEARING_RANGE


def test_fleet_footprints_node() -> None:
    context = LaunchContext()
    fleet = ["minipock_0", "minipock_1"]
    (node,) = _expand([fleet_footprints_node("minipock_1", fleet, use_sim_time=True)], context)
    assert node.node_package == "minipock_bringup"
    assert node.node_executable == "fleet_footprints"
    assert node.node_name == "/minipock_1/fleet_footprints"
    params = _dict_parameters(node, context)
    assert params["robot_namespace"] == "minipock_1"
    assert list(params["fleet"]) == fleet
    assert params["use_sim_time"] is True
