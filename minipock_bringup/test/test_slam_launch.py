"""Construction of the entry launches (no process started): `slam:=true`, Nav2 profiles."""

import importlib.util
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from types import ModuleType
from unittest.mock import patch

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

from minipock_bringup.launch_args import FASTDDS_PROFILE_VARIABLE
from minipock_bringup.localization import MAP_TOPIC, slam_actions

DATA = Path(__file__).parent / "data"
LAUNCH_DIR = Path(get_package_share_directory("minipock_bringup")) / "launch"


def _launch_module(name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, LAUNCH_DIR / f"{name}.launch.py")
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _one_robot_fleet(tmp_path: Path) -> str:
    content = yaml.safe_load((DATA / "two_robots.yaml").read_text())
    first = next(iter(content["fleet"]))
    content["fleet"] = {first: content["fleet"][first]}
    path = tmp_path / "one_robot.yaml"
    path.write_text(yaml.safe_dump(content))
    return str(path)


def _flatten(actions: list[Action]) -> list[Action]:
    flat = []
    for action in actions:
        flat.append(action)
        if isinstance(action, GroupAction):
            flat += _flatten(action.get_sub_entities())
    return flat


def _fleet_actions(launch: str, config: str, *, slam: str) -> list[Action]:
    context = LaunchContext()
    context.launch_configurations.update(
        {"config": config, "slam": slam, "rviz": "false", "headless": "true"}
    )
    return _flatten(_launch_module(launch)._fleet(context))


def _packages(actions: list[Action]) -> set[str]:
    return {action.node_package for action in actions if isinstance(action, Node)}


def _includes(actions: list[Action]) -> dict[str, IncludeLaunchDescription]:
    """Return the includes by launch file name (loading each file expands its location)."""
    includes = {}
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            source.get_launch_description(LaunchContext())
            includes[Path(source.location).name] = action
    return includes


def _include_arguments(action: IncludeLaunchDescription) -> dict[str, str]:
    context = LaunchContext()

    def text(value: object) -> str:
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    return {text(key): text(value) for key, value in action.launch_arguments}


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_slam_replaces_map_server_and_amcl(launch: str, tmp_path: Path) -> None:
    actions = _fleet_actions(launch, _one_robot_fleet(tmp_path), slam="true")
    packages = _packages(actions)
    assert "nav2_map_server" not in packages
    assert "nav2_amcl" not in packages
    includes = _includes(actions)
    assert "cartographer.launch.py" in includes
    assert _include_arguments(includes["cartographer.launch.py"]) == {
        "namespace": "minipock_0",
        "use_sim_time": "true" if launch == "sim" else "false",
        "map_topic": MAP_TOPIC,
        "start_rviz": "false",
    }
    # Nav2 still runs for the robot, on the map Cartographer publishes.
    assert "robot.launch.py" in includes


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_default_localizes_on_the_map(launch: str) -> None:
    actions = _fleet_actions(launch, str(DATA / "two_robots.yaml"), slam="false")
    packages = _packages(actions)
    assert {"nav2_map_server", "nav2_amcl"} <= packages
    assert "cartographer.launch.py" not in _includes(actions)


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_slam_rejects_several_robots(launch: str) -> None:
    with pytest.raises(ValueError, match=r"single robot, the fleet has 2"):
        _fleet_actions(launch, str(DATA / "two_robots.yaml"), slam="true")


def test_slam_actions_need_one_robot() -> None:
    with pytest.raises(ValueError, match="minipock_0, minipock_1"):
        slam_actions(["minipock_0", "minipock_1"], use_sim_time=True)
    with pytest.raises(ValueError, match="has 0"):
        slam_actions([], use_sim_time=True)


def _nav2_params(actions: list[Action]) -> dict[str, dict]:
    """Return the rendered Nav2 parameters of each robot, by namespace."""
    params = {}
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            arguments = _include_arguments(action)
            if "params_file" in arguments:
                content = yaml.safe_load(Path(arguments["params_file"]).read_text())
                params[arguments["namespace"]] = content
    return params


def _fleet_with_override(tmp_path: Path) -> str:
    """Write two_robots.yaml with a nav2_params override for minipock_0 (vx_max 0.2)."""
    (tmp_path / "slower.yaml").write_text(
        yaml.safe_dump({"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.2}}}})
    )
    content = yaml.safe_load((DATA / "two_robots.yaml").read_text())
    content["fleet"]["0"]["nav2_params"] = "slower.yaml"
    path = tmp_path / "fleet.yaml"
    path.write_text(yaml.safe_dump(content))
    return str(path)


def test_real_launch_applies_the_cautious_profile() -> None:
    # two_robots.yaml has no nav2_params: the real launch applies the profile by itself.
    params = _nav2_params(_fleet_actions("real", str(DATA / "two_robots.yaml"), slam="false"))
    assert sorted(params) == ["minipock_0", "minipock_1"]
    # minipock_0 is holonomic, minipock_1 differential: both at 0.5 m/s (Regulated Pure Pursuit).
    for name, top_speed in (("minipock_0", 0.5), ("minipock_1", 0.5)):
        robot = params[name]
        smoother = robot["velocity_smoother"]["ros__parameters"]
        amcl = robot["amcl"]["ros__parameters"]
        assert smoother["max_velocity"][0] == pytest.approx(top_speed)
        assert smoother["max_velocity"][2] == pytest.approx(1.0)
        assert amcl["laser_model_type"] == "likelihood_field"
        assert amcl["update_min_d"] == pytest.approx(0.25)


def test_real_launch_override_goes_over_the_profile(tmp_path: Path) -> None:
    params = _nav2_params(_fleet_actions("real", _fleet_with_override(tmp_path), slam="false"))
    tuned = params["minipock_0"]
    assert tuned["controller_server"]["ros__parameters"]["FollowPath"]["vx_max"] == pytest.approx(
        0.2
    )
    assert tuned["amcl"]["ros__parameters"]["laser_model_type"] == "likelihood_field"


@pytest.mark.parametrize("config", ["two_robots", "override"])
def test_sim_launch_never_applies_the_real_profile(config: str, tmp_path: Path) -> None:
    fleet = (
        str(DATA / "two_robots.yaml") if config == "two_robots" else _fleet_with_override(tmp_path)
    )
    params = _nav2_params(_fleet_actions("sim", fleet, slam="false"))
    assert sorted(params) == ["minipock_0", "minipock_1"]
    assert params["minipock_1"]["controller_server"]["ros__parameters"]["FollowPath"][
        "vx_max"
    ] == pytest.approx(0.5)
    for robot in params.values():
        amcl = robot["amcl"]["ros__parameters"]
        assert amcl["laser_model_type"] == "likelihood_field_prob"
        assert amcl["update_min_d"] == pytest.approx(0.1)


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_each_robot_publishes_the_footprints_of_the_others(launch: str) -> None:
    actions = _fleet_actions(launch, str(DATA / "two_robots.yaml"), slam="false")
    nodes = [
        action
        for action in actions
        if isinstance(action, Node) and action.node_executable == "fleet_footprints"
    ]
    context = LaunchContext()
    for node in nodes:
        node._perform_substitutions(context)
    namespaces = sorted(node.expanded_node_namespace for node in nodes)
    assert namespaces == ["/minipock_0", "/minipock_1"]


def _fastdds_profile(launch: str, user_profile: str | None = None) -> str:
    """Return the Fast DDS profile the nodes of `launch` get, set before the first of them."""
    # The environment of a launch context is that of the process: restore it.
    with patch.dict(os.environ):
        os.environ.pop(FASTDDS_PROFILE_VARIABLE, None)
        if user_profile is not None:
            os.environ[FASTDDS_PROFILE_VARIABLE] = user_profile
        for entity in _launch_module(launch).generate_launch_description().entities:
            assert not isinstance(entity, Node), "a node starts before the profile is set"
            if isinstance(entity, SetEnvironmentVariable):
                entity.execute(LaunchContext())
                break
        return os.environ[FASTDDS_PROFILE_VARIABLE]


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_nodes_get_a_dynamic_pool_of_send_buffers(launch: str) -> None:
    # With the default fixed pool, the Nav2 containers froze for good under CPU load.
    root = ET.parse(_fastdds_profile(launch)).getroot()  # noqa: S314 - own file
    ns = {"dds": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    participant = root.find("dds:participant", ns)
    assert participant is not None
    assert participant.get("is_default_profile") == "true"
    assert participant.findtext(".//dds:send_buffers/dds:dynamic", namespaces=ns) == "true"


@pytest.mark.parametrize("launch", ["sim", "real"])
def test_a_fastdds_profile_of_the_user_is_kept(launch: str) -> None:
    assert _fastdds_profile(launch, "/etc/mine.xml") == "/etc/mine.xml"
