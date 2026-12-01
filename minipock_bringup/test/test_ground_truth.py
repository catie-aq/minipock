"""Tests of the simulation ground truth of nav_benchmark (no simulation)."""

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

from minipock_bringup.ground_truth import (
    GroundTruth,
    OccupancyMap,
    parse_gz_poses,
    read_pgm,
    robot_clearances,
)
from minipock_bringup.nav_benchmark import load_goals


def _write_map(tmp_path: Path, pixels: np.ndarray, *, negate: int = 0) -> Path:
    """Write a map_server map (0.1 m cells, origin (-1, -2)) and return its YAML path."""
    height, width = pixels.shape
    header = f"P5\n# comment\n{width} {height}\n255\n".encode()
    (tmp_path / "m.pgm").write_bytes(header + pixels.astype(np.uint8).tobytes())
    (tmp_path / "m.yaml").write_text(
        "image: m.pgm\nmode: trinary\nresolution: 0.1\norigin: [-1.0, -2.0, 0.0]\n"
        f"negate: {negate}\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
    return tmp_path / "m.yaml"


def test_read_pgm_skips_comments(tmp_path: Path) -> None:
    path = tmp_path / "a.pgm"
    path.write_bytes(b"P5\n# made by hand\n3 2\n255\n" + bytes([0, 128, 255, 255, 255, 0]))
    image = read_pgm(path)
    assert image.shape == (2, 3)
    assert image[0, 0] == 0.0
    assert image[1, 2] == 0.0
    assert image[0, 2] == 1.0


def test_read_pgm_rejects_ascii(tmp_path: Path) -> None:
    path = tmp_path / "a.pgm"
    path.write_bytes(b"P2\n1 1\n255\n0\n")
    with pytest.raises(ValueError, match="P5"):
        read_pgm(path)


@pytest.mark.parametrize(
    "content",
    [
        b"",
        b"P5",
        b"P5\n306 292\n",
        b"P5\n306 292\n255",
        b"P5\n# comment without end",
    ],
)
def test_read_pgm_rejects_truncated_header(tmp_path: Path, content: bytes) -> None:
    # An empty or interrupted copy of the map must fail with a message, not hang.
    path = tmp_path / "a.pgm"
    path.write_bytes(content)
    with pytest.raises(ValueError, match="truncated PGM header"):
        read_pgm(path)


def test_read_pgm_rejects_missing_pixels(tmp_path: Path) -> None:
    path = tmp_path / "a.pgm"
    path.write_bytes(b"P5\n3 2\n255\n" + bytes([0, 128, 255]))
    with pytest.raises(ValueError, match="3 of 6 pixels"):
        read_pgm(path)


def test_clearance_to_a_wall(tmp_path: Path) -> None:
    # 20 x 20 cells of 0.1 m, origin (-1, -2): a wall on column 10, i.e. x in [0.0, 0.1).
    pixels = np.full((20, 20), 254)
    pixels[:, 10] = 0
    occupancy = OccupancyMap.load(_write_map(tmp_path, pixels))
    assert occupancy.clearance(-0.5, -1.0, 0.17) == pytest.approx(0.5 - 0.17)
    assert occupancy.clearance(0.35, -1.0, 0.17) == pytest.approx(0.25 - 0.17)
    # Centre inside the wall: the disc overlaps it by its radius.
    assert occupancy.clearance(0.05, -1.0, 0.17) == pytest.approx(-0.17)
    # Nothing within the horizon.
    assert occupancy.clearance(-0.5, -1.0, 0.17, horizon=0.3) == pytest.approx(0.3 - 0.17)


def test_clearance_to_a_corner(tmp_path: Path) -> None:
    pixels = np.full((20, 20), 254)
    # Bottom-left cell: x in [-1.0, -0.9), y in [-2.0, -1.9).
    pixels[19, 0] = 0
    occupancy = OccupancyMap.load(_write_map(tmp_path, pixels))
    assert occupancy.clearance(-0.6, -1.5, 0.0) == pytest.approx(math.hypot(0.3, 0.4))


def test_clearance_negated_map(tmp_path: Path) -> None:
    pixels = np.zeros((20, 20))
    pixels[:, 10] = 255
    occupancy = OccupancyMap.load(_write_map(tmp_path, pixels, negate=1))
    assert occupancy.clearance(-0.5, -1.0, 0.0) == pytest.approx(0.5)


def test_clearance_outside_the_map_is_free(tmp_path: Path) -> None:
    occupancy = OccupancyMap.load(_write_map(tmp_path, np.full((20, 20), 254)))
    assert occupancy.clearance(50.0, 50.0, 0.17) == pytest.approx(1.0 - 0.17)


def test_office_start_positions_are_clear() -> None:
    share = Path(get_package_share_directory("minipock_navigation2"))
    occupancy = OccupancyMap.load(share / "map" / "office.yaml")
    assert occupancy.clearance(6.2, -5.5, 0.17) > 0.5
    # Inside the cupboard north-west of the open space.
    assert occupancy.clearance(4.6, -4.7, 0.17) < 0.0


def test_parse_gz_poses_defaults() -> None:
    line = json.dumps(
        {
            "header": {"stamp": {"sec": "12", "nsec": 500000000}},
            "pose": [
                {"name": "wall", "position": {"x": 1.0}, "orientation": {"w": 1}},
                {
                    "name": "minipock_0",
                    "position": {"x": 6.2, "y": -5.5, "z": 0.1},
                    "orientation": {"z": math.sin(0.25), "w": math.cos(0.25)},
                },
                {"name": "minipock_1", "position": {}, "orientation": {"w": 1}},
                {"name": "minipock_1/base_footprint", "position": {"x": 3.0}},
            ],
        }
    )
    time, poses = parse_gz_poses(line, ["minipock_0", "minipock_1"])
    assert time == pytest.approx(12.5)
    assert sorted(poses) == ["minipock_0", "minipock_1"]
    assert poses["minipock_0"] == pytest.approx((6.2, -5.5, 0.5))
    assert poses["minipock_1"] == pytest.approx((0.0, 0.0, 0.0))


# Stands for `gz topic -e`: a pose of minipock_0, an unreadable line, an error line, then exits.
FAKE_GZ = """
import json, sys
print(json.dumps({"header": {"stamp": {"sec": 3}}, "pose": [
    {"name": "minipock_0", "position": {"x": 1.0}, "orientation": {"w": 1}}]}), flush=True)
print("not json", flush=True)
print("topic not found", file=sys.stderr, flush=True)
"""


def test_ground_truth_reports_seen_models_and_errors() -> None:
    received = []
    truth = GroundTruth(
        "/world/w/dynamic_pose/info",
        ["minipock_0", "minipock_1"],
        lambda time, poses: received.append((time, poses)),
        command=(sys.executable, "-c", FAKE_GZ),
    )
    truth.process.wait(timeout=10.0)
    truth.thread.join(timeout=10.0)
    truth.error_thread.join(timeout=10.0)
    assert received == [(3.0, {"minipock_0": (1.0, 0.0, 0.0)})]
    assert truth.missing() == ["minipock_1"]
    # The unreadable line did not stop the reading thread; both problems are kept.
    assert any(line.startswith("JSONDecodeError") for line in truth.errors)
    assert "topic not found" in truth.errors
    truth.stop()


def test_robot_clearances_include_other_robots(tmp_path: Path) -> None:
    occupancy = OccupancyMap.load(_write_map(tmp_path, np.full((20, 20), 254)))
    poses = {"a": (-0.5, -1.0, 0.0), "b": (-0.1, -1.0, 0.0)}
    clearances = robot_clearances(poses, occupancy, 0.17)
    # Empty map: nothing within the 1 m horizon.
    assert clearances["a"] == pytest.approx((1.0 - 0.17, 0.4 - 0.34))
    assert clearances["b"] == pytest.approx((1.0 - 0.17, 0.4 - 0.34))
    alone = robot_clearances({"a": (-0.5, -1.0, 0.0)}, occupancy, 0.17)
    assert alone["a"][1] == math.inf


@pytest.mark.parametrize(
    ("goals", "map_name"),
    [("benchmark_office_goals.yaml", "office"), ("benchmark_goals.yaml", "empty_room_map")],
)
def test_benchmark_poses_are_clear(goals: str, map_name: str) -> None:
    # Every start and goal of the benchmark leaves room around the robot on the map.
    share = Path(get_package_share_directory("minipock_navigation2"))
    occupancy = OccupancyMap.load(share / "map" / f"{map_name}.yaml")
    plans = load_goals(Path(__file__).resolve().parent / "data" / goals)
    for robot, plan in plans.items():
        for name, pose in [("start", plan.start), *((g.name, g.pose) for g in plan.goals)]:
            assert occupancy.clearance(pose[0], pose[1], 0.17) > 0.05, f"{robot} {name}"
