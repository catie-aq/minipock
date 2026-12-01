"""Simulation ground truth for nav_benchmark: true robot poses and their clearance.

Gazebo publishes the pose of every moving model on `/world/<world>/dynamic_pose/info`
(`gz.msgs.Pose_V`). `ros_gz_bridge` drops the model names when it converts this message, so
`GroundTruth` reads it with `gz topic -e --json-output` instead. The clearance of a robot is
the distance between its footprint (a disc) and the nearest occupied cell of the Nav2 map, which
`world_to_map.py` rasterizes from the world: a cell is occupied as soon as an obstacle touches it,
so the clearance is underestimated by less than one cell, never overestimated.
"""

import json
import math
import subprocess
import threading
from collections import deque
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

Pose2D = tuple[float, float, float]
# Error lines of `gz topic` and unreadable messages kept for the report.
ERROR_HISTORY = 5


def _pgm_tokens(data: bytes, count: int) -> tuple[list[bytes], int]:
    """Return the first `count` header tokens of a PGM file and the offset after them.

    Raises:
        ValueError: If the data ends before `count` tokens and the whitespace after them.
    """
    tokens: list[bytes] = []
    i = 0
    end = len(data)
    while len(tokens) < count:
        while i < end and data[i : i + 1].isspace():
            i += 1
        if i < end and data[i : i + 1] == b"#":
            while i < end and data[i : i + 1] != b"\n":
                i += 1
            continue
        start = i
        while i < end and not data[i : i + 1].isspace():
            i += 1
        # A token must be followed by whitespace, the last one by the single byte before the
        # pixels: a token running to the end of the data is truncated.
        if i >= end:
            msg = f"truncated PGM header: {len(tokens)} of {count} fields"
            raise ValueError(msg)
        tokens.append(data[start:i])
    return tokens, i + 1  # a single whitespace separates the header from the pixels


def read_pgm(path: Path) -> np.ndarray:
    """Read a binary (P5) 8-bit PGM image, first row at the top.

    Raises:
        ValueError: If the file is not an 8-bit binary PGM, or is truncated.
    """
    data = path.read_bytes()
    try:
        tokens, offset = _pgm_tokens(data, 4)
    except ValueError as error:
        msg = f"{path}: {error}"
        raise ValueError(msg) from error
    if tokens[0] != b"P5":
        msg = f"{path}: only 8-bit binary PGM (P5) maps are supported"
        raise ValueError(msg)
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:  # noqa: PLR2004 - one byte per pixel
        msg = f"{path}: only 8-bit binary PGM (P5) maps are supported"
        raise ValueError(msg)
    if len(data) - offset < width * height:
        msg = f"{path}: truncated PGM, {len(data) - offset} of {width * height} pixels"
        raise ValueError(msg)
    pixels = np.frombuffer(data, dtype=np.uint8, count=width * height, offset=offset)
    return pixels.reshape(height, width).astype(float) / maxval


@dataclass(frozen=True)
class OccupancyMap:
    """Occupied cells of a Nav2 map (`occupied[row, col]`, row 0 at the top of the image)."""

    occupied: np.ndarray
    resolution: float
    origin: tuple[float, float]

    @classmethod
    def load(cls, yaml_path: Path) -> "OccupancyMap":
        """Read a map_server YAML file and its image.

        A cell is occupied when its occupancy probability is above `occupied_thresh`, as
        map_server decides.
        """
        meta = yaml.safe_load(yaml_path.read_text())
        image = read_pgm(yaml_path.parent / meta["image"])
        probability = image if meta.get("negate", 0) else 1.0 - image
        return cls(
            occupied=probability > float(meta["occupied_thresh"]),
            resolution=float(meta["resolution"]),
            origin=(float(meta["origin"][0]), float(meta["origin"][1])),
        )

    def clearance(self, x: float, y: float, radius: float, horizon: float = 1.0) -> float:
        """Return the distance between a disc and the nearest occupied cell.

        Args:
            x: Disc centre in the map frame.
            y: Disc centre in the map frame.
            radius: Disc radius.
            horizon: Cells farther than this from the centre are ignored.

        Returns:
            Distance from the disc edge to the nearest occupied cell (negative when they
            overlap), at most `horizon - radius`. Cells outside the map are free.
        """
        res = self.resolution
        rows, cols = self.occupied.shape
        col = math.floor((x - self.origin[0]) / res)
        row = rows - 1 - math.floor((y - self.origin[1]) / res)
        span = math.ceil(horizon / res)
        r0, r1 = max(row - span, 0), min(row + span + 1, rows)
        c0, c1 = max(col - span, 0), min(col + span + 1, cols)
        nearest = horizon
        if r0 < r1 and c0 < c1:
            js, is_ = np.nonzero(self.occupied[r0:r1, c0:c1])
            if js.size:
                cx = self.origin[0] + (is_ + c0 + 0.5) * res
                cy = self.origin[1] + (rows - 1 - (js + r0) + 0.5) * res
                dx = np.maximum(np.abs(cx - x) - res / 2.0, 0.0)
                dy = np.maximum(np.abs(cy - y) - res / 2.0, 0.0)
                nearest = min(nearest, float(np.min(np.hypot(dx, dy))))
        return nearest - radius


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def parse_gz_poses(line: str, names: Iterable[str]) -> tuple[float, dict[str, Pose2D]]:
    """Read one `gz topic -e --json-output` line of a `gz.msgs.Pose_V`.

    Protobuf JSON leaves out fields at their default value (0, identity orientation).

    Args:
        line: The JSON message.
        names: Model names to keep.

    Returns:
        Simulation time of the message, and the 2D pose of each kept model present.
    """
    message = json.loads(line)
    stamp = message.get("header", {}).get("stamp", {})
    time = float(stamp.get("sec", 0)) + float(stamp.get("nsec", 0)) * 1e-9
    wanted = set(names)
    poses = {}
    for pose in message.get("pose", []):
        if pose.get("name") in wanted:
            p, q = pose.get("position", {}), pose.get("orientation", {})
            yaw = yaw_from_quaternion(
                q.get("x", 0.0), q.get("y", 0.0), q.get("z", 0.0), q.get("w", 1.0)
            )
            poses[pose["name"]] = (float(p.get("x", 0.0)), float(p.get("y", 0.0)), yaw)
    return time, poses


def robot_clearances(
    poses: dict[str, Pose2D], occupancy: OccupancyMap, radius: float
) -> dict[str, tuple[float, float]]:
    """Return, for each robot, its clearance to the map and to the nearest other robot.

    The robot clearance is `inf` for a robot alone.
    """
    clearances = {}
    for name, (x, y, _) in poses.items():
        others = [
            math.dist((x, y), other[:2]) - 2.0 * radius
            for other_name, other in poses.items()
            if other_name != name
        ]
        clearances[name] = (occupancy.clearance(x, y, radius), min(others, default=math.inf))
    return clearances


class GroundTruth:
    """Follow the true poses of some models with `gz topic -e`, in a background thread.

    `seen` holds the models whose pose arrived at least once; `errors` the last lines `gz`
    wrote on its error output and the messages that could not be read (the reading goes on).
    """

    def __init__(
        self,
        topic: str,
        names: Iterable[str],
        on_poses: Callable[[float, dict[str, Pose2D]], None],
        command: Sequence[str] = ("gz", "topic", "-e"),
    ) -> None:
        """Start `gz topic -e -t <topic> --json-output` and call `on_poses` for each message.

        Args:
            topic: Gazebo `Pose_V` topic.
            names: Model names to follow.
            on_poses: Called from the reading thread with the time and poses of each message.
            command: Command that `-t <topic> --json-output` is appended to (replaced in the
                tests).
        """
        self.names = tuple(names)
        self.on_poses = on_poses
        self.seen: set[str] = set()
        self.errors: deque[str] = deque(maxlen=ERROR_HISTORY)
        self.process = subprocess.Popen(  # noqa: S603 - fixed command, topic from a parameter
            [*command, "-t", topic, "--json-output"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        self.error_thread = threading.Thread(target=self._read_errors, daemon=True)
        self.error_thread.start()

    def _read(self) -> None:
        for line in self.process.stdout or ():
            if not line.strip():
                continue
            try:
                time, poses = parse_gz_poses(line, self.names)
                self.seen.update(poses)
                self.on_poses(time, poses)
            except Exception as error:  # noqa: BLE001 - one bad message must not stop the reading
                self.errors.append(f"{type(error).__name__}: {error}")

    def _read_errors(self) -> None:
        for line in self.process.stderr or ():
            if line.strip():
                self.errors.append(line.strip())

    def missing(self) -> list[str]:
        """Return the followed models whose pose never arrived."""
        return [name for name in self.names if name not in self.seen]

    def stop(self) -> None:
        """Stop the `gz topic` process."""
        self.process.terminate()
        try:
            self.process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.process.kill()
