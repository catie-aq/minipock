"""Tests of the assembly of the firmware LiDAR sectors into full turns."""

import math

import pytest
from builtin_interfaces.msg import Time as TimeMsg
from sensor_msgs.msg import LaserScan

from minipock_bringup.raw_data_transformer import TurnAssembler

FRAME = "minipock_0/lidar_link"
# The firmware sectors: 132 points about 0.0125 rad apart (94 degrees), at 38 Hz.
POINTS = 132
INCREMENT = 2 * math.pi / 504
SECTOR = POINTS * INCREMENT


def _sector(start: float, nanosec: int, value: float = 1.0, sec: int = 10) -> LaserScan:
    msg = LaserScan()
    msg.header.stamp = TimeMsg(sec=sec, nanosec=nanosec)
    msg.header.frame_id = FRAME
    msg.angle_min = start
    msg.angle_increment = INCREMENT
    msg.angle_max = start + (POINTS - 1) * INCREMENT
    msg.range_min, msg.range_max = 0.02, 12.0
    msg.ranges = [value] * POINTS
    msg.intensities = [100.0] * POINTS
    return msg


def _turn(assembler: TurnAssembler, start: float, value: float = 1.0) -> list[LaserScan | None]:
    return [assembler.add(_sector(start + k * SECTOR, 26_000_000 * k, value)) for k in range(4)]


def test_four_sectors_make_one_full_turn() -> None:
    assembler = TurnAssembler()
    out = _turn(assembler, 0.3)
    assert out[:3] == [None, None, None]
    scan = out[3]
    assert scan is not None
    assert scan.header.frame_id == FRAME
    # Stamp of the newest sector: its points are the freshest of the turn.
    assert scan.header.stamp == TimeMsg(sec=10, nanosec=78_000_000)
    assert scan.angle_min == 0.0
    assert scan.angle_increment == pytest.approx(INCREMENT)
    assert len(scan.ranges) == 504
    assert scan.angle_max == pytest.approx(503 * INCREMENT)
    assert (scan.range_min, scan.range_max) == (pytest.approx(0.02), pytest.approx(12.0))
    assert scan.time_increment == 0.0
    # 4 sectors of 132 points cover the 504 bins.
    assert all(r == pytest.approx(1.0) for r in scan.ranges)
    assert all(i == pytest.approx(100.0) for i in scan.intensities)


def test_sector_past_two_pi_lands_at_the_start_of_the_turn() -> None:
    assembler = TurnAssembler()
    out = _turn(assembler, 5.5)
    scan = out[3]
    assert scan is not None
    assert all(r == pytest.approx(1.0) for r in scan.ranges)


def test_points_land_in_the_bin_of_their_angle() -> None:
    assembler = TurnAssembler()
    first = _sector(0.0, 0, 2.0)
    # Point 50 of the first sector, out of the overlap with the fourth sector (newest wins there).
    first.ranges = [1.0] * 50 + [2.0] + [1.0] * (POINTS - 51)
    assembler.add(first)
    scan = None
    for k in range(1, 4):
        scan = assembler.add(_sector(k * SECTOR, 26_000_000 * k))
    assert scan is not None
    assert scan.ranges[50] == pytest.approx(2.0)
    assert scan.ranges[51] == pytest.approx(1.0)


def test_each_turn_starts_empty() -> None:
    # A bin the new turn did not reach is "no return" (0), not a point of the previous turn.
    assembler = TurnAssembler()
    _turn(assembler, 0.0, value=3.0)
    assembler.add(_sector(0.0, 0, 1.0, sec=11))
    assembler.add(_sector(SECTOR, 26_000_000, 1.0, sec=11))
    assembler.add(_sector(2 * SECTOR, 52_000_000, 1.0, sec=11))
    # The fourth sector is lost: a turn misses one sector and the next one closes it.
    scan = assembler.add(_sector(2 * SECTOR + math.pi, 78_000_000, 1.0, sec=11))
    assert scan is not None
    assert 3.0 not in [round(r, 3) for r in scan.ranges]
    assert 0.0 in [round(r, 3) for r in scan.ranges]


def test_long_gap_drops_the_partial_turn() -> None:
    # Sectors older than max_gap would put stale obstacles in the turn.
    assembler = TurnAssembler(max_gap=0.5)
    assembler.add(_sector(0.0, 0, 3.0))
    assembler.add(_sector(SECTOR, 26_000_000, 3.0))
    out = [assembler.add(_sector(k * SECTOR, 0, 1.0, sec=12)) for k in range(4)]
    assert out[:3] == [None, None, None]
    assert out[3] is not None
    assert all(r == pytest.approx(1.0) for r in out[3].ranges)


def test_full_turn_input_passes_one_turn_per_message() -> None:
    # A firmware sending full turns gets them back one for one.
    assembler = TurnAssembler()
    msg = _sector(0.0, 0)
    msg.angle_max = 503 * INCREMENT
    msg.ranges = [1.5] * 504
    msg.intensities = []
    scan = assembler.add(msg)
    assert scan is not None
    assert all(r == pytest.approx(1.5) for r in scan.ranges)
    assert list(scan.intensities) == []
