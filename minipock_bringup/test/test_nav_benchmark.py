"""Tests of the metrics and the goals file of nav_benchmark (no simulation)."""

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from minipock_bringup import nav_benchmark
from minipock_bringup.nav_benchmark import (
    Goal,
    Measure,
    NavBenchmark,
    Row,
    angle_diff,
    load_goals,
    markdown_table,
    nearest_in_time,
    path_length,
    sign_changes,
    summarize,
)

GOALS_FILE = Path(__file__).resolve().parent / "data" / "benchmark_goals.yaml"


def test_angle_diff_wraps() -> None:
    assert angle_diff(math.pi - 0.1, -math.pi + 0.1) == pytest.approx(-0.2)
    assert angle_diff(0.3, 0.1) == pytest.approx(0.2)


def test_path_length() -> None:
    assert path_length([(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]) == pytest.approx(7.0)
    assert path_length([(1.0, 1.0)]) == 0.0


def test_nearest_in_time() -> None:
    history = [(1.0, "a"), (1.02, "b"), (1.04, "c")]
    assert nearest_in_time(history, 1.029, 0.05) == (1.02, "b")
    assert nearest_in_time(history, 1.031, 0.05) == (1.04, "c")
    assert nearest_in_time(history, 0.97, 0.05) == (1.0, "a")
    assert nearest_in_time(history, 1.2, 0.05) is None
    assert nearest_in_time([], 1.0, 0.05) is None


def test_sign_changes_ignores_deadband() -> None:
    assert sign_changes([0.3, 0.01, -0.02, 0.4, -0.3, -0.2, 0.2]) == 2
    assert sign_changes([0.0, 0.01, -0.01]) == 0


def test_summarize_straight_goal() -> None:
    goal = Goal("straight", (3.0, 0.0, 0.0))
    measure = Measure(
        goal_xy=(3.0, 0.0),
        points=[(0.0, 0.0), (1.5, 0.1), (2.9, 0.0)],
        yaws=[0.0, 0.05, -0.1],
        near_goal_commands=[0.1, -0.1, 0.1],
        min_range=0.5,
    )
    metrics = summarize(measure, goal, (0.0, 0.0, 0.0), (2.9, 0.0, 0.02))
    # Path over the distance actually covered (2.9 m), not over the distance to the goal.
    assert metrics["path_ratio"] == pytest.approx(path_length(measure.points) / 2.9)
    assert metrics["clearance"] == pytest.approx(0.5 - 0.17)
    assert metrics["oscillations"] == 2
    assert metrics["yaw_drift"] is None
    assert metrics["position_error"] == pytest.approx(0.1)
    assert metrics["yaw_error"] == pytest.approx(0.02)


def test_summarize_keep_yaw_goal_reports_drift() -> None:
    goal = Goal("lateral", (0.0, 1.0, 0.0), keep_yaw=True)
    measure = Measure(goal_xy=(0.0, 1.0), points=[(0.0, 0.0), (0.0, 1.0)], yaws=[0.0, -0.12])
    metrics = summarize(measure, goal, (0.0, 0.0, 0.0), (0.0, 1.0, -0.05))
    assert metrics["yaw_drift"] == pytest.approx(0.12)


def test_summarize_turn_in_place_has_no_path_ratio() -> None:
    goal = Goal("turn", (1.0, 1.0, math.pi))
    measure = Measure(goal_xy=(1.0, 1.0), points=[(1.0, 1.0), (1.0, 1.0)], yaws=[0.0, 3.1])
    metrics = summarize(measure, goal, (1.0, 1.0, 0.0), (1.0, 1.0, -3.1))
    assert metrics["path_ratio"] is None
    assert metrics["oscillations"] == 0
    assert metrics["yaw_error"] == pytest.approx(math.pi - 3.1)


def test_benchmark_goals_file() -> None:
    plans = load_goals(GOALS_FILE)
    assert sorted(plans) == ["minipock_0", "minipock_1"]
    names = {robot: [goal.name for goal in plan.goals] for robot, plan in plans.items()}
    for robot in plans:
        assert {"straight_3m", "turn_in_place", "behind_1m", "wall_0.3m"} <= set(names[robot])
    lateral = [goal for goal in plans["minipock_0"].goals if goal.keep_yaw]
    assert [goal.name for goal in lateral] == ["lateral_1m"]
    assert not any(goal.keep_yaw for goal in plans["minipock_1"].goals)


def test_load_goals_rejects_short_pose(tmp_path: Path) -> None:
    path = tmp_path / "goals.yaml"
    path.write_text("r:\n  start: [0, 0, 0]\n  goals:\n    - {name: a, pose: [1, 2]}\n")
    with pytest.raises(ValueError, match=r"\[x, y, yaw\]"):
        load_goals(path)


def test_markdown_table() -> None:
    row = Row(
        robot="minipock_0",
        goal="turn",
        repetition=1,
        succeeded=True,
        duration=4.0,
        path_ratio=None,
        clearance=0.3,
        oscillations=0,
        yaw_drift=None,
        position_error=0.02,
        yaw_error=0.05,
    )
    table = markdown_table([row]).splitlines()
    assert len(table) == 3
    assert table[2] == (
        "| minipock_0 | turn | 1 | ok | 4.0 | - | 0.30 | 0 | - | 0.02, 0.05 | 0 | - | - | - |"
    )


def test_markdown_table_ground_truth() -> None:
    row = Row(
        robot="minipock_1",
        goal="door",
        repetition=2,
        succeeded=False,
        duration=30.0,
        path_ratio=1.4,
        clearance=0.1,
        oscillations=1,
        yaw_drift=None,
        position_error=0.5,
        yaw_error=0.1,
        recoveries=3,
        true_clearance=0.0612,
        robot_clearance=-0.004,
        localization_error=0.0712,
    )
    line = markdown_table([row]).splitlines()[2]
    assert line.endswith("| 0.50, 0.10 | 3 | 0.061 | -0.004 | 0.071 |")
    assert "| FAIL |" in line


def test_summarize_recoveries_and_true_clearance() -> None:
    goal = Goal("door", (1.0, 0.0, 0.0))
    measure = Measure(goal_xy=(1.0, 0.0), points=[(0.0, 0.0), (1.0, 0.0)], yaws=[0.0, 0.0])
    metrics = summarize(measure, goal, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert metrics["recoveries"] == 0
    assert metrics["true_clearance"] is None
    assert metrics["robot_clearance"] is None
    assert metrics["localization_error"] is None
    measure.recoveries, measure.true_clearance, measure.robot_clearance = 2, 0.08, 0.5
    measure.localization_error = 0.04
    metrics = summarize(measure, goal, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert metrics["recoveries"] == 2
    assert metrics["true_clearance"] == pytest.approx(0.08)
    assert metrics["robot_clearance"] == pytest.approx(0.5)
    assert metrics["localization_error"] == pytest.approx(0.04)


def test_localization_error_never_compared_is_not_zero() -> None:
    # True poses arrived (true clearance known) but none close enough in time to a localized
    # pose: the error is unknown and shows as "-", not as a perfect 0.000.
    goal = Goal("door", (1.0, 0.0, 0.0))
    measure = Measure(goal_xy=(1.0, 0.0), points=[(0.0, 0.0), (1.0, 0.0)], yaws=[0.0, 0.0])
    measure.true_clearance = 0.08
    metrics = summarize(measure, goal, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert metrics["localization_error"] is None
    row = Row("minipock_0", "door", 1, succeeded=True, duration=5.0, **metrics)
    assert markdown_table([row]).splitlines()[2].endswith("| 0.080 | - | - |")


class _FakeTruth:
    """Ground truth whose robots arrive after a number of checks, or never."""

    def __init__(self, missing: list[str], *, exited: bool = False) -> None:
        self._missing = missing
        self.errors = ["topic not found"]
        self.process = SimpleNamespace(poll=lambda: 1 if exited else None)

    def missing(self) -> list[str]:
        return list(self._missing)


def test_wait_for_ground_truth(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(nav_benchmark, "GROUND_TRUTH_WALL_TIMEOUT", 0.2)
    assert NavBenchmark.wait_for_ground_truth(SimpleNamespace(ground_truth=None)) == []
    node = SimpleNamespace(ground_truth=_FakeTruth([]))
    assert NavBenchmark.wait_for_ground_truth(node) == []
    node = SimpleNamespace(ground_truth=_FakeTruth(["minipock_1"]))
    assert NavBenchmark.wait_for_ground_truth(node) == ["minipock_1"]
    # gz topic exited: no need to wait for the timeout.
    monkeypatch.setattr(nav_benchmark, "GROUND_TRUTH_WALL_TIMEOUT", 60.0)
    node = SimpleNamespace(ground_truth=_FakeTruth(["minipock_1"], exited=True))
    assert NavBenchmark.wait_for_ground_truth(node) == ["minipock_1"]


def test_run_fails_without_ground_truth(capsys: pytest.CaptureFixture[str]) -> None:
    node = SimpleNamespace(
        wait_for_clock=lambda: True,
        wait_for_ground_truth=lambda: ["minipock_1"],
        get_parameter=lambda _: SimpleNamespace(value="/world/office/dynamic_pose/info"),
        ground_truth=_FakeTruth(["minipock_1"]),
    )
    assert nav_benchmark._run(node) == 1
    err = capsys.readouterr().err
    assert "no true pose of minipock_1 on /world/office/dynamic_pose/info" in err
    assert "ground truth: topic not found" in err


def test_shutdown_closes_the_trace_last(monkeypatch: pytest.MonkeyPatch) -> None:
    # The sampling timer writes the trace from an executor thread: close it once the timer and
    # the executor are stopped.
    calls = []

    def record(name: str) -> object:
        return lambda *_, **__: calls.append(name)

    monkeypatch.setattr(nav_benchmark.rclpy, "try_shutdown", record("try_shutdown"))
    node = SimpleNamespace(
        ground_truth=SimpleNamespace(stop=record("ground_truth.stop")),
        sample_timer=SimpleNamespace(cancel=record("timer.cancel")),
        trace=SimpleNamespace(close=record("trace.close")),
        destroy_node=record("destroy_node"),
    )
    executor = SimpleNamespace(shutdown=record("executor.shutdown"))
    spinner = SimpleNamespace(join=record("spinner.join"))
    nav_benchmark.shutdown(node, executor, spinner)
    assert calls.index("trace.close") > calls.index("timer.cancel")
    assert calls.index("trace.close") > calls.index("spinner.join")
    assert calls.index("trace.close") > calls.index("executor.shutdown")
