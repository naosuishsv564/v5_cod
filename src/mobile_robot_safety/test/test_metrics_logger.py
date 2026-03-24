import sys
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from mobile_robot_safety.metrics_logger import MissionMetrics


def test_metrics_logger_tracks_min_distance() -> None:
    metrics = MissionMetrics()

    metrics.observe_distance(0.42)
    metrics.observe_distance(0.18)

    assert metrics.min_distance == 0.18


def test_metrics_logger_counts_goals_and_avoidance_triggers() -> None:
    metrics = MissionMetrics()

    metrics.record_goal_completed()
    metrics.record_goal_completed()
    metrics.record_avoidance_trigger()

    assert metrics.goal_completed_count == 2
    assert metrics.avoidance_trigger_count == 1


def test_metrics_logger_reports_elapsed_time_after_start_and_finish() -> None:
    metrics = MissionMetrics()

    metrics.start(10.0)
    metrics.finish(13.5)

    assert metrics.total_duration == 3.5


def test_metrics_logger_summary_exposes_all_recorded_fields() -> None:
    metrics = MissionMetrics()

    metrics.start(1.0)
    metrics.record_goal_completed()
    metrics.record_avoidance_trigger()
    metrics.observe_distance(0.33)
    metrics.finish(4.0)

    summary = metrics.as_dict()

    assert summary == {
        "goal_completed_count": 1,
        "avoidance_trigger_count": 1,
        "min_distance": 0.33,
        "total_duration": 3.0,
    }


def test_metrics_logger_rejects_negative_counter_updates() -> None:
    metrics = MissionMetrics()

    with pytest.raises(ValueError):
        metrics.record_goal_completed(-1)

    with pytest.raises(ValueError):
        metrics.record_avoidance_trigger(-2)


def test_metrics_logger_ignores_invalid_distance_observations() -> None:
    metrics = MissionMetrics()

    metrics.observe_distance(0.42)
    metrics.observe_distance(float("nan"))
    metrics.observe_distance(-0.1)

    assert metrics.min_distance == 0.42


def test_metrics_logger_keeps_first_start_time_and_uses_running_clock() -> None:
    time_points = iter((12.5,))
    metrics = MissionMetrics(_time_source=lambda: next(time_points))

    metrics.start(10.0)
    metrics.start(11.0)

    assert metrics.start_time == 10.0
    assert metrics.total_duration == 2.5
