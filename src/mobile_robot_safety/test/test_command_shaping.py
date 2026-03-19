import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from mobile_robot_safety.fusion_node import (
    evaluate_risk,
    is_stale,
    resolve_raw_command,
    sanitize_measurement,
    shape_command,
)


def test_warning_risk_caps_forward_speed() -> None:
    limited = shape_command(
        risk_level="warning",
        turn_bias=0.0,
        linear_x=0.4,
        angular_z=0.0,
    )

    assert limited.linear_x == 0.15


def test_emergency_stop_zeroes_forward_motion() -> None:
    limited = shape_command(
        risk_level="emergency_stop",
        turn_bias=0.0,
        linear_x=0.2,
        angular_z=0.3,
    )

    assert limited.linear_x == 0.0


def test_invalid_measurement_is_rejected_for_conservative_fallback() -> None:
    assert sanitize_measurement(float("inf"), min_range=0.02, max_range=2.0) is None
    assert sanitize_measurement(float("nan"), min_range=0.02, max_range=2.0) is None
    assert sanitize_measurement(-0.1, min_range=0.02, max_range=2.0) is None


def test_missing_sensor_data_triggers_emergency_stop() -> None:
    risk = evaluate_risk(
        front=None,
        left=0.8,
        right=0.8,
        warning_distance=0.45,
        danger_distance=0.25,
        emergency_distance=0.18,
    )

    assert risk.level == "emergency_stop"
    assert risk.turn_bias == 0.0


def test_stale_raw_command_zeroes_motion() -> None:
    assert is_stale(now=1.0, last_update=0.0, timeout_sec=0.5) is True

    command = resolve_raw_command(
        linear_x=0.3,
        angular_z=0.2,
        now=1.0,
        last_command_time=0.0,
        timeout_sec=0.5,
    )

    assert command.linear_x == 0.0
    assert command.angular_z == 0.0
