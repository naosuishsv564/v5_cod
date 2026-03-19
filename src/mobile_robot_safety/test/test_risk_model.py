import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from mobile_robot_safety.risk_model import classify_risk, fuse_ranges, limit_linear_speed


def test_close_front_obstacle_triggers_emergency_stop_risk() -> None:
    fused = fuse_ranges(front=0.15, left=0.40, right=0.42)
    risk = classify_risk(fused)

    assert risk.level == "emergency_stop"
    assert risk.requires_intervention is True
    assert risk.turn_bias == 0.0


def test_front_obstacle_warning_state_reduces_forward_speed() -> None:
    fused = fuse_ranges(front=0.35, left=0.80, right=0.82)
    risk = classify_risk(fused)
    limited_speed = limit_linear_speed(risk.level, cmd_linear_x=0.4)

    assert risk.level == "warning"
    assert limited_speed < 0.4
    assert limited_speed > 0.0


def test_danger_state_caps_forward_speed_to_danger_limit() -> None:
    limited_speed = limit_linear_speed("danger", cmd_linear_x=0.4)

    assert limited_speed == 0.05


def test_emergency_stop_zeroes_positive_forward_speed() -> None:
    limited_speed = limit_linear_speed("emergency_stop", cmd_linear_x=0.2)

    assert limited_speed == 0.0


def test_left_side_close_obstacle_biases_turn_right() -> None:
    fused = fuse_ranges(front=0.55, left=0.18, right=0.60)
    risk = classify_risk(fused)

    assert risk.level == "danger"
    assert risk.requires_intervention is True
    assert risk.turn_bias < 0.0


def test_safe_distances_return_safe_state_without_intervention() -> None:
    fused = fuse_ranges(front=0.90, left=0.75, right=0.80)
    risk = classify_risk(fused)

    assert risk.level == "safe"
    assert risk.requires_intervention is False
    assert risk.turn_bias == 0.0
