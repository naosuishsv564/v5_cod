import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from mobile_robot_safety.fusion_node import shape_command


def test_warning_risk_caps_forward_speed() -> None:
    limited = shape_command(
        risk_level="warning",
        turn_bias=0.0,
        linear_x=0.4,
        angular_z=0.0,
    )

    assert limited.linear_x < 0.4


def test_emergency_stop_zeroes_forward_motion() -> None:
    limited = shape_command(
        risk_level="emergency_stop",
        turn_bias=0.0,
        linear_x=0.2,
        angular_z=0.3,
    )

    assert limited.linear_x == 0.0
