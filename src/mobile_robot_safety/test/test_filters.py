import math
import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from mobile_robot_safety.filters import clip_range, reject_invalid, smooth_window


def test_reject_invalid_drops_none_nan_infinite_and_non_positive_values() -> None:
    values = [0.4, None, float("nan"), float("inf"), -0.1, 0.0, 0.25]

    assert reject_invalid(values) == [0.4, 0.25]


def test_clip_range_constrains_values_to_sensor_limits() -> None:
    assert clip_range(0.05, min_range=0.1, max_range=1.2) == 0.1
    assert clip_range(0.6, min_range=0.1, max_range=1.2) == 0.6
    assert clip_range(1.8, min_range=0.1, max_range=1.2) == 1.2


def test_smooth_window_returns_mean_of_recent_values() -> None:
    result = smooth_window([0.30, 0.33, 0.36])

    assert math.isclose(result, 0.33, rel_tol=1e-9)
