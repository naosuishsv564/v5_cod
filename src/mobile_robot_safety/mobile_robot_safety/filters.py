from __future__ import annotations

import math
from typing import Iterable


def clip_range(value: float, min_range: float, max_range: float) -> float:
    if min_range > max_range:
        raise ValueError("min_range must be less than or equal to max_range")
    if not math.isfinite(value):
        raise ValueError("value must be finite")
    return max(min_range, min(value, max_range))


def reject_invalid(values: Iterable[float | None]) -> list[float]:
    valid_values: list[float] = []
    for value in values:
        if value is None:
            continue
        if not math.isfinite(value):
            continue
        if value <= 0.0:
            continue
        valid_values.append(value)
    return valid_values


def smooth_window(values: Iterable[float | None]) -> float:
    valid_values = reject_invalid(values)
    if not valid_values:
        raise ValueError("smooth_window requires at least one valid value")
    return sum(valid_values) / len(valid_values)
