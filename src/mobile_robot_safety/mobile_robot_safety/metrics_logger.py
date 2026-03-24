from __future__ import annotations

from dataclasses import dataclass, field
import math
import time
from typing import Callable


@dataclass
class MissionMetrics:
    goal_completed_count: int = 0
    avoidance_trigger_count: int = 0
    min_distance: float | None = None
    start_time: float | None = None
    finish_time: float | None = None
    _time_source: Callable[[], float] = field(default=time.monotonic, repr=False, compare=False)

    def start(self, timestamp: float | None = None) -> None:
        if self.start_time is None:
            self.start_time = self._resolve_timestamp(timestamp)

    def finish(self, timestamp: float | None = None) -> None:
        self.finish_time = self._resolve_timestamp(timestamp)

    def record_goal_completed(self, count: int = 1) -> None:
        self.goal_completed_count += self._validate_count(count)

    def record_avoidance_trigger(self, count: int = 1) -> None:
        self.avoidance_trigger_count += self._validate_count(count)

    def observe_distance(self, distance: float) -> None:
        if distance is None or not math.isfinite(distance) or distance < 0.0:
            return
        if self.min_distance is None or distance < self.min_distance:
            self.min_distance = distance

    @property
    def total_duration(self) -> float:
        if self.start_time is None:
            return 0.0
        end_time = self.finish_time if self.finish_time is not None else self._time_source()
        duration = end_time - self.start_time
        return duration if duration >= 0.0 else 0.0

    def as_dict(self) -> dict[str, float | int | None]:
        return {
            "goal_completed_count": self.goal_completed_count,
            "avoidance_trigger_count": self.avoidance_trigger_count,
            "min_distance": self.min_distance,
            "total_duration": self.total_duration,
        }

    def _resolve_timestamp(self, timestamp: float | None) -> float:
        return self._time_source() if timestamp is None else timestamp

    def _validate_count(self, count: int) -> int:
        if count < 0:
            raise ValueError("count must be greater than or equal to zero")
        return count
