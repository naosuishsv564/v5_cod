from __future__ import annotations

from dataclasses import dataclass


WARNING_DISTANCE = 0.45
DANGER_DISTANCE = 0.25
EMERGENCY_FRONT_DISTANCE = 0.18
WARNING_SPEED_LIMIT = 0.15
DANGER_SPEED_LIMIT = 0.05
TURN_BIAS_SCALE = 1.0


@dataclass(frozen=True)
class FusedRanges:
    front: float
    left: float
    right: float
    nearest: float


@dataclass(frozen=True)
class RiskState:
    level: str
    turn_bias: float
    requires_intervention: bool


def fuse_ranges(front: float, left: float, right: float) -> FusedRanges:
    return FusedRanges(
        front=front,
        left=left,
        right=right,
        nearest=min(front, left, right),
    )


def classify_risk(
    fused_state: FusedRanges,
    *,
    warning_distance: float = WARNING_DISTANCE,
    danger_distance: float = DANGER_DISTANCE,
    emergency_front_distance: float = EMERGENCY_FRONT_DISTANCE,
    turn_bias_scale: float = TURN_BIAS_SCALE,
) -> RiskState:
    if fused_state.front <= emergency_front_distance:
        return RiskState(level="emergency_stop", turn_bias=0.0, requires_intervention=True)

    side_min = min(fused_state.left, fused_state.right)
    if fused_state.front <= danger_distance or side_min <= danger_distance:
        return RiskState(
            level="danger",
            turn_bias=_turn_bias(
                fused_state.left,
                fused_state.right,
                side_min,
                warning_distance=warning_distance,
                turn_bias_scale=turn_bias_scale,
            ),
            requires_intervention=True,
        )

    if fused_state.front <= warning_distance or side_min <= warning_distance:
        return RiskState(
            level="warning",
            turn_bias=_turn_bias(
                fused_state.left,
                fused_state.right,
                side_min,
                warning_distance=warning_distance,
                turn_bias_scale=turn_bias_scale,
            ),
            requires_intervention=True,
        )

    return RiskState(level="safe", turn_bias=0.0, requires_intervention=False)


def limit_linear_speed(
    risk_level: str,
    cmd_linear_x: float,
    *,
    warning_speed_limit: float = WARNING_SPEED_LIMIT,
    danger_speed_limit: float = DANGER_SPEED_LIMIT,
) -> float:
    if cmd_linear_x <= 0.0:
        return cmd_linear_x
    if risk_level == "emergency_stop":
        return 0.0
    if risk_level == "danger":
        return min(cmd_linear_x, danger_speed_limit)
    if risk_level == "warning":
        return min(cmd_linear_x, warning_speed_limit)
    return cmd_linear_x


def _turn_bias(
    left: float,
    right: float,
    side_min: float,
    *,
    warning_distance: float,
    turn_bias_scale: float,
) -> float:
    if side_min > warning_distance:
        return 0.0
    return max(-1.0, min((left - right) * turn_bias_scale, 1.0))
