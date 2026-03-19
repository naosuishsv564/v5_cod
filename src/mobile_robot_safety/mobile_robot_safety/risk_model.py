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


def classify_risk(fused_state: FusedRanges) -> RiskState:
    if fused_state.front <= EMERGENCY_FRONT_DISTANCE:
        return RiskState(level="emergency_stop", turn_bias=0.0, requires_intervention=True)

    side_min = min(fused_state.left, fused_state.right)
    if fused_state.front <= DANGER_DISTANCE or side_min <= DANGER_DISTANCE:
        return RiskState(
            level="danger",
            turn_bias=_turn_bias(fused_state.left, fused_state.right, side_min),
            requires_intervention=True,
        )

    if fused_state.front <= WARNING_DISTANCE or side_min <= WARNING_DISTANCE:
        return RiskState(
            level="warning",
            turn_bias=_turn_bias(fused_state.left, fused_state.right, side_min),
            requires_intervention=True,
        )

    return RiskState(level="safe", turn_bias=0.0, requires_intervention=False)


def limit_linear_speed(risk_level: str, cmd_linear_x: float) -> float:
    if cmd_linear_x <= 0.0:
        return cmd_linear_x
    if risk_level == "emergency_stop":
        return 0.0
    if risk_level == "danger":
        return min(cmd_linear_x, DANGER_SPEED_LIMIT)
    if risk_level == "warning":
        return min(cmd_linear_x, WARNING_SPEED_LIMIT)
    return cmd_linear_x


def _turn_bias(left: float, right: float, side_min: float) -> float:
    if side_min > WARNING_DISTANCE:
        return 0.0
    return max(-1.0, min((left - right) * TURN_BIAS_SCALE, 1.0))
