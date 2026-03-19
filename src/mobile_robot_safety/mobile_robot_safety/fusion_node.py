from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import time
from typing import Deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String

from .filters import clip_range, smooth_window
from .risk_model import (
    DANGER_DISTANCE as DEFAULT_DANGER_DISTANCE,
    DANGER_SPEED_LIMIT,
    EMERGENCY_FRONT_DISTANCE as DEFAULT_EMERGENCY_DISTANCE,
    TURN_BIAS_SCALE,
    WARNING_DISTANCE as DEFAULT_WARNING_DISTANCE,
    WARNING_SPEED_LIMIT,
    classify_risk,
    fuse_ranges,
    limit_linear_speed,
)


WARNING_DISTANCE = DEFAULT_WARNING_DISTANCE
DANGER_DISTANCE = DEFAULT_DANGER_DISTANCE
EMERGENCY_DISTANCE = DEFAULT_EMERGENCY_DISTANCE
MAX_WARNING_SPEED = WARNING_SPEED_LIMIT
MAX_ANGULAR_SPEED = 1.5
DEFAULT_SENSOR_MAX_RANGE = 2.0
DEFAULT_SENSOR_MIN_RANGE = 0.02
DEFAULT_WINDOW_SIZE = 3
DEFAULT_CMD_TIMEOUT = 0.5
DEFAULT_SENSOR_TIMEOUT = 0.5


@dataclass(frozen=True)
class RiskSnapshot:
    level: str
    turn_bias: float


@dataclass(frozen=True)
class ShapedCommand:
    linear_x: float
    angular_z: float


def shape_command(
    *,
    risk_level: str,
    turn_bias: float,
    linear_x: float,
    angular_z: float,
    max_warning_speed: float = MAX_WARNING_SPEED,
    max_danger_speed: float = DANGER_SPEED_LIMIT,
) -> ShapedCommand:
    limited_linear_x = limit_linear_speed(
        risk_level,
        linear_x,
        warning_speed_limit=max_warning_speed,
        danger_speed_limit=max_danger_speed,
    )

    limited_angular_z = clamp(
        angular_z + turn_bias,
        minimum=-MAX_ANGULAR_SPEED,
        maximum=MAX_ANGULAR_SPEED,
    )
    return ShapedCommand(linear_x=limited_linear_x, angular_z=limited_angular_z)


def clamp(value: float, *, minimum: float, maximum: float) -> float:
    return max(minimum, min(value, maximum))


def sanitize_measurement(value: float, *, min_range: float, max_range: float) -> float | None:
    if not math.isfinite(value) or value <= 0.0:
        return None
    return clip_range(value, min_range=min_range, max_range=max_range)


def is_stale(*, now: float, last_update: float | None, timeout_sec: float) -> bool:
    return last_update is None or (now - last_update) > timeout_sec


def resolve_raw_command(
    *,
    linear_x: float,
    angular_z: float,
    now: float,
    last_command_time: float | None,
    timeout_sec: float,
) -> ShapedCommand:
    if is_stale(now=now, last_update=last_command_time, timeout_sec=timeout_sec):
        return ShapedCommand(linear_x=0.0, angular_z=0.0)
    return ShapedCommand(linear_x=linear_x, angular_z=angular_z)


def evaluate_risk(
    *,
    front: float | None,
    left: float | None,
    right: float | None,
    warning_distance: float,
    danger_distance: float,
    emergency_distance: float,
) -> RiskSnapshot:
    if front is None or left is None or right is None:
        return RiskSnapshot(level="emergency_stop", turn_bias=0.0)

    risk = classify_risk(
        fuse_ranges(front=front, left=left, right=right),
        warning_distance=warning_distance,
        danger_distance=danger_distance,
        emergency_front_distance=emergency_distance,
        turn_bias_scale=TURN_BIAS_SCALE,
    )
    return RiskSnapshot(level=risk.level, turn_bias=risk.turn_bias)


class FusionNode(Node):
    def __init__(self) -> None:
        super().__init__("mobile_robot_safety")

        self.declare_parameter("warning_distance", WARNING_DISTANCE)
        self.declare_parameter("danger_distance", DANGER_DISTANCE)
        self.declare_parameter("emergency_distance", EMERGENCY_DISTANCE)
        self.declare_parameter("max_warning_speed", MAX_WARNING_SPEED)
        self.declare_parameter("ultrasonic_topic", "/sensors/ultrasonic/front_center")
        self.declare_parameter("ir_left_topic", "/sensors/ir/left")
        self.declare_parameter("ir_right_topic", "/sensors/ir/right")
        self.declare_parameter("cmd_vel_raw_topic", "/cmd_vel_raw")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("fusion_risk_state_topic", "/fusion_risk_state")
        self.declare_parameter("sensor_min_range", DEFAULT_SENSOR_MIN_RANGE)
        self.declare_parameter("sensor_max_range", DEFAULT_SENSOR_MAX_RANGE)
        self.declare_parameter("window_size", DEFAULT_WINDOW_SIZE)
        self.declare_parameter("cmd_timeout", DEFAULT_CMD_TIMEOUT)
        self.declare_parameter("sensor_timeout", DEFAULT_SENSOR_TIMEOUT)

        self.warning_distance = self.get_parameter("warning_distance").value
        self.danger_distance = self.get_parameter("danger_distance").value
        self.emergency_distance = self.get_parameter("emergency_distance").value
        self.max_warning_speed = self.get_parameter("max_warning_speed").value
        self.sensor_min_range = self.get_parameter("sensor_min_range").value
        self.sensor_max_range = self.get_parameter("sensor_max_range").value
        self.window_size = int(self.get_parameter("window_size").value)
        self.cmd_timeout = self.get_parameter("cmd_timeout").value
        self.sensor_timeout = self.get_parameter("sensor_timeout").value

        self._sensor_windows: dict[str, Deque[float]] = {
            "front": deque(maxlen=self.window_size),
            "left": deque(maxlen=self.window_size),
            "right": deque(maxlen=self.window_size),
        }
        self._sensor_update_times: dict[str, float | None] = {
            "front": None,
            "left": None,
            "right": None,
        }
        self._latest_raw_cmd = Twist()
        self._last_cmd_time: float | None = None

        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        risk_state_topic = self.get_parameter("fusion_risk_state_topic").value

        self._cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self._risk_pub = self.create_publisher(String, risk_state_topic, 10)

        self.create_subscription(
            Twist,
            self.get_parameter("cmd_vel_raw_topic").value,
            self._handle_raw_cmd,
            10,
        )
        self.create_subscription(
            Range,
            self.get_parameter("ultrasonic_topic").value,
            lambda msg: self._handle_sensor_update("front", msg),
            10,
        )
        self.create_subscription(
            Range,
            self.get_parameter("ir_left_topic").value,
            lambda msg: self._handle_sensor_update("left", msg),
            10,
        )
        self.create_subscription(
            Range,
            self.get_parameter("ir_right_topic").value,
            lambda msg: self._handle_sensor_update("right", msg),
            10,
        )

    def _handle_sensor_update(self, sensor_name: str, msg: Range) -> None:
        min_range = self.sensor_min_range if msg.min_range <= 0.0 else msg.min_range
        max_range = self.sensor_max_range if msg.max_range <= 0.0 else msg.max_range
        clipped = sanitize_measurement(msg.range, min_range=min_range, max_range=max_range)
        if clipped is None:
            self._sensor_windows[sensor_name].clear()
            self._sensor_update_times[sensor_name] = None
            self._publish_shaped_command()
            return
        self._sensor_windows[sensor_name].append(clipped)
        self._sensor_update_times[sensor_name] = time.monotonic()
        self._publish_shaped_command()

    def _handle_raw_cmd(self, msg: Twist) -> None:
        self._latest_raw_cmd = msg
        self._last_cmd_time = time.monotonic()
        self._publish_shaped_command()

    def _publish_shaped_command(self) -> None:
        now = time.monotonic()
        risk = evaluate_risk(
            front=self._sensor_value("front", now),
            left=self._sensor_value("left", now),
            right=self._sensor_value("right", now),
            warning_distance=self.warning_distance,
            danger_distance=self.danger_distance,
            emergency_distance=self.emergency_distance,
        )
        raw_command = resolve_raw_command(
            linear_x=self._latest_raw_cmd.linear.x,
            angular_z=self._latest_raw_cmd.angular.z,
            now=now,
            last_command_time=self._last_cmd_time,
            timeout_sec=self.cmd_timeout,
        )
        shaped = shape_command(
            risk_level=risk.level,
            turn_bias=risk.turn_bias,
            linear_x=raw_command.linear_x,
            angular_z=raw_command.angular_z,
            max_warning_speed=self.max_warning_speed,
        )

        cmd_msg = Twist()
        cmd_msg.linear.x = shaped.linear_x
        cmd_msg.angular.z = shaped.angular_z
        self._cmd_pub.publish(cmd_msg)

        risk_msg = String()
        risk_msg.data = risk.level
        self._risk_pub.publish(risk_msg)

    def _sensor_value(self, sensor_name: str, now: float) -> float | None:
        values = self._sensor_windows[sensor_name]
        if not values:
            return None
        if is_stale(
            now=now,
            last_update=self._sensor_update_times[sensor_name],
            timeout_sec=self.sensor_timeout,
        ):
            return None
        return smooth_window(values)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
