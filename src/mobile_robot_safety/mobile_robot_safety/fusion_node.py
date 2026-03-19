from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String

from .filters import clip_range, smooth_window
from .risk_model import DANGER_SPEED_LIMIT


WARNING_DISTANCE = 0.45
DANGER_DISTANCE = 0.25
EMERGENCY_DISTANCE = 0.18
MAX_WARNING_SPEED = 0.15
MAX_ANGULAR_SPEED = 1.5
TURN_BIAS_GAIN = 0.8
DEFAULT_SENSOR_MAX_RANGE = 2.0
DEFAULT_SENSOR_MIN_RANGE = 0.02
DEFAULT_WINDOW_SIZE = 3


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
    limited_linear_x = linear_x
    if linear_x > 0.0:
        if risk_level == "emergency_stop":
            limited_linear_x = 0.0
        elif risk_level == "danger":
            limited_linear_x = min(linear_x, max_danger_speed)
        elif risk_level == "warning":
            limited_linear_x = min(linear_x, max_warning_speed)

    limited_angular_z = clamp(
        angular_z + (turn_bias * TURN_BIAS_GAIN),
        minimum=-MAX_ANGULAR_SPEED,
        maximum=MAX_ANGULAR_SPEED,
    )
    return ShapedCommand(linear_x=limited_linear_x, angular_z=limited_angular_z)


def clamp(value: float, *, minimum: float, maximum: float) -> float:
    return max(minimum, min(value, maximum))


def evaluate_risk(
    *,
    front: float,
    left: float,
    right: float,
    warning_distance: float,
    danger_distance: float,
    emergency_distance: float,
) -> RiskSnapshot:
    if front <= emergency_distance:
        return RiskSnapshot(level="emergency_stop", turn_bias=0.0)

    side_min = min(left, right)
    if front <= danger_distance or side_min <= danger_distance:
        return RiskSnapshot(level="danger", turn_bias=compute_turn_bias(left=left, right=right, warning_distance=warning_distance))

    if front <= warning_distance or side_min <= warning_distance:
        return RiskSnapshot(level="warning", turn_bias=compute_turn_bias(left=left, right=right, warning_distance=warning_distance))

    return RiskSnapshot(level="safe", turn_bias=0.0)


def compute_turn_bias(*, left: float, right: float, warning_distance: float) -> float:
    side_min = min(left, right)
    if side_min > warning_distance:
        return 0.0
    return clamp(left - right, minimum=-1.0, maximum=1.0)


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

        self.warning_distance = self.get_parameter("warning_distance").value
        self.danger_distance = self.get_parameter("danger_distance").value
        self.emergency_distance = self.get_parameter("emergency_distance").value
        self.max_warning_speed = self.get_parameter("max_warning_speed").value
        self.sensor_min_range = self.get_parameter("sensor_min_range").value
        self.sensor_max_range = self.get_parameter("sensor_max_range").value
        self.window_size = int(self.get_parameter("window_size").value)

        self._sensor_windows: dict[str, Deque[float]] = {
            "front": deque(maxlen=self.window_size),
            "left": deque(maxlen=self.window_size),
            "right": deque(maxlen=self.window_size),
        }
        self._latest_raw_cmd = Twist()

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
        clipped = clip_range(msg.range, min_range=min_range, max_range=max_range)
        self._sensor_windows[sensor_name].append(clipped)
        self._publish_shaped_command()

    def _handle_raw_cmd(self, msg: Twist) -> None:
        self._latest_raw_cmd = msg
        self._publish_shaped_command()

    def _publish_shaped_command(self) -> None:
        risk = evaluate_risk(
            front=self._sensor_value("front"),
            left=self._sensor_value("left"),
            right=self._sensor_value("right"),
            warning_distance=self.warning_distance,
            danger_distance=self.danger_distance,
            emergency_distance=self.emergency_distance,
        )
        shaped = shape_command(
            risk_level=risk.level,
            turn_bias=risk.turn_bias,
            linear_x=self._latest_raw_cmd.linear.x,
            angular_z=self._latest_raw_cmd.angular.z,
            max_warning_speed=self.max_warning_speed,
        )

        cmd_msg = Twist()
        cmd_msg.linear.x = shaped.linear_x
        cmd_msg.angular.z = shaped.angular_z
        self._cmd_pub.publish(cmd_msg)

        risk_msg = String()
        risk_msg.data = risk.level
        self._risk_pub.publish(risk_msg)

    def _sensor_value(self, sensor_name: str) -> float:
        values = self._sensor_windows[sensor_name]
        if not values:
            return self.sensor_max_range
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
