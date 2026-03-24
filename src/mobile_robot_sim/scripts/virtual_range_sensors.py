#!/usr/bin/env python3

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range


@dataclass(frozen=True)
class BoxObstacle:
    center_x: float
    center_y: float
    half_x: float
    half_y: float
    yaw: float


@dataclass(frozen=True)
class SensorSpec:
    topic: str
    frame_id: str
    offset_x: float
    offset_y: float
    yaw: float
    radiation_type: int
    field_of_view: float
    min_range: float
    max_range: float


ULTRASONIC_SENSOR = SensorSpec(
    topic="/sensors/ultrasonic/front_center",
    frame_id="ultrasonic_link",
    offset_x=0.205,
    offset_y=0.0,
    yaw=0.0,
    radiation_type=Range.ULTRASOUND,
    field_of_view=0.35,
    min_range=0.02,
    max_range=2.5,
)
IR_LEFT_SENSOR = SensorSpec(
    topic="/sensors/ir/left",
    frame_id="ir_left_link",
    offset_x=0.185,
    offset_y=0.055,
    yaw=math.pi / 7.2,
    radiation_type=Range.INFRARED,
    field_of_view=0.18,
    min_range=0.02,
    max_range=1.8,
)
IR_RIGHT_SENSOR = SensorSpec(
    topic="/sensors/ir/right",
    frame_id="ir_right_link",
    offset_x=0.185,
    offset_y=-0.055,
    yaw=-math.pi / 7.2,
    radiation_type=Range.INFRARED,
    field_of_view=0.18,
    min_range=0.02,
    max_range=1.8,
)
SENSOR_SPECS = (ULTRASONIC_SENSOR, IR_LEFT_SENSOR, IR_RIGHT_SENSOR)


def parse_pose_text(pose_text: str | None) -> tuple[float, float, float, float, float, float]:
    if not pose_text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    values = [float(token) for token in pose_text.split()]
    while len(values) < 6:
        values.append(0.0)
    return tuple(values[:6])  # type: ignore[return-value]


def load_box_obstacles(world_sdf_path: Path) -> list[BoxObstacle]:
    root = ET.parse(world_sdf_path).getroot()
    obstacles: list[BoxObstacle] = []

    for model in root.findall(".//world/model"):
        geometry_size = model.find("./link/collision/geometry/box/size")
        if geometry_size is None or geometry_size.text is None:
            continue

        model_x, model_y, _, _, _, model_yaw = parse_pose_text(model.findtext("pose"))
        size_x, size_y, _ = (float(token) for token in geometry_size.text.split())
        obstacles.append(
            BoxObstacle(
                center_x=model_x,
                center_y=model_y,
                half_x=size_x / 2.0,
                half_y=size_y / 2.0,
                yaw=model_yaw,
            )
        )

    return obstacles


def rotate_vector(x: float, y: float, yaw: float) -> tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (x * cos_yaw) - (y * sin_yaw), (x * sin_yaw) + (y * cos_yaw)


def quaternion_to_yaw(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - (2.0 * z * z))


def ray_box_distance(
    origin_x: float,
    origin_y: float,
    heading: float,
    obstacle: BoxObstacle,
) -> float | None:
    relative_x = origin_x - obstacle.center_x
    relative_y = origin_y - obstacle.center_y
    local_x, local_y = rotate_vector(relative_x, relative_y, -obstacle.yaw)
    direction_x, direction_y = rotate_vector(math.cos(heading), math.sin(heading), -obstacle.yaw)

    t_min = -math.inf
    t_max = math.inf
    bounds = ((local_x, direction_x, obstacle.half_x), (local_y, direction_y, obstacle.half_y))

    for origin_component, direction_component, extent in bounds:
        if math.isclose(direction_component, 0.0, abs_tol=1e-9):
            if abs(origin_component) > extent:
                return None
            continue

        t1 = (-extent - origin_component) / direction_component
        t2 = (extent - origin_component) / direction_component
        entry = min(t1, t2)
        exit_ = max(t1, t2)
        t_min = max(t_min, entry)
        t_max = min(t_max, exit_)

        if t_min > t_max:
            return None

    if t_max < 0.0:
        return None

    return max(t_min, 0.0)


def raycast_distance(
    origin_x: float,
    origin_y: float,
    heading: float,
    obstacles: list[BoxObstacle],
    min_range: float,
    max_range: float,
) -> float:
    closest_distance = max_range

    for obstacle in obstacles:
        hit_distance = ray_box_distance(origin_x, origin_y, heading, obstacle)
        if hit_distance is None:
            continue
        if min_range <= hit_distance < closest_distance:
            closest_distance = hit_distance

    return closest_distance


class VirtualRangeSensors(Node):
    def __init__(self) -> None:
        super().__init__("virtual_range_sensors")

        self.declare_parameter("world_sdf", "")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("scan_topic", "/sensors/fused_scan")
        self.declare_parameter("scan_frame_id", "base_link")
        self.declare_parameter("scan_angle_min", -1.05)
        self.declare_parameter("scan_angle_max", 1.05)
        self.declare_parameter("scan_beam_count", 61)
        self.declare_parameter("scan_min_range", 0.02)
        self.declare_parameter("scan_max_range", 2.5)
        self.declare_parameter("publish_rate_hz", 10.0)

        world_sdf = Path(self.get_parameter("world_sdf").value)
        if not world_sdf.is_file():
            raise FileNotFoundError(f"world_sdf does not exist: {world_sdf}")

        self._obstacles = load_box_obstacles(world_sdf)
        self._pose: tuple[float, float, float] | None = None

        self._scan_topic = self.get_parameter("scan_topic").value
        self._scan_frame_id = self.get_parameter("scan_frame_id").value
        self._scan_angle_min = float(self.get_parameter("scan_angle_min").value)
        self._scan_angle_max = float(self.get_parameter("scan_angle_max").value)
        self._scan_beam_count = int(self.get_parameter("scan_beam_count").value)
        self._scan_min_range = float(self.get_parameter("scan_min_range").value)
        self._scan_max_range = float(self.get_parameter("scan_max_range").value)

        self._range_publishers = {
            spec.frame_id: self.create_publisher(Range, spec.topic, 10) for spec in SENSOR_SPECS
        }
        self._scan_publisher = self.create_publisher(LaserScan, self._scan_topic, 10)

        self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self._handle_odom,
            10,
        )

        publish_period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(publish_period, self._publish_virtual_sensors)

    def _handle_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        self._pose = (
            pose.position.x,
            pose.position.y,
            quaternion_to_yaw(pose.orientation.z, pose.orientation.w),
        )

    def _publish_virtual_sensors(self) -> None:
        if self._pose is None:
            return

        stamp = self.get_clock().now().to_msg()

        for spec in SENSOR_SPECS:
            distance = self._sensor_distance(spec)
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = spec.frame_id
            msg.radiation_type = spec.radiation_type
            msg.field_of_view = spec.field_of_view
            msg.min_range = spec.min_range
            msg.max_range = spec.max_range
            msg.range = distance
            self._range_publishers[spec.frame_id].publish(msg)

        scan_msg = LaserScan()
        scan_msg.header.stamp = stamp
        scan_msg.header.frame_id = self._scan_frame_id
        scan_msg.angle_min = self._scan_angle_min
        scan_msg.angle_max = self._scan_angle_max
        scan_msg.range_min = self._scan_min_range
        scan_msg.range_max = self._scan_max_range
        scan_msg.scan_time = 0.1
        scan_msg.time_increment = 0.0
        if self._scan_beam_count <= 1:
            scan_msg.angle_increment = 0.0
            scan_msg.ranges = [self._scan_distance(0.0)]
        else:
            scan_msg.angle_increment = (
                self._scan_angle_max - self._scan_angle_min
            ) / float(self._scan_beam_count - 1)
            scan_msg.ranges = [
                self._scan_distance(self._scan_angle_min + (index * scan_msg.angle_increment))
                for index in range(self._scan_beam_count)
            ]
        self._scan_publisher.publish(scan_msg)

    def _sensor_distance(self, spec: SensorSpec) -> float:
        assert self._pose is not None
        robot_x, robot_y, robot_yaw = self._pose
        sensor_x_offset, sensor_y_offset = rotate_vector(spec.offset_x, spec.offset_y, robot_yaw)
        sensor_x = robot_x + sensor_x_offset
        sensor_y = robot_y + sensor_y_offset
        heading = robot_yaw + spec.yaw
        return raycast_distance(
            sensor_x,
            sensor_y,
            heading,
            self._obstacles,
            spec.min_range,
            spec.max_range,
        )

    def _scan_distance(self, relative_angle: float) -> float:
        assert self._pose is not None
        robot_x, robot_y, robot_yaw = self._pose
        return raycast_distance(
            robot_x,
            robot_y,
            robot_yaw + relative_angle,
            self._obstacles,
            self._scan_min_range,
            self._scan_max_range,
        )


def main() -> None:
    rclpy.init()
    node = VirtualRangeSensors()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
