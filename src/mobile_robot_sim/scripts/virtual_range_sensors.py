#!/usr/bin/env python3

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, Range
from tf2_ros import Buffer, TransformException, TransformListener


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
    radiation_type: int
    field_of_view: float
    min_range: float
    max_range: float


ULTRASONIC_SENSOR = SensorSpec(
    topic="/sensors/ultrasonic/front_center",
    frame_id="ultrasonic_link",
    radiation_type=Range.ULTRASOUND,
    field_of_view=0.35,
    min_range=0.02,
    max_range=2.5,
)
IR_LEFT_SENSOR = SensorSpec(
    topic="/sensors/ir/left",
    frame_id="ir_left_link",
    radiation_type=Range.INFRARED,
    field_of_view=0.18,
    min_range=0.02,
    max_range=1.8,
)
IR_RIGHT_SENSOR = SensorSpec(
    topic="/sensors/ir/right",
    frame_id="ir_right_link",
    radiation_type=Range.INFRARED,
    field_of_view=0.18,
    min_range=0.02,
    max_range=1.8,
)
SENSOR_SPECS = (ULTRASONIC_SENSOR, IR_LEFT_SENSOR, IR_RIGHT_SENSOR)
TF_WARNING_INTERVAL_SEC = 5.0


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
        model_x, model_y, _, _, _, model_yaw = parse_pose_text(model.findtext("pose"))
        for link in model.findall("./link"):
            link_x, link_y, link_yaw = combine_planar_pose(
                model_x,
                model_y,
                model_yaw,
                parse_pose_text(link.findtext("pose")),
            )
            for collision in link.findall("./collision"):
                geometry_size = collision.find("./geometry/box/size")
                if geometry_size is None or geometry_size.text is None:
                    continue

                collision_x, collision_y, collision_yaw = combine_planar_pose(
                    link_x,
                    link_y,
                    link_yaw,
                    parse_pose_text(collision.findtext("pose")),
                )
                size_x, size_y, _ = (float(token) for token in geometry_size.text.split())
                obstacles.append(
                    BoxObstacle(
                        center_x=collision_x,
                        center_y=collision_y,
                        half_x=size_x / 2.0,
                        half_y=size_y / 2.0,
                        yaw=collision_yaw,
                    )
                )

    return obstacles


def rotate_vector(x: float, y: float, yaw: float) -> tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (x * cos_yaw) - (y * sin_yaw), (x * sin_yaw) + (y * cos_yaw)


def combine_planar_pose(
    parent_x: float,
    parent_y: float,
    parent_yaw: float,
    child_pose: tuple[float, float, float, float, float, float],
) -> tuple[float, float, float]:
    child_x, child_y, _, _, _, child_yaw = child_pose
    rotated_x, rotated_y = rotate_vector(child_x, child_y, parent_yaw)
    return (
        parent_x + rotated_x,
        parent_y + rotated_y,
        parent_yaw + child_yaw,
    )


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
        self.declare_parameter("robot_base_frame", "base_link")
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
        self._robot_base_frame = self.get_parameter("robot_base_frame").value
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        self._last_tf_warning_times: dict[str, float] = {}

        self._scan_topic = self.get_parameter("scan_topic").value
        self._scan_frame_id = self._robot_base_frame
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
        self._scan_time = publish_period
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
        scan_msg.scan_time = self._scan_time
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
        sensor_pose = self._lookup_sensor_pose(spec.frame_id)
        if sensor_pose is None:
            self._warn_missing_sensor_pose(spec.frame_id)
            return spec.min_range

        sensor_offset_x, sensor_offset_y, sensor_yaw = sensor_pose
        sensor_x_offset, sensor_y_offset = rotate_vector(sensor_offset_x, sensor_offset_y, robot_yaw)
        sensor_x = robot_x + sensor_x_offset
        sensor_y = robot_y + sensor_y_offset
        heading = robot_yaw + sensor_yaw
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

    def _warn_missing_sensor_pose(self, sensor_frame_id: str) -> None:
        warning_times = getattr(self, "_last_tf_warning_times", {})
        self._last_tf_warning_times = warning_times

        now = time.monotonic()
        last_warning = warning_times.get(sensor_frame_id)
        if last_warning is not None and (now - last_warning) < TF_WARNING_INTERVAL_SEC:
            return

        warning_times[sensor_frame_id] = now
        try:
            self.get_logger().warning(
                f"TF for sensor frame '{sensor_frame_id}' is unavailable; publishing minimum range for fail-closed safety."
            )
        except Exception:
            return

    def _lookup_sensor_pose(self, sensor_frame_id: str) -> tuple[float, float, float] | None:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._robot_base_frame,
                sensor_frame_id,
                Time(),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return (
            translation.x,
            translation.y,
            quaternion_to_yaw(rotation.z, rotation.w),
        )


def shutdown_node(node: Node, *, ok_fn=None, shutdown_fn=None) -> None:
    node.destroy_node()
    ok_fn = rclpy.ok if ok_fn is None else ok_fn
    shutdown_fn = rclpy.shutdown if shutdown_fn is None else shutdown_fn
    if ok_fn():
        shutdown_fn()


def main() -> None:
    rclpy.init()
    node = VirtualRangeSensors()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        shutdown_node(node)


if __name__ == "__main__":
    main()
