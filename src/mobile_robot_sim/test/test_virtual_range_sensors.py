from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import sys


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT_PATH = REPO_ROOT / "src/mobile_robot_sim/scripts/virtual_range_sensors.py"
WORLD_PATH = REPO_ROOT / "src/mobile_robot_sim/worlds/indoor_demo.sdf"


def load_virtual_sensor_module():
    spec = importlib.util.spec_from_file_location("virtual_range_sensors", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None

    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_world_parser_loads_box_obstacles() -> None:
    module = load_virtual_sensor_module()

    obstacles = module.load_box_obstacles(WORLD_PATH)

    assert len(obstacles) >= 7
    assert all(obstacle.half_x > 0.0 for obstacle in obstacles)
    assert all(obstacle.half_y > 0.0 for obstacle in obstacles)


def test_world_parser_combines_model_link_and_collision_poses(tmp_path) -> None:
    module = load_virtual_sensor_module()
    custom_world = tmp_path / "custom_world.sdf"
    custom_world.write_text(
        """<?xml version="1.0"?>
<sdf version="1.10">
  <world name="test_world">
    <model name="offset_box">
      <pose>1.0 2.0 0 0 0 1.57079632679</pose>
      <link name="link">
        <pose>0.5 0.0 0 0 0 0</pose>
        <collision name="collision">
          <pose>0.0 0.25 0 0 0 0.2</pose>
          <geometry>
            <box>
              <size>0.4 0.8 1.0</size>
            </box>
          </geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>
""",
        encoding="utf-8",
    )

    obstacles = module.load_box_obstacles(custom_world)

    assert len(obstacles) == 1
    assert math.isclose(obstacles[0].center_x, 0.75, rel_tol=1e-9, abs_tol=1e-9)
    assert math.isclose(obstacles[0].center_y, 2.5, rel_tol=1e-9, abs_tol=1e-9)
    assert math.isclose(obstacles[0].half_x, 0.2, rel_tol=1e-9, abs_tol=1e-9)
    assert math.isclose(obstacles[0].half_y, 0.4, rel_tol=1e-9, abs_tol=1e-9)
    assert math.isclose(obstacles[0].yaw, (math.pi / 2.0) + 0.2, rel_tol=1e-9, abs_tol=1e-9)


def test_forward_raycast_hits_front_box_at_expected_distance() -> None:
    module = load_virtual_sensor_module()

    obstacles = module.load_box_obstacles(WORLD_PATH)
    distance = module.raycast_distance(
        origin_x=0.0,
        origin_y=0.0,
        heading=0.0,
        obstacles=obstacles,
        min_range=0.02,
        max_range=2.5,
    )

    assert math.isclose(distance, 1.0, rel_tol=1e-9, abs_tol=1e-9)


def test_sensor_distance_fails_closed_when_tf_pose_is_missing() -> None:
    module = load_virtual_sensor_module()
    node = module.VirtualRangeSensors.__new__(module.VirtualRangeSensors)
    node._pose = (0.0, 0.0, 0.0)
    node._obstacles = []
    node._lookup_sensor_pose = lambda frame_id: None

    distance = node._sensor_distance(module.ULTRASONIC_SENSOR)

    assert distance == module.ULTRASONIC_SENSOR.min_range


def test_sensor_distance_uses_tf_pose_for_origin_and_heading() -> None:
    module = load_virtual_sensor_module()
    node = module.VirtualRangeSensors.__new__(module.VirtualRangeSensors)
    node._pose = (1.0, 2.0, math.pi / 2.0)
    node._obstacles = [
        module.BoxObstacle(center_x=1.0, center_y=4.0, half_x=0.1, half_y=0.1, yaw=0.0)
    ]
    node._lookup_sensor_pose = lambda frame_id: (1.0, 0.0, 0.0)

    distance = node._sensor_distance(module.ULTRASONIC_SENSOR)

    assert math.isclose(distance, 0.9, rel_tol=1e-9, abs_tol=1e-9)


def test_shutdown_node_skips_rclpy_shutdown_when_context_is_already_closed() -> None:
    module = load_virtual_sensor_module()
    calls: list[str] = []

    class FakeNode:
        def destroy_node(self) -> None:
            calls.append("destroy")

    module.shutdown_node(
        FakeNode(),
        ok_fn=lambda: False,
        shutdown_fn=lambda: calls.append("shutdown"),
    )

    assert calls == ["destroy"]


def test_shutdown_node_calls_rclpy_shutdown_when_context_is_still_open() -> None:
    module = load_virtual_sensor_module()
    calls: list[str] = []

    class FakeNode:
        def destroy_node(self) -> None:
            calls.append("destroy")

    module.shutdown_node(
        FakeNode(),
        ok_fn=lambda: True,
        shutdown_fn=lambda: calls.append("shutdown"),
    )

    assert calls == ["destroy", "shutdown"]
