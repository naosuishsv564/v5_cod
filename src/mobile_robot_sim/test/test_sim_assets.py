import importlib.util
import os
import re
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
WORLD_PATH = REPO_ROOT / "src/mobile_robot_sim/worlds/indoor_demo.sdf"
SIM_LAUNCH_PATH = REPO_ROOT / "src/mobile_robot_sim/launch/sim.launch.py"
VIRTUAL_SENSOR_SCRIPT_PATH = REPO_ROOT / "src/mobile_robot_sim/scripts/virtual_range_sensors.py"
BRINGUP_PACKAGE_PATH = REPO_ROOT / "src/mobile_robot_bringup/package.xml"
DESCRIPTION_XACRO_PATH = REPO_ROOT / "src/mobile_robot_description/urdf/mobile_robot.urdf.xacro"
os.environ.setdefault("ROS_LOG_DIR", "/tmp/ros_logs")


def load_launch_description(launch_path: Path, module_name: str):
    spec = importlib.util.spec_from_file_location(module_name, launch_path)
    assert spec is not None and spec.loader is not None

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def describe_substitutions(items) -> str:
    return "".join(getattr(item, "describe", lambda: str(item))() for item in items).strip("'")


def node_name(node) -> str:
    return node.__dict__["_Node__node_name"]


def node_package(node) -> str:
    return node.__dict__["_Node__package"]


def node_executable(node) -> str:
    return node.__dict__["_Node__node_executable"]


def node_parameters(node):
    return node.__dict__["_Node__parameters"]


def inline_parameter_map(node) -> dict[str, str | bool]:
    normalized: dict[str, str | bool] = {}
    for parameter in node_parameters(node):
        if not isinstance(parameter, dict):
            continue
        for key, value in parameter.items():
            normalized[describe_substitutions(key)] = (
                describe_substitutions(value) if isinstance(value, tuple) else value
            )
    return normalized


def test_world_contains_floor_and_static_obstacles() -> None:
    world_text = WORLD_PATH.read_text(encoding="utf-8")

    assert "<plane>" in world_text or "ground_plane" in world_text.lower()
    static_obstacles = re.findall(
        r'<model\s+name="(obstacle_[^"]+)">(?:(?!<model).)*?<static>true</static>',
        world_text,
        flags=re.DOTALL,
    )
    assert len(static_obstacles) >= 3


def test_sim_launch_wires_gazebo_robot_description_spawn_and_controllers() -> None:
    launch_description = load_launch_description(SIM_LAUNCH_PATH, "sim_launch")
    node_actions = [
        entity
        for entity in launch_description.entities
        if entity.__class__.__name__ == "Node"
    ]

    assert any(
        node_package(entity) == "robot_state_publisher"
        and node_executable(entity) == "robot_state_publisher"
        for entity in node_actions
    )
    assert any(
        node_package(entity) == "ros_gz_sim" and node_executable(entity) == "create"
        for entity in node_actions
    )
    assert any(
        node_package(entity) == "mobile_robot_sim"
        and node_executable(entity) == "virtual_range_sensors"
        for entity in node_actions
    )
    assert "ros2_control_node" not in SIM_LAUNCH_PATH.read_text(encoding="utf-8")


def test_robot_description_uses_gz_ros2_control_integration() -> None:
    xacro_text = DESCRIPTION_XACRO_PATH.read_text(encoding="utf-8")

    assert "mock_components/GenericSystem" not in xacro_text
    assert "gz_ros2_control/GazeboSimSystem" in xacro_text
    assert 'filename="libgz_ros2_control-system.so"' in xacro_text
    assert "gz_ros2_control::GazeboSimROS2ControlPlugin" in xacro_text
    assert "controllers.yaml" in xacro_text


def test_sim_launch_starts_virtual_range_sensors_from_sim_world() -> None:
    assert VIRTUAL_SENSOR_SCRIPT_PATH.is_file(), "virtual_range_sensors.py should exist"

    launch_description = load_launch_description(SIM_LAUNCH_PATH, "sim_virtual_sensor_launch")
    virtual_sensor_node = next(
        entity
        for entity in launch_description.entities
        if entity.__class__.__name__ == "Node" and node_name(entity) == "virtual_range_sensors"
    )
    inline_parameters = inline_parameter_map(virtual_sensor_node)

    assert "world_sdf" in inline_parameters
    assert "indoor_demo.sdf" in str(inline_parameters["world_sdf"])
    assert "indoor_demo.sdf" in SIM_LAUNCH_PATH.read_text(encoding="utf-8")
    assert "/sensors/fused_scan" in VIRTUAL_SENSOR_SCRIPT_PATH.read_text(encoding="utf-8")


def test_bringup_package_keeps_core_runtime_dependencies() -> None:
    package_text = BRINGUP_PACKAGE_PATH.read_text(encoding="utf-8")

    assert "<exec_depend>mobile_robot_sim</exec_depend>" in package_text
    assert "<exec_depend>teleop_twist_keyboard</exec_depend>" in package_text
    assert "<exec_depend>twist_mux</exec_depend>" in package_text
