import re
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
WORLD_PATH = REPO_ROOT / "src/mobile_robot_sim/worlds/indoor_demo.sdf"
SIM_LAUNCH_PATH = REPO_ROOT / "src/mobile_robot_sim/launch/sim.launch.py"
VIRTUAL_SENSOR_SCRIPT_PATH = REPO_ROOT / "src/mobile_robot_sim/scripts/virtual_range_sensors.py"
BRINGUP_PACKAGE_PATH = REPO_ROOT / "src/mobile_robot_bringup/package.xml"
DESCRIPTION_XACRO_PATH = REPO_ROOT / "src/mobile_robot_description/urdf/mobile_robot.urdf.xacro"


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
    launch_text = SIM_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "ros_gz_sim" in launch_text
    assert "robot_state_publisher" in launch_text
    assert "joint_state_broadcaster" in launch_text
    assert "diff_drive_controller" in launch_text
    assert "spawn_z" in launch_text
    assert "DeclareLaunchArgument" in launch_text
    assert "ros2_control_node" not in launch_text
    assert re.search(
        r"spawn_robot\s*=\s*Node\((?:(?!Node\().)*?-z\",\s*spawn_z",
        launch_text,
        flags=re.DOTALL,
    )
    assert re.search(
        r'joint_state_broadcaster\s*=\s*Node\((?:(?!Node\().)*?"/controller_manager"',
        launch_text,
        flags=re.DOTALL,
    )
    assert re.search(
        r'diff_drive_controller\s*=\s*Node\((?:(?!Node\().)*?"/controller_manager"',
        launch_text,
        flags=re.DOTALL,
    )


def test_robot_description_uses_gz_ros2_control_integration() -> None:
    xacro_text = DESCRIPTION_XACRO_PATH.read_text(encoding="utf-8")

    assert "mock_components/GenericSystem" not in xacro_text
    assert "gz_ros2_control/GazeboSimSystem" in xacro_text
    assert 'filename="libgz_ros2_control-system.so"' in xacro_text
    assert "gz_ros2_control::GazeboSimROS2ControlPlugin" in xacro_text
    assert "controllers.yaml" in xacro_text


def test_sim_launch_starts_virtual_range_sensors_from_sim_world() -> None:
    assert VIRTUAL_SENSOR_SCRIPT_PATH.is_file(), "virtual_range_sensors.py should exist"

    launch_text = SIM_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "virtual_range_sensors" in launch_text
    assert "indoor_demo.sdf" in launch_text
    assert "/sensors/fused_scan" in VIRTUAL_SENSOR_SCRIPT_PATH.read_text(encoding="utf-8")


def test_bringup_package_keeps_core_runtime_dependencies() -> None:
    package_text = BRINGUP_PACKAGE_PATH.read_text(encoding="utf-8")

    assert "<exec_depend>mobile_robot_sim</exec_depend>" in package_text
    assert "<exec_depend>teleop_twist_keyboard</exec_depend>" in package_text
    assert "<exec_depend>twist_mux</exec_depend>" in package_text
