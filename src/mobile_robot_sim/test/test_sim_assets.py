from pathlib import Path
import re


WORLD_PATH = Path("src/mobile_robot_sim/worlds/indoor_demo.sdf")
SIM_LAUNCH_PATH = Path("src/mobile_robot_sim/launch/sim.launch.py")
BRINGUP_PACKAGE_PATH = Path("src/mobile_robot_bringup/package.xml")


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
    assert re.search(
        r"spawn_robot\s*=\s*Node\((?:(?!Node\().)*?-z\",\s*spawn_z",
        launch_text,
        flags=re.DOTALL,
    )


def test_teleop_bringup_package_stays_within_task_3_scope() -> None:
    package_text = BRINGUP_PACKAGE_PATH.read_text(encoding="utf-8")

    assert "<exec_depend>mobile_robot_sim</exec_depend>" in package_text
    assert "<exec_depend>teleop_twist_keyboard</exec_depend>" in package_text
    assert "<exec_depend>twist_mux</exec_depend>" in package_text
    assert "<exec_depend>mobile_robot_navigation</exec_depend>" not in package_text
    assert "<exec_depend>mobile_robot_safety</exec_depend>" not in package_text
