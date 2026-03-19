from pathlib import Path


WORLD_PATH = Path("src/mobile_robot_sim/worlds/indoor_demo.sdf")
SIM_LAUNCH_PATH = Path("src/mobile_robot_sim/launch/sim.launch.py")


def test_world_contains_floor_and_static_obstacles() -> None:
    world_text = WORLD_PATH.read_text(encoding="utf-8")

    assert "<plane>" in world_text or "ground_plane" in world_text.lower()
    assert world_text.count('static">true') >= 3 or world_text.count("<static>true</static>") >= 3
    assert world_text.count("obstacle_") >= 3


def test_sim_launch_wires_gazebo_robot_description_spawn_and_controllers() -> None:
    launch_text = SIM_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "ros_gz_sim" in launch_text
    assert "robot_state_publisher" in launch_text
    assert "joint_state_broadcaster" in launch_text
    assert "diff_drive_controller" in launch_text
    assert "spawn_z" in launch_text
    assert "DeclareLaunchArgument" in launch_text
    assert "spawn" in launch_text.lower()
