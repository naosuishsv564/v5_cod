from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    sim_launch = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_sim"), "launch", "sim.launch.py"]
    )
    twist_mux_config = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_bringup"), "config", "twist_mux.yaml"]
    )
    fusion_params = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_safety"), "config", "fusion_params.yaml"]
    )

    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch)),
            Node(
                package="twist_mux",
                executable="twist_mux",
                parameters=[twist_mux_config, {"use_sim_time": True}],
                remappings=[("/cmd_vel_out", "/cmd_vel_raw")],
                output="screen",
            ),
            Node(
                package="mobile_robot_safety",
                executable="fusion_node",
                name="mobile_robot_safety",
                parameters=[fusion_params, {"use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="teleop_twist_keyboard",
                executable="teleop_twist_keyboard",
                name="teleop_twist_keyboard",
                emulate_tty=True,
                remappings=[("/cmd_vel", "/cmd_vel_teleop")],
                output="screen",
            ),
        ]
    )
