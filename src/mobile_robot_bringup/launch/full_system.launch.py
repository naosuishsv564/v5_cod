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
    navigation_launch = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_navigation"), "launch", "navigation.launch.py"]
    )
    twist_mux_config = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_bringup"), "config", "twist_mux.yaml"]
    )
    fusion_params = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_safety"), "config", "fusion_params.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_description"), "rviz", "mobile_robot.rviz"]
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
            IncludeLaunchDescription(PythonLaunchDescriptionSource(navigation_launch)),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ]
    )
