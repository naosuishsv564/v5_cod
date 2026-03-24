from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    world = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_sim"), "worlds", "indoor_demo.sdf"]
    )
    robot_xacro = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_description"), "urdf", "mobile_robot.urdf.xacro"]
    )
    gazebo_launch = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
    )

    robot_description_content = Command([FindExecutable(name="xacro"), " ", robot_xacro])
    robot_description = ParameterValue(robot_description_content, value_type=str)

    spawn_z = LaunchConfiguration("spawn_z")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={"gz_args": ["-r ", world]}.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "mobile_robot",
            "-string",
            robot_description_content,
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            spawn_z,
        ],
        output="screen",
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    virtual_range_sensors = Node(
        package="mobile_robot_sim",
        executable="virtual_range_sensors",
        name="virtual_range_sensors",
        parameters=[{"world_sdf": world, "use_sim_time": True}],
        output="screen",
    )

    load_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[joint_state_broadcaster])
    )
    load_diff_drive_controller = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster, on_exit=[diff_drive_controller])
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("spawn_z", default_value="0.02"),
            gazebo,
            state_publisher,
            spawn_robot,
            load_joint_state_broadcaster,
            load_diff_drive_controller,
            virtual_range_sensors,
        ]
    )
