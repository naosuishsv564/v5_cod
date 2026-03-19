from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    controllers_file = PathJoinSubstitution(
        [FindPackageShare("mobile_robot_description"), "ros2_control", "controllers.yaml"]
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

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True},
            controllers_file,
        ],
        remappings=[
            ("/diff_drive_controller/cmd_vel_unstamped", "/cmd_vel_raw"),
            ("/diff_drive_controller/odom", "/odom"),
        ],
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

    return LaunchDescription(
        [
            DeclareLaunchArgument("spawn_z", default_value="0.02"),
            gazebo,
            state_publisher,
            controller_manager,
            spawn_robot,
            joint_state_broadcaster,
            diff_drive_controller,
        ]
    )
