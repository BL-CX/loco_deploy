"""Launch robot simulation, controllers, and optional input devices."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, policy_file):
    robot_file = PathJoinSubstitution([
        FindPackageShare("legged_bringup"), "config", LaunchConfiguration("robot"), "robot.yaml",
    ])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("legged_bringup"), "launch", "diagnostics.launch.py",
            ])),
            condition=IfCondition(LaunchConfiguration("diagnostics")),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("mujoco_interface"), "launch", "simulation.launch.py",
            ])),
            launch_arguments={
                "xacro_file": LaunchConfiguration("xacro_file"),
                "ros2_control_file": LaunchConfiguration("ros2_control_file"),
                "headless": LaunchConfiguration("headless"),
            }.items(),
        ),
        Node(
            package="controller_manager", executable="spawner",
            arguments=[
                *LaunchConfiguration("active_controllers").perform(context).split(),
                "--param-file", LaunchConfiguration("ros2_control_file"),
                "--param-file", robot_file,
                "--param-file", str(policy_file.evaluate(context)),
            ],
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("joystick_input"), "launch", "joystick.launch.py",
            ])),
            condition=IfCondition(LaunchConfiguration("joystick")),
        ),
        Node(
            package="keyboard_input", executable="keyboard_input",
            condition=IfCondition(LaunchConfiguration("keyboard")), output="screen",
        ),
    ]


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    description = FindPackageShare([robot, "_description"])
    policy_file = ParameterFile(PathJoinSubstitution([
        FindPackageShare("legged_bringup"), "config", robot, "policy.yaml",
    ]), allow_substs=True)
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="go2"),
        DeclareLaunchArgument("ros2_control_file", default_value=PathJoinSubstitution([
            description, "config", "ros2_control.yaml",
        ]), description="Controller manager and broadcaster parameter file."),
        DeclareLaunchArgument("xacro_file", default_value=PathJoinSubstitution([
            description, "xacro", "mujoco.xacro",
        ]), description="Robot Xacro defining the MuJoCo model and hardware interfaces."),
        DeclareLaunchArgument("diagnostics", default_value="true", choices=["true", "false"],
                              description="Show a live diagnostics table below launch logs in interactive terminals."),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("joystick", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("keyboard", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("active_controllers", default_value=(
            "joint_state_broadcaster imu_sensor_broadcaster legged_controller")),
        OpaqueFunction(function=launch_setup, args=[policy_file]),
    ])
