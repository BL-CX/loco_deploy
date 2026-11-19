"""Start MuJoCo and its controller manager; controllers are spawned by bringup."""
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    xacro_file = LaunchConfiguration("xacro_file").perform(context)
    ros2_control_file = LaunchConfiguration("ros2_control_file").perform(context)
    headless = LaunchConfiguration("headless").perform(context)

    # Expand directly so paths containing spaces do not need shell quoting.
    robot_description = xacro.process_file(xacro_file, mappings={"headless": headless}).toxml()
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": ParameterValue(robot_description, value_type=str),
                "use_sim_time": True,
            }],
            output="screen",
        ),
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            parameters=[ros2_control_file, {"use_sim_time": True}],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
            on_exit=Shutdown(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("xacro_file", description="Robot Xacro defining MuJoCo hardware and scene."),
        DeclareLaunchArgument("ros2_control_file", description="ROS parameters for the controller manager."),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=launch_setup),
    ])
