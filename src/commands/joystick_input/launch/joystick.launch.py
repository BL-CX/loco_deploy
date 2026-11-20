from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='game_controller_node',
            name='game_controller_node',
            output='screen',
            parameters=[{
                'deadzone': 0.1,
                'autorepeat_rate': 0.0
            }]
        ),
        Node(
            package='joystick_input',
            executable='joystick_input',
            name='joystick_input_node'
        )
    ])
