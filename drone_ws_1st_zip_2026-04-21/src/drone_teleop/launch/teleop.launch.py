from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    teleop_node = Node(
        package='drone_teleop',
        executable='teleop_node',
        name='drone_teleop_node',
        output='screen',
        # prefix='xterm -e' would open a separate window
        # We run in same terminal so keys are captured directly
        emulate_tty=True,
    )

    return LaunchDescription([
        teleop_node,
    ])
