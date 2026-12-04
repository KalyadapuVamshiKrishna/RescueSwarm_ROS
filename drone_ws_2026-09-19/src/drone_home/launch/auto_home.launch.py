from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rth_altitude', default_value='4.0'),
        DeclareLaunchArgument('drone_ns',     default_value='/simple_drone'),
        Node(package='drone_home', executable='auto_home', name='auto_home',
             output='screen', parameters=[{
                 'rth_altitude': LaunchConfiguration('rth_altitude'),
                 'drone_ns':     LaunchConfiguration('drone_ns'),
                 'use_sim_time': True}]),
    ])
