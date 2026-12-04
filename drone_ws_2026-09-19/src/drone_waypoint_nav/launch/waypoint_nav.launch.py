from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value='[[8,0,3],[8,8,4],[0,8,3],[0,0,3]]'),
        DeclareLaunchArgument('drone_ns',  default_value='/simple_drone'),
        Node(package='drone_waypoint_nav', executable='waypoint_nav', name='waypoint_nav',
             output='screen', parameters=[{
                 'waypoints': LaunchConfiguration('waypoints'),
                 'drone_ns':  LaunchConfiguration('drone_ns'),
                 'use_sim_time': True}]),
    ])
