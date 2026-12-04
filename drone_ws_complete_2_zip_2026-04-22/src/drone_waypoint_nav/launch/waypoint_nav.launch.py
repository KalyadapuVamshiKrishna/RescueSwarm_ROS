#!/usr/bin/env python3
"""
Launch the waypoint navigation node.
Pass waypoints as a JSON string:
  ros2 launch drone_waypoint_nav waypoint_nav.launch.py \
      waypoints:='[[5,0,2],[5,5,3],[0,5,2],[0,0,2]]'
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('waypoints',
            default_value='[[5,0,2],[5,5,2],[0,5,2],[0,0,2]]',
            description='JSON list of [x,y,z] waypoints'),
        DeclareLaunchArgument('wp_radius',
            default_value='0.4',
            description='Acceptance radius per waypoint (m)'),
        DeclareLaunchArgument('cruise_speed',
            default_value='1.2',
            description='Max XY cruise speed (m/s)'),
        DeclareLaunchArgument('takeoff_alt',
            default_value='1.5',
            description='Takeoff altitude (m)'),
        DeclareLaunchArgument('loop_waypoints',
            default_value='false',
            description='Loop mission after last waypoint'),
        DeclareLaunchArgument('drone_ns',
            default_value='/simple_drone',
            description='ROS namespace of the drone'),

        Node(
            package='drone_waypoint_nav',
            executable='waypoint_nav',
            name='waypoint_nav',
            output='screen',
            parameters=[{
                'waypoints':      LaunchConfiguration('waypoints'),
                'wp_radius':      LaunchConfiguration('wp_radius'),
                'cruise_speed':   LaunchConfiguration('cruise_speed'),
                'takeoff_alt':    LaunchConfiguration('takeoff_alt'),
                'loop_waypoints': LaunchConfiguration('loop_waypoints'),
                'drone_ns':       LaunchConfiguration('drone_ns'),
                'use_sim_time':   True,
            }],
        ),
    ])
