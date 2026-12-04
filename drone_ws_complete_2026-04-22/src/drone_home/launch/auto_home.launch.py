#!/usr/bin/env python3
"""
Launch the autonomous home / RTH node.

Usage:
  ros2 launch drone_home auto_home.launch.py rth_altitude:=4.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rth_altitude',   default_value='3.0',
                              description='Safe RTH climb altitude (m)'),
        DeclareLaunchArgument('cruise_speed',   default_value='1.0',
                              description='Horizontal return speed (m/s)'),
        DeclareLaunchArgument('land_speed',     default_value='0.25',
                              description='Descent speed during landing (m/s)'),
        DeclareLaunchArgument('xy_tolerance',   default_value='0.35',
                              description='XY acceptance radius above home (m)'),
        DeclareLaunchArgument('drone_ns',       default_value='/simple_drone',
                              description='ROS namespace of the drone'),

        Node(
            package='drone_home',
            executable='auto_home',
            name='auto_home',
            output='screen',
            parameters=[{
                'rth_altitude':  LaunchConfiguration('rth_altitude'),
                'cruise_speed':  LaunchConfiguration('cruise_speed'),
                'land_speed':    LaunchConfiguration('land_speed'),
                'xy_tolerance':  LaunchConfiguration('xy_tolerance'),
                'drone_ns':      LaunchConfiguration('drone_ns'),
                'use_sim_time':  True,
            }],
        ),
    ])
