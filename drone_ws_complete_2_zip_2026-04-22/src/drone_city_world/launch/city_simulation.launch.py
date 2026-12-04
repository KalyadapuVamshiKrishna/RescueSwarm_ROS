#!/usr/bin/env python3
"""
Full drone simulation launch:
  - Gazebo with city_drone.world (buildings, roads, park)
  - sjtu_drone spawned at origin (launch pad)
  - WaypointNav node   → /drone/waypoint/start  to begin mission
  - AutoHome   node    → /drone/home/rth         to return home

Usage examples:
  # default 4-corner waypoint mission
  ros2 launch drone_city_world city_simulation.launch.py

  # custom waypoints
  ros2 launch drone_city_world city_simulation.launch.py \
      waypoints:='[[10,0,4],[10,10,5],[0,10,4]]'

  # headless (no GUI)
  ros2 launch drone_city_world city_simulation.launch.py use_gui:=false
"""

import os
import yaml

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── package paths ───────────────────────────────────────────────────────
    pkg_gazebo_ros        = get_package_share_directory('gazebo_ros')
    pkg_sjtu_desc         = get_package_share_directory('sjtu_drone_description')
    pkg_sjtu_bringup      = get_package_share_directory('sjtu_drone_bringup')
    pkg_city_world        = get_package_share_directory('drone_city_world')

    # ── drone URDF / YAML ───────────────────────────────────────────────────
    xacro_file  = os.path.join(pkg_sjtu_desc, 'urdf', 'sjtu_drone.urdf.xacro')
    yaml_file   = os.path.join(pkg_sjtu_bringup, 'config', 'drone.yaml')

    robot_desc_cfg = xacro.process_file(xacro_file, mappings={'params_path': yaml_file})
    robot_desc     = robot_desc_cfg.toxml()

    with open(yaml_file, 'r') as f:
        model_ns = yaml.safe_load(f).get('namespace', 'simple_drone')
    print(f'[city_simulation] drone namespace: {model_ns}')

    # ── world file ──────────────────────────────────────────────────────────
    city_world = os.path.join(pkg_city_world, 'worlds', 'city_drone.world')

    # ── launch args ─────────────────────────────────────────────────────────
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    arg_gui = DeclareLaunchArgument(
        'use_gui', default_value='true', choices=['true', 'false'],
        description='Launch Gazebo client GUI')

    arg_waypoints = DeclareLaunchArgument(
        'waypoints',
        default_value='[[8,0,3],[8,8,4],[0,8,3],[0,0,3]]',
        description='JSON waypoint list [[x,y,z], ...]')

    arg_rth_alt = DeclareLaunchArgument(
        'rth_altitude', default_value='5.0',
        description='Safe RTH climb altitude (m)')

    arg_world = DeclareLaunchArgument(
        'world', default_value=city_world,
        description='Full path to Gazebo .world file')

    # ── conditional gzclient ────────────────────────────────────────────────
    def launch_gzclient(context, *args, **kwargs):
        if context.launch_configurations.get('use_gui') == 'true':
            return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
                launch_arguments={'verbose': 'false'}.items()
            )]
        return []

    # ── nodes ───────────────────────────────────────────────────────────────
    return LaunchDescription([
        arg_gui,
        arg_waypoints,
        arg_rth_alt,
        arg_world,

        # 1. Gazebo server with city world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={
                'world':   LaunchConfiguration('world'),
                'verbose': 'false',
            }.items()
        ),

        # 2. Gazebo client (optional)
        OpaqueFunction(function=launch_gzclient),

        # 3. Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=model_ns,
            output='screen',
            parameters=[{
                'use_sim_time':   use_sim_time,
                'robot_description': robot_desc,
                'frame_prefix':   model_ns + '/',
            }],
            arguments=[robot_desc],
        ),

        # 4. Joint state publisher
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=model_ns,
            output='screen',
        ),

        # 5. Spawn drone at launch pad (origin)
        Node(
            package='sjtu_drone_bringup',
            executable='spawn_drone',
            arguments=[robot_desc, model_ns],
            output='screen',
        ),

        # 6. TF: world → odom
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', f'{model_ns}/odom'],
            output='screen',
        ),

        # 7. Waypoint navigation node
        Node(
            package='drone_waypoint_nav',
            executable='waypoint_nav',
            name='waypoint_nav',
            output='screen',
            parameters=[{
                'waypoints':      LaunchConfiguration('waypoints'),
                'wp_radius':      0.4,
                'cruise_speed':   1.2,
                'takeoff_alt':    2.0,
                'loop_waypoints': False,
                'drone_ns':       model_ns,
                'use_sim_time':   use_sim_time,
            }],
        ),

        # 8. Autonomous home / RTH node
        Node(
            package='drone_home',
            executable='auto_home',
            name='auto_home',
            output='screen',
            parameters=[{
                'rth_altitude':  LaunchConfiguration('rth_altitude'),
                'cruise_speed':  1.0,
                'land_speed':    0.25,
                'xy_tolerance':  0.35,
                'drone_ns':      model_ns,
                'use_sim_time':  use_sim_time,
            }],
        ),
    ])
