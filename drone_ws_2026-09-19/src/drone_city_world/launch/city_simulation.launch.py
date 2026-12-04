#!/usr/bin/env python3
import os, yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_gazebo_ros   = get_package_share_directory('gazebo_ros')
    pkg_sjtu_desc    = get_package_share_directory('sjtu_drone_description')
    pkg_sjtu_bringup = get_package_share_directory('sjtu_drone_bringup')
    pkg_city_world   = get_package_share_directory('drone_city_world')

    xacro_file = os.path.join(pkg_sjtu_desc, 'urdf', 'sjtu_drone.urdf.xacro')
    yaml_file  = os.path.join(pkg_sjtu_bringup, 'config', 'drone.yaml')
    robot_desc = xacro.process_file(xacro_file, mappings={'params_path': yaml_file}).toxml()
    with open(yaml_file, 'r') as f:
        model_ns = yaml.safe_load(f).get('namespace', '/simple_drone')
    print(f'[city_simulation] drone namespace: {model_ns}')

    city_world   = os.path.join(pkg_city_world, 'worlds', 'city_drone.world')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    def launch_gzclient(context, *args, **kwargs):
        if context.launch_configurations.get('use_gui') == 'true':
            return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
                launch_arguments={'verbose': 'false'}.items())]
        return []

    return LaunchDescription([
        DeclareLaunchArgument('use_gui',      default_value='true', choices=['true','false']),
        DeclareLaunchArgument('waypoints',    default_value='[[8,0,3],[8,8,4],[0,8,3],[0,0,3]]'),
        DeclareLaunchArgument('rth_altitude', default_value='4.0'),
        DeclareLaunchArgument('world',        default_value=city_world),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'), 'verbose': 'false'}.items()),

        OpaqueFunction(function=launch_gzclient),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', namespace=model_ns, output='screen',
             parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_desc,
                          'frame_prefix': model_ns + '/'}], arguments=[robot_desc]),

        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', namespace=model_ns, output='screen'),

        Node(package='sjtu_drone_bringup', executable='spawn_drone',
             arguments=[robot_desc, model_ns], output='screen'),

        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0','0','0','0','0','0','world', f'{model_ns}/odom'], output='screen'),

        Node(package='drone_waypoint_nav', executable='waypoint_nav', name='waypoint_nav',
             output='screen', parameters=[{
                 'waypoints': LaunchConfiguration('waypoints'),
                 'drone_ns': model_ns, 'use_sim_time': use_sim_time,
                 'takeoff_alt': 2.0, 'cruise_speed': 1.2, 'wp_radius': 0.4}]),

        Node(package='drone_home', executable='auto_home', name='auto_home',
             output='screen', parameters=[{
                 'rth_altitude': LaunchConfiguration('rth_altitude'),
                 'drone_ns': model_ns, 'use_sim_time': use_sim_time,
                 'cruise_speed': 1.0, 'land_speed': 0.25}]),
    ])
