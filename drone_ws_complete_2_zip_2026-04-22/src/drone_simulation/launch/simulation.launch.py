import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():

    sim_pkg  = get_package_share_directory('drone_simulation')
    desc_pkg = get_package_share_directory('drone_description')

    world_file = os.path.join(sim_pkg,  'worlds', 'drone_world.sdf')
    xacro_file = os.path.join(desc_pkg, 'urdf',   'drone.urdf.xacro')
    bridge_cfg = os.path.join(sim_pkg,  'config', 'ros_gz_bridge.yaml')

    robot_description = Command(['xacro ', xacro_file])

    # 1. Start Gazebo
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    # 2. Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
    )

    # 3. Spawn drone (after 4s for Gazebo to start)
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_drone',
        output='screen',
        arguments=[
            '-name',  'iris',
            '-topic', '/robot_description',
            '-x', '0',
            '-y', '0',
            '-z', '0.3',
        ]
    )

    # 4. ROS-Gazebo bridge (after 3s)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg}]
    )

    # 5. Joint State Publisher (spins rotors in RViz/TF)
    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gazebo,
        rsp,
        jsp,
        TimerAction(period=3.0, actions=[bridge]),
        TimerAction(period=4.0, actions=[spawn]),
    ])
