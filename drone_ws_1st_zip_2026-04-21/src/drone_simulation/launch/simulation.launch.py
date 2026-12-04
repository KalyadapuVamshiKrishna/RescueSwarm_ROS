import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg_sim = get_package_share_directory('drone_simulation')

    world_file  = os.path.join(pkg_sim, 'worlds', 'drone_world.sdf')
    model_file  = os.path.join(pkg_sim, 'models', 'drone.sdf')
    bridge_cfg  = os.path.join(pkg_sim, 'config',  'bridge.yaml')

    # 1. Launch Gazebo Fortress with our world
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', world_file, '-r'],
        output='screen'
    )

    # 2. Spawn the drone model into the running Gazebo world
    #    Wait 3 seconds for Gazebo to finish loading first
    spawn_drone = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ign', 'service',
                    '-s', '/world/drone_world/create',
                    '--reqtype', 'ignition.msgs.EntityFactory',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '5000',
                    '--req',
                    f'sdf_filename: "{model_file}", name: "drone", pose: {{position: {{x: 0, y: 0, z: 0.15}}}}'
                ],
                output='screen'
            )
        ]
    )

    # 3. ROS2-Gazebo bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg}]
    )

    return LaunchDescription([
        gazebo,
        spawn_drone,
        bridge,
    ])
