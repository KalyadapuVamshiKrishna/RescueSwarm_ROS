import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    bringup_share_dir = get_package_share_directory('nidar_bringup')

    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        parameters=[{
            'fcu_url': 'tcp://127.0.0.1:5772',
            'gcs_url': '',
            'target_system_id': 2,
            'target_component_id': 1,
        }]
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p',
                   'config_file:=' + os.path.join(bringup_share_dir, 'config', 'sensor_bridge.yaml')],
        output='screen'
    )

    nodes = [
        'navigation_node',
        'camera_node',
        'lidar_node',
        'mission_manager',
        'ai_node',
        'communication_node',
        'system_monitor'
    ]

    ros_nodes = [
        Node(package=pkg, executable=pkg, name=pkg, output='screen')
        for pkg in nodes
    ]

    return LaunchDescription([mavros_node, gz_bridge] + ros_nodes)
