import os
from launch import LaunchDescription
from launch_ros.actions import Node
H = os.path.expanduser('~')

def generate_launch_description():
    nodes = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='swarm_bridge', output='screen',
                  parameters=[{'config_file': f'{H}/rescueswarm_sim/config/swarm_bridge.yaml'}])]
    for i, port in ((1, 5762), (2, 5772)):
        u = f'uav{i}'
        nodes.append(Node(package='mavros', executable='mavros_node', name='mavros', namespace=u, output='screen',
                          parameters=[{'fcu_url': f'tcp://127.0.0.1:{port}', 'gcs_url': '',
                                       'target_system_id': i, 'target_component_id': 1}]))
        remap = [(t, f'/{u}{t}') for t in ('/camera/image_raw', '/mavros/local_position/pose',
                 '/mavros/global_position/global', '/ai/detection', '/ai/confidence',
                 '/ai/target_coordinates', '/ai/warnings', '/ai/targets')]
        nodes.append(Node(package='ai_node', executable='ai_node', name='ai_node', namespace=u, output='screen',
                          remappings=remap, parameters=[{'csv': f'{H}/rescueswarm_sim/detections_{u}.csv'}]))
    return LaunchDescription(nodes)
