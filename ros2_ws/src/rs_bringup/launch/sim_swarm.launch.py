"""ROS side of TWO simulated drones: for each, bridge + MAVROS + detector, and the sim-only
kit manager; one shared delivery judge (Phase 6). The GCS and the drones' mission nodes are
started by the caller (tools/phase6_acceptance.py), not here.

Start Gazebo and SITL first (tools/sim_gazebo.py --drone drone1 --drone drone2 --scenario ...),
then:
    ros2 launch rs_bringup sim_swarm.launch.py truth_file:=<run>/truth.json \\
        scenario_file:=config/scenarios/base_rect.yaml out_dir:=<run>

One drone per MAVROS: its own namespace (/droneN/mavros), port and system id from
config/sim.yaml. There is no live dashboard yet for two drones (it shows one).
"""
import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare

from rs_bringup import project


def setup(context):
    names = [n for n in LaunchConfiguration("drones").perform(context).split(",") if n]
    out = LaunchConfiguration("out_dir").perform(context)
    out = Path(out) if out else Path(tempfile.mkdtemp(prefix="rs_swarm_"))
    out.mkdir(parents=True, exist_ok=True)
    truth_file = LaunchConfiguration("truth_file").perform(context)
    bridge_yaml = out / "bridge_swarm.yaml"
    bridge_yaml.write_text(yaml.safe_dump(project.bridge_config(names), sort_keys=False))
    nodes = [Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge_swarm",
                  parameters=[{"config_file": str(bridge_yaml)}], output="log")]
    for name in names:
        d = project.drone(name)
        nodes.append(IncludeLaunchDescription(
            AnyLaunchDescriptionSource([FindPackageShare("mavros"), "/launch/node.launch"]),
            launch_arguments={
                "gcs_url": "''",
                "tgt_component": "1",
                "pluginlists_yaml": str(project.root() / "config" / "mavros_plugins.yaml"),
                "config_yaml": [FindPackageShare("mavros"), "/launch/apm_config.yaml"],
                "fcu_url": f"tcp://127.0.0.1:{d['mavlink_tcp_port']}",
                "tgt_system": str(d["sysid"]),
                "namespace": d["ros_namespace"].strip("/") + "/mavros",
            }.items()))
        nodes.append(Node(package="rs_detector", executable="detector", name=f"detector_{name}", output="log",
                          parameters=[{"drone": name, "mode": LaunchConfiguration("mode").perform(context),
                                       "truth_file": truth_file,
                                       "scenario_file": LaunchConfiguration("scenario_file").perform(context)}]))
        if truth_file:
            # Sim-only tools (rs_sim_tools): they read Gazebo ground truth.
            nodes.append(Node(package="rs_sim_tools", executable="kit_manager", name=f"kit_manager_{name}",
                              output="log", parameters=[{"drone": name, "truth_file": truth_file, "out_dir": str(out)}]))
    if truth_file:
        nodes.append(Node(package="rs_sim_tools", executable="judge", name="judge", output="log",
                          parameters=[{"drones": names, "truth_file": truth_file, "out_dir": str(out)}]))
    return [GroupAction([SetParameter("use_sim_time", True), *nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drones", default_value="drone1,drone2", description="comma-separated names from config/sim.yaml"),
        DeclareLaunchArgument("mode", default_value="", description="oracle | yolo; empty = mission.yaml/scenario"),
        DeclareLaunchArgument("truth_file", default_value="", description="the run's truth.json (oracle mode)"),
        DeclareLaunchArgument("scenario_file", default_value="", description="scenario YAML (detector overrides)"),
        DeclareLaunchArgument("out_dir", default_value="", description="where the bridge config, kit events and judge.json are written"),
        OpaqueFunction(function=setup),
    ])
