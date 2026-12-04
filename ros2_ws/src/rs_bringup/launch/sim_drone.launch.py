"""ROS side of one simulated drone (Phase 4): bridge + MAVROS + detector.

Start Gazebo and SITL first (tools/sim_gazebo.py --scenario ... does both),
then:
    ros2 launch rs_bringup sim_drone.launch.py drone:=drone1 \\
        truth_file:=<run>/truth.json scenario_file:=config/scenarios/base_rect.yaml

Everything here uses the simulation clock (/clock from Gazebo), so image
times, MAVROS times and detection times are on the same clock.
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
    name = LaunchConfiguration("drone").perform(context)
    out = LaunchConfiguration("out_dir").perform(context)
    d = project.drone(name)
    out = Path(out) if out else Path(tempfile.mkdtemp(prefix=f"rs_{name}_"))
    out.mkdir(parents=True, exist_ok=True)
    bridge_yaml = out / f"bridge_{name}.yaml"
    bridge_yaml.write_text(yaml.safe_dump(project.bridge_config([name]), sort_keys=False))

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name=f"bridge_{name}",
                  parameters=[{"config_file": str(bridge_yaml)}], output="log")
    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource([FindPackageShare("mavros"), "/launch/node.launch"]),
        launch_arguments={
            "gcs_url": "''",
            "tgt_component": "1",
            "pluginlists_yaml": str(project.root() / "config" / "mavros_plugins.yaml"),
            "config_yaml": [FindPackageShare("mavros"), "/launch/apm_config.yaml"],
            "fcu_url": f"tcp://127.0.0.1:{d['mavlink_tcp_port']}",
            "tgt_system": str(d["sysid"]),
            "namespace": d["ros_namespace"].strip("/") + "/mavros",
        }.items(),
    )
    detector = Node(package="rs_detector", executable="detector", name=f"detector_{name}", output="log",
                    parameters=[{"drone": name,
                                 "mode": LaunchConfiguration("mode").perform(context),
                                 "truth_file": LaunchConfiguration("truth_file").perform(context),
                                 "scenario_file": LaunchConfiguration("scenario_file").perform(context)}])
    return [GroupAction([SetParameter("use_sim_time", True), bridge, mavros, detector])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drone", default_value="drone1"),
        DeclareLaunchArgument("mode", default_value="", description="oracle | yolo; empty = mission.yaml/scenario"),
        DeclareLaunchArgument("truth_file", default_value="", description="the run's truth.json (oracle mode)"),
        DeclareLaunchArgument("scenario_file", default_value="", description="scenario YAML (detector overrides)"),
        DeclareLaunchArgument("out_dir", default_value="", description="where the bridge config is written"),
        OpaqueFunction(function=setup),
    ])
