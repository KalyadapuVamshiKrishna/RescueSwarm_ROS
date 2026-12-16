"""The GCS with its web page (Phase 6).

    ros2 launch rs_bringup gcs.launch.py                 # then open the printed address, load the KML, press START
    ros2 launch rs_bringup gcs.launch.py out_dir:=<run>  # also writes gcs_summary.json there
    ros2 launch rs_bringup gcs.launch.py use_sim_time:=false   # with real aircraft

The port and the video settings come from config/sim.yaml `gcs_web`. The page listens on
127.0.0.1 only (it can start, abort and recall the drones and has no login).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rs_bringup import project


def setup(context):
    web = project.load("sim")["gcs_web"]
    params = {"web_port": int(web["port"]),
              "use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    out = LaunchConfiguration("out_dir").perform(context)
    if out:
        params["out_dir"] = out
    area = LaunchConfiguration("area_file").perform(context)
    if area:
        params["area_file"] = area
    return [Node(package="rs_gcs", executable="gcs", name="gcs", output="screen", parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("out_dir", default_value="", description="folder for gcs_summary.json"),
        DeclareLaunchArgument("area_file", default_value="", description="optional KML to preload; normally loaded on the page"),
        OpaqueFunction(function=setup),
    ])
