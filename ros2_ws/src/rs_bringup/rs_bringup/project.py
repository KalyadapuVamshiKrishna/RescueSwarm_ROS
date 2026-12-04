"""Find the project folder and read its config/*.yaml (the single source of truth).

Launch files call these helpers so no port, namespace or path is hard-coded.
The project root comes from RS_PROJECT_ROOT, which env.sh exports.
"""
import os
from pathlib import Path

import yaml


def root() -> Path:
    r = os.environ.get("RS_PROJECT_ROOT")
    if not r:
        raise RuntimeError("RS_PROJECT_ROOT is not set: run `source ~/rescueswarm_sim/env.sh` first")
    return Path(r)


def load(name: str) -> dict:
    """Load config/<name>.yaml, e.g. load('sim') or load('tests/phase1')."""
    with open(root() / "config" / f"{name}.yaml") as f:
        return yaml.safe_load(f)


def drone(name: str) -> dict:
    sim = load("sim")
    if name not in sim["drones"]:
        raise KeyError(f"{name} not in config/sim.yaml (have: {', '.join(sim['drones'])})")
    return sim["drones"][name]


def ardupilot_dir() -> Path:
    return root() / load("sim")["ardupilot"]["dir"]


def bridge_config(names) -> list:
    """ros_gz_bridge entries (Gazebo -> ROS) for the sim clock and each drone's
    camera; plus each drone's ground-truth odometry, which only sim tools
    (oracle, judge) may subscribe to. Topic names follow SIM_SPEC Section 4."""
    sim = load("sim")
    cfg = [{"ros_topic_name": "/clock", "gz_topic_name": "/clock", "ros_type_name": "rosgraph_msgs/msg/Clock",
            "gz_type_name": "gz.msgs.Clock", "direction": "GZ_TO_ROS"}]
    for n in names:
        ns = sim["drones"][n]["ros_namespace"].rstrip("/")
        for topic, ros_t, gz_t in ((f"{ns}/camera/image_raw", "sensor_msgs/msg/Image", "gz.msgs.Image"),
                                   (f"{ns}/camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo"),
                                   (f"/sim{ns}/odometry", "nav_msgs/msg/Odometry", "gz.msgs.Odometry")):
            cfg.append({"ros_topic_name": topic, "gz_topic_name": topic, "ros_type_name": ros_t,
                        "gz_type_name": gz_t, "direction": "GZ_TO_ROS"})
    return cfg
