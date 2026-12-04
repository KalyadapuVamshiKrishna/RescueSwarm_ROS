"""One drone: ArduPilot SITL (built-in physics, no Gazebo) + MAVROS.

    ros2 launch rs_bringup sitl_mavros.launch.py drone:=drone1 out_dir:=/path/for/logs

Everything per-drone (SITL instance, SYSID, MAVLink port, namespace) comes from
config/sim.yaml. SITL writes its eeprom, flight logs (logs/*.BIN) and console output (sitl.log)
into out_dir.

SITL is started as the arducopter binary itself, with the settings
sim_vehicle.py uses for "-v ArduCopter" (model "+", copter.parm, default home
CMAC). Not through sim_vehicle.py: on a PC with a display it opens SITL in an
xterm, which breaks headless runs and escapes launch shutdown.
"""
import time
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

from rs_bringup import project


def setup(context):
    name = LaunchConfiguration("drone").perform(context)
    out = LaunchConfiguration("out_dir").perform(context)
    d = project.drone(name)
    out = Path(out) if out else project.root() / "results" / f"sitl_{name}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)

    # sim_vehicle.py puts instance N on tcp 5760 + 10*N; check config agrees.
    expected = 5760 + 10 * d["sitl_instance"]
    if d["mavlink_tcp_port"] != expected:
        raise RuntimeError(f"{name}: config port {d['mavlink_tcp_port']} != SITL port {expected} for -I{d['sitl_instance']}")

    ap = project.ardupilot_dir()
    sitl_cmd = " ".join([
        "exec", str(ap / "build/sitl/bin/arducopter"),
        "--model", "+", "--speedup", "1", "--slave", "0",
        "--defaults", str(ap / "Tools/autotest/default_params/copter.parm"),
        "--sysid", str(d["sysid"]), "--sim-address=127.0.0.1", "-I", str(d["sitl_instance"]),
        "> sitl.log 2>&1",
    ])
    sitl = ExecuteProcess(
        cmd=["bash", "-c", sitl_cmd],  # bash only for the redirect; exec hands the PID to arducopter
        cwd=str(out), output="screen", name=f"sitl_{name}",
        additional_env={"RS_PROJECT_ROOT": str(project.root())},
        sigterm_timeout="5", sigkill_timeout="5",
    )
    # MAVROS's node.launch with ArduPilot's config but OUR plugin list
    # (config/mavros_plugins.yaml): the default list makes MAVROS drop the link.
    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource([FindPackageShare("mavros"), "/launch/node.launch"]),
        launch_arguments={
            "gcs_url": "''",
            "tgt_component": "1",
            "pluginlists_yaml": str(project.root() / "config" / "mavros_plugins.yaml"),
            "config_yaml": [FindPackageShare("mavros"), "/launch/apm_config.yaml"],
            "fcu_url": f"tcp://127.0.0.1:{d['mavlink_tcp_port']}",
            "tgt_system": str(d["sysid"]),
            # MAVROS 2: "namespace" is the whole topic prefix, so add "/mavros" ourselves
            # to get /drone1/mavros/state (SIM_SPEC Section 4 topic names).
            "namespace": d["ros_namespace"].strip("/") + "/mavros",
        }.items(),
    )
    # SITL needs about a second to open its TCP port; MAVROS only retries every
    # 30 s, so give SITL a short head start (3 s, proposed).
    return [sitl, TimerAction(period=3.0, actions=[mavros])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drone", default_value="drone1", description="instance name in config/sim.yaml"),
        DeclareLaunchArgument("out_dir", default_value="", description="folder for SITL eeprom and logs"),
        OpaqueFunction(function=setup),
    ])
