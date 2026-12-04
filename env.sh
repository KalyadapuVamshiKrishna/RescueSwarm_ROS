# Source this in every terminal before working on the sim:
#     source ~/rescueswarm_sim/env.sh
# It sets up ROS 2 Humble, our colcon workspace, the project venv and the
# variables our scripts expect. It changes only this terminal.

RS_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RS_PROJECT_ROOT

# conda's Python 3.13 must not shadow the system Python 3.10 that Humble uses.
if [ -n "${CONDA_PREFIX:-}" ] && command -v conda >/dev/null; then conda deactivate 2>/dev/null || true; fi

source /opt/ros/humble/setup.bash
# ros_gz bridge built for Gazebo Harmonic (Phase 4); it overrides the apt
# ros-humble-ros-gz packages, which are built for Gazebo Fortress.
[ -f "$RS_PROJECT_ROOT/third_party/ros_gz_ws/install/setup.bash" ] && source "$RS_PROJECT_ROOT/third_party/ros_gz_ws/install/setup.bash"
[ -f "$RS_PROJECT_ROOT/ros2_ws/install/setup.bash" ] && source "$RS_PROJECT_ROOT/ros2_ws/install/setup.bash"
[ -f "$RS_PROJECT_ROOT/.venv/bin/activate" ] && source "$RS_PROJECT_ROOT/.venv/bin/activate"

# Ignore ~/.local (pip --user installs on this shared account): a venv made
# with --system-site-packages reads it too, and its newer protobuf breaks
# Gazebo's Python bindings (Phase 4). Project Python = .venv + apt packages.
export PYTHONNOUSERSITE=1

# Ultralytics (YOLO mode) keeps its settings file here, not in ~/.config.
export YOLO_CONFIG_DIR="$RS_PROJECT_ROOT/.venv/ultralytics_config"
mkdir -p "$YOLO_CONFIG_DIR"

export GZ_VERSION=harmonic
# Gazebo finds our generated models (drone, people) and the ArduPilot plugin.
export GZ_SIM_RESOURCE_PATH="$RS_PROJECT_ROOT/generated/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(python3 -c "import os,yaml;print(os.path.expanduser(yaml.safe_load(open('$RS_PROJECT_ROOT/config/sim.yaml'))['ardupilot_gazebo']['plugin_dir']))")${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
echo "RescueSwarm env: ROS_DISTRO=$ROS_DISTRO, venv=$(basename "${VIRTUAL_ENV:-none}"), root=$RS_PROJECT_ROOT"
