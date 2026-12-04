#!/usr/bin/env bash
# =============================================================================
#  build_and_run.sh
#  One-shot script to build all packages and launch the full city simulation.
#
#  Usage:
#    chmod +x build_and_run.sh
#    ./build_and_run.sh          # build + launch full sim
#    ./build_and_run.sh build    # build only
#    ./build_and_run.sh launch   # launch only (already built)
# =============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"   # one level up from src/

ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

echo "============================================"
echo "  Drone City Simulation — Build & Run"
echo "  Workspace : $WS_DIR"
echo "  ROS distro: $ROS_DISTRO"
echo "============================================"

# ── Source ROS ──────────────────────────────────────────────────────────────
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "[ERROR] ROS setup not found at $ROS_SETUP"
    echo "        Set ROS_DISTRO env var to your ROS 2 distro name."
    exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"

MODE="${1:-all}"

# ── Build ────────────────────────────────────────────────────────────────────
if [[ "$MODE" == "all" || "$MODE" == "build" ]]; then
    echo ""
    echo "▶ Building workspace …"
    cd "$WS_DIR"

    colcon build \
        --symlink-install \
        --packages-select \
            sjtu_drone_description \
            sjtu_drone_bringup \
            drone_control \
            drone_waypoint_nav \
            drone_home \
            drone_city_world \
        --cmake-args -DCMAKE_BUILD_TYPE=Release

    echo "✔ Build complete."
fi

# ── Launch ───────────────────────────────────────────────────────────────────
if [[ "$MODE" == "all" || "$MODE" == "launch" ]]; then
    echo ""
    echo "▶ Sourcing install/setup.bash …"
    # shellcheck disable=SC1091
    source "$WS_DIR/install/setup.bash"

    echo "▶ Launching city simulation …"
    echo "   • Gazebo with city_drone.world"
    echo "   • sjtu_drone spawned at origin"
    echo "   • WaypointNav node  (call /drone/waypoint/start to fly)"
    echo "   • AutoHome node     (call /drone/home/rth to return home)"
    echo ""
    echo "  Press Ctrl-C to stop."
    echo ""

    ros2 launch drone_city_world city_simulation.launch.py "$@"
fi
