#!/bin/bash
# Gazebo 3D view + both drones' video, for a running start_swarm.sh session.
for i in 1 2 3; do conda deactivate 2>/dev/null; done
unset PYTHONNOUSERSITE
source /opt/ros/humble/setup.bash; source ~/nidar_ws/install/setup.bash
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
echo -n "waiting for the run's Gazebo server "
until pgrep -f "gz sim -v1 -s" > /dev/null; do echo -n "."; sleep 1; done; echo " OK"
pkill -9 -f "python3 .*mjpeg_server" 2>/dev/null
for i in $(seq 10); do ss -ltn | grep -qE ":808[12] " || break; sleep 0.5; done
python3 ~/rescueswarm_sim/scripts/mjpeg_server.py /uav1/camera/image_raw 8081 > /tmp/mjpeg_uav1.log 2>&1 & V1=$!
python3 ~/rescueswarm_sim/scripts/mjpeg_server.py /uav2/camera/image_raw 8082 > /tmp/mjpeg_uav2.log 2>&1 & V2=$!
echo "video: uav1 http://localhost:8081/stream   uav2 http://localhost:8082/stream"
echo "Mission Planner: UDP 14551; pick the drone in the vehicle selector; HUD right-click > Video > Set MJPEG source"
gz sim -g
kill $V1 $V2 2>/dev/null
