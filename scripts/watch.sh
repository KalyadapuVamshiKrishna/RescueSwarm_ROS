#!/bin/bash
# Attach the Gazebo 3D view + MJPEG video stream to a running start_run.sh session.
# Closing the Gazebo window also stops the video server.
for i in 1 2 3; do conda deactivate 2>/dev/null; done
unset PYTHONNOUSERSITE
source /opt/ros/humble/setup.bash; source ~/nidar_ws/install/setup.bash
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json

echo -n "waiting for the run's Gazebo server "
until pgrep -f "gz sim -v1 -s" > /dev/null; do echo -n "."; sleep 1; done; echo " OK"

pkill -9 -f "python3 .*mjpeg_server" 2>/dev/null
for i in $(seq 10); do ss -ltn | grep -q ":8081 " || break; sleep 0.5; done
python3 ~/rescueswarm_sim/scripts/mjpeg_server.py > /tmp/mjpeg.log 2>&1 &
VID=$!
echo "video:   http://localhost:8081/stream"
echo "Mission Planner: connect UDP 14551, then HUD right-click > Video > Set MJPEG source"
gz sim -g
kill $VID 2>/dev/null
