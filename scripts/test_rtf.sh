#!/bin/bash
W=~/ardupilot_gazebo/worlds/iris_runway.sdf
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json

echo "===== physics settings in world ====="
grep -nA6 '<physics' "$W"
echo "===== SITL running? ====="
pgrep -a arducopter || echo "no SITL running"

pkill -9 -f "gz sim"; sleep 2
echo "===== headless server only ====="
gz sim -v1 -s -r --headless-rendering "$W" > /tmp/gz_headless.log 2>&1 &
sleep 20
timeout 5 gz topic -e -t /stats -n 1 | grep real_time_factor
echo "===== busiest server threads ====="
top -b -n 1 -H -p $(pgrep -f "gz sim server" | head -1) | sed -n '7,14p'
pkill -9 -f "gz sim"
