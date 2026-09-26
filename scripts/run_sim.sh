#!/bin/bash
# RescueSwarm single-drone sim: headless Gazebo on NVIDIA + SITL drone 2 + MAVProxy
# Watch visually any time with:  gz sim -g   (lowers RTF while open)
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json

pkill -9 -f "gz sim"; pkill -9 -f arducopter; pkill -9 -f mavproxy; sleep 2

gz sim -v1 -s -r --headless-rendering ~/ardupilot_gazebo/worlds/iris_runway.sdf > /tmp/gz.log 2>&1 &
sleep 8
cd ~/ardupilot/build/sitl/bin
./arducopter --model JSON --speedup 1 -I1 --sysid 2 \
  --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm > /tmp/sitl.log 2>&1 &
sleep 5
mavproxy.py --streamrate 20 --master=tcp:127.0.0.1:5770 --out=127.0.0.1:14552 --out=127.0.0.1:14551
