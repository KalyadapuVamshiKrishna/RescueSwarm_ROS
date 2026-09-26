#!/bin/bash
conda deactivate 2>/dev/null
source ~/nidar_ws/install/setup.bash

echo "===== ROUTE 1: bridge, no remap ====="
ros2 run ros_gz_bridge parameter_bridge \
  /rescueswarm/camera/image@sensor_msgs/msg/Image[gz.msgs.Image > /tmp/bridge1.log 2>&1 &
P=$!; sleep 3
ros2 topic list | grep -i camera
timeout 8 ros2 topic hz /rescueswarm/camera/image
kill $P; sleep 1

echo "===== ROUTE 2: production sensor_bridge.yaml ====="
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:=$HOME/nidar_ws/src/nidar_bringup/config/sensor_bridge.yaml > /tmp/bridge2.log 2>&1 &
P=$!; sleep 3
ros2 topic list | grep -i camera
timeout 8 ros2 topic hz /camera/image_raw
kill $P

echo "===== bridge logs ====="
grep -h "Creating" /tmp/bridge1.log /tmp/bridge2.log
