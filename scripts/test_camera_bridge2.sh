#!/bin/bash
conda deactivate 2>/dev/null
source ~/nidar_ws/install/setup.bash
echo "RMW: ${RMW_IMPLEMENTATION:-default (fastrtps)} | /dev/shm: $(df -h /dev/shm | tail -1 | awk '{print $2}')"

echo "===== GZ side: is Gazebo publishing right now? ====="
timeout 5 gz topic -e -t /rescueswarm/camera/image -n 1 | grep -A2 stamp | head -3 || echo "NO GZ CAMERA FRAME"
timeout 5 gz topic -e -t /rescueswarm/lidar/scan -n 1 | grep -A2 stamp | head -3 || echo "NO GZ LIDAR SCAN"

ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:=$HOME/nidar_ws/src/nidar_bringup/config/sensor_bridge.yaml > /tmp/bridge3.log 2>&1 &
P=$!; sleep 4

echo "===== ROS side: small message (lidar) ====="
timeout 6 ros2 topic hz /lidar/scan | tail -3
echo "===== ROS side: large message (camera), reliable echo ====="
timeout 6 ros2 topic echo --once /camera/image_raw --field header || echo "NO ROS CAMERA FRAME"
echo "===== camera bandwidth ====="
timeout 6 ros2 topic bw /camera/image_raw | tail -2
kill $P
