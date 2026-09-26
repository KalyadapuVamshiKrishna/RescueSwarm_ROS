#!/bin/bash
# RescueSwarm: one command = one fully logged run.
# Usage: start_run.sh [mission_script|none] [streamrate]
#   start_run.sh                          -> rescue_mission_v1.py, streamrate 20
#   start_run.sh none                     -> bring the stack up and wait (Ctrl+C to stop)
# no "set -u": ROS setup scripts reference unset variables
MISSION=${1:-rescue_mission_v1.py}; SR=${2:-20}; PARM=${3:-baseline}; LAUNCH_PID=""
S=~/rescueswarm_sim
RUN=$S/runs/$(date +%Y%m%d_%H%M%S)_${MISSION%.py}_sr${SR}_${PARM%.parm}
mkdir -p "$RUN"; echo "== run folder: $RUN"
rm -f $S/detections.csv $S/deliveries.csv

for i in 1 2 3; do conda deactivate 2>/dev/null; done
unset PYTHONNOUSERSITE
source /opt/ros/humble/setup.bash; source ~/nidar_ws/install/setup.bash
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export PYTHONUNBUFFERED=1
MAVPROXY=$(command -v mavproxy.py || echo ~/.local/bin/mavproxy.py)
MAVPY=/usr/bin/python3; $MAVPY -c "import MAVProxy" 2>/dev/null || MAVPY=~/miniforge3/bin/python3

cleanup() {
  echo; echo "== stopping and archiving to $RUN"
  [ -n "$LAUNCH_PID" ] && kill -INT $LAUNCH_PID 2>/dev/null && sleep 3   # ai_node writes its final CSV
  if [ -z "$LAUNCH_PID" ]; then echo "== aborted before launch - nothing scored"; SCORE=0; else SCORE=1; fi
  [ $SCORE = 1 ] && cp $S/detections.csv $S/deliveries.csv "$RUN/" 2>/dev/null
  python3 $S/scripts/ground_truth.py $([ "$PARM" != baseline ] && echo --spawn-origin) > /dev/null 2>&1 && cp $S/ground_truth.csv "$RUN/"
  [ $SCORE = 1 ] && { python3 $S/scripts/compare.py
    [ -f $S/deliveries.csv ] && { echo; python3 $S/scripts/compare_drops.py; }
  } > "$RUN/score.txt" 2>&1
  git -C $S rev-parse --short HEAD > "$RUN/git_commit.txt"
  pkill -f pose_monitor.py; pkill -f "ros2 launch"; pkill -f mavros_node; pkill -f parameter_bridge
  pkill -9 -f mavproxy.py; pkill -9 -f arducopter; pkill -9 -f "gz sim"
  pkill -f "nidar_ws/install"; sleep 1; pkill -9 -f "nidar_ws/install"
  echo "== score:"; cat "$RUN/score.txt"
  echo "== position feed (last lines):"; tail -3 "$RUN/pose_monitor.log" 2>/dev/null
  echo "== everything is in $RUN"
}
trap cleanup EXIT

echo "== clearing leftovers"
pkill -f "python3 .*pose_monitor"; pkill -f "python3 .*rescue_mission"; pkill -f "python3 .*deliver_only"; pkill -f "ros2 launch"
pkill -f mavros_node; pkill -f parameter_bridge; pkill -9 -f mavproxy.py; pkill -9 -f arducopter; pkill -9 -f "gz sim"
pkill -f "nidar_ws/install"; sleep 1; pkill -9 -f "nidar_ws/install"
sleep 2
rm -f $S/detections.csv $S/deliveries.csv
DEFAULTS=~/ardupilot/Tools/autotest/default_params/copter.parm
if [ "$PARM" = baseline ]; then
  cp $S/snapshots/eeprom_baseline.bin ~/ardupilot/build/sitl/bin/eeprom.bin && echo "== baseline parameters restored"
else
  [ -f $S/params/$PARM ] || { echo "== ERROR: $S/params/$PARM not found"; exit 1; }
  rm -f ~/ardupilot/build/sitl/bin/eeprom.bin
  DEFAULTS=$DEFAULTS,$S/params/$PARM; cp $S/params/$PARM "$RUN/"
  echo "== fresh parameters: copter.parm + $PARM"
fi

echo "== starting Gazebo, SITL, MAVProxy (streamrate $SR), ROS launch"
gz sim -v1 -s -r --headless-rendering ~/ardupilot_gazebo/worlds/iris_runway.sdf > "$RUN/gz.log" 2>&1 &
sleep 8
if grep -q "Failed to load a world" "$RUN/gz.log"; then
  echo "== ERROR: Gazebo could not load the world:"; grep "\[Err\]" "$RUN/gz.log" | sort -u | head; exit 1
fi
( cd ~/ardupilot/build/sitl/bin && exec ./arducopter --model JSON --speedup 1 -I1 --sysid 2 \
    --defaults $DEFAULTS ) > "$RUN/sitl.log" 2>&1 &
sleep 5
$MAVPY $MAVPROXY --non-interactive --streamrate $SR --master=tcp:127.0.0.1:5770 \
  --out=127.0.0.1:14551 --logfile="$RUN/flight.tlog" > "$RUN/mavproxy.log" 2>&1 &
sleep 3
ros2 launch nidar_bringup full_mission_launch.py > "$RUN/launch.log" 2>&1 &
LAUNCH_PID=$!

echo -n "== waiting for MAVROS connection "
for i in $(seq 90); do
  timeout 3 ros2 topic echo --once /mavros/state 2>/dev/null | grep -q "connected: true" && { echo "OK"; break; }
  echo -n "."; sleep 1
  [ $i -eq 90 ] && { echo " FAILED. Check $RUN/launch.log and $RUN/sitl.log"; exit 1; }
done
ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate \
  "{stream_id: 0, message_rate: $SR, on_off: true}" > "$RUN/streamrate.log" 2>&1 \
  && echo "== MAVROS on direct SITL link, streams at $SR Hz" || echo "== WARNING: stream rate request failed"
grep -q "ai_node up" "$RUN/launch.log" && echo "== ai_node up" || echo "== WARNING: no 'ai_node up' in launch.log"
N=$(pgrep -fc "install/ai_node/lib/ai_node/ai_node")
[ "$N" = 1 ] && echo "== exactly one ai_node running" || { echo "== ERROR: $N ai_node processes - aborting"; exit 1; }

python3 $S/scripts/pose_monitor.py > "$RUN/pose_monitor.log" 2>&1 &
sleep 12; echo "== pre-flight position feed: $(tail -1 $RUN/pose_monitor.log)"

if [ "$MISSION" = "none" ]; then
  echo "== stack is up (Mission Planner on UDP 14551). Ctrl+C to stop and archive."
  while true; do sleep 3600; done
fi
echo "== running $MISSION"
python3 $S/scripts/$MISSION 2>&1 | tee "$RUN/mission.log"
