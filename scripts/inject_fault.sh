#!/bin/bash
# Fault injection for coordinator tests.  inject_fault.sh uavN:mission@SECONDS | uavN:mavros@SECONDS
#   mission  kills the drone's mission program (companion-computer crash). Its flight controller and MAVROS
#            keep running, so the drone stays in the air: the GCS must notice the missing status and send RTL.
#   mavros   kills the drone's MAVROS: its position feed stops while its mission program keeps talking.
# NOT offered: killing the flight controller (SITL). Gazebo steps in lockstep with BOTH SITL instances, so
# killing one freezes the physics of the other drone too (seen in the first fault run: both feeds stopped).
# SECONDS is wall-clock time (the sim runs at about 0.8x real time).
SPEC=${1:?usage: inject_fault.sh uavN:mission@SECONDS}
U=${SPEC%%:*}; REST=${SPEC#*:}; KIND=${REST%%@*}; T=${REST#*@}
case "$U" in uav1|uav2) ;; *) echo "== fault: unknown drone '$U'"; exit 1;; esac
echo "== fault armed: $KIND on $U in ${T}s"
sleep "$T"
case "$KIND" in
  mission) PAT="rescue_mission_v4.py --ns /$U" ;;
  mavros)  PAT="mavros_node.*$U" ;;
  *) echo "== fault: unknown kind '$KIND' (use mission or mavros)"; exit 1 ;;
esac
N=$(pgrep -fc "$PAT")
if [ "${N:-0}" = 0 ]; then
  echo "== FAULT NOT INJECTED: nothing matched '$PAT'. Look at the real names with:  pgrep -fa mavros_node"; exit 1
fi
pkill -9 -f "$PAT"
echo "== FAULT INJECTED: $KIND on $U at $(date +%H:%M:%S) ($N process(es) killed)"
