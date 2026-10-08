#!/bin/bash
# Fault injection for coordinator tests.  inject_fault.sh uavN:mission@SECONDS | uavN:sitl@SECONDS
#   mission  kills the drone's mission program (a companion-computer crash). The flight controller keeps
#            running, so the drone stays in the air: the GCS must declare it dead and send RTL.
#   sitl     kills the drone's flight controller (the aircraft is lost).
# SECONDS is wall-clock time (the sim runs at about 0.8x real time).
SPEC=${1:?usage: inject_fault.sh uavN:mission@SECONDS}
U=${SPEC%%:*}; REST=${SPEC#*:}; KIND=${REST%%@*}; T=${REST#*@}
declare -A INST=([uav1]=0 [uav2]=1)
[ -n "${INST[$U]}" ] || { echo "== fault: unknown drone '$U'"; exit 1; }
echo "== fault armed: $KIND on $U in ${T}s"
sleep "$T"
case "$KIND" in
  mission) pkill -9 -f "rescue_mission_v4.py --ns /$U" ;;
  sitl)    pkill -9 -f "arducopter --model JSON --speedup 1 -I${INST[$U]} " ;;
  *) echo "== fault: unknown kind '$KIND'"; exit 1 ;;
esac
echo "== FAULT INJECTED: $KIND on $U at $(date +%H:%M:%S)"
