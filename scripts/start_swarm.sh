#!/bin/bash
# RescueSwarm two-drone run: one command = one fully logged, scored run.
# Usage: start_swarm.sh [params=rescueswarm_12s.parm] [streamrate=20] [mode=mission|none] [scenario=default] [fault]
#   env: DROP_ALT / REFINE_ALT (m, default 15 / 15) set the delivery profile on scenario maps; STAGGER (s, default 5) delays the second drone's take-off;
#        SURVEY_ALTS=30,35 flies the lanes at those altitudes (deliveries stay at 20/25 m); CRUISE_MS=10 tells the planner the real cruise speed.
#   fault (optional, scenario maps only): uavN:mission@SECONDS  kill that drone's mission program SECONDS after the missions start
#                                         uavN:mavros@SECONDS   kill that drone's MAVROS (position feed lost, aircraft keeps flying its last command)
#   scenario:  gen:shape=3,launch=7,people=2[,dist=120,bearing=270,layout=clustered]
#                              THREE independent controls, launch always OUTSIDE the area, 10 survivors (make_scenario.py)
#              default           the original fixed world (10 survivors, +-170 m box)   -> rescue_mission_v2.py
#              random:SEED       a random 10 ha polygon + random survivors, made on the fly (kept for reuse)
#              NAME              a folder in scenarios/ (made by make_area.py + place_humans.py)
#              path/to/area.kml  any polygon drawn in Google Earth / Mission Planner
PARM=${1:-rescueswarm_12s.parm}; SR=${2:-20}; MODE=${3:-mission}; SCEN=${4:-default}; FAULT=${5:-}; LAUNCH_PID=""
S=~/rescueswarm_sim; BIN=~/ardupilot/build/sitl/bin/arducopter
SCEN_TAG=$(basename "$SCEN" .kml | tr ':/' '__')

# Two runs at once corrupt each other (one run's cleanup kills the other's Gazebo/SITL, ai_nodes double up).
PIDF=/tmp/rescueswarm_start_swarm.pid
if [ -f "$PIDF" ]; then
  OLD=$(cat "$PIDF" 2>/dev/null)
  if [ -n "$OLD" ] && [ "$OLD" != "$$" ] && kill -0 "$OLD" 2>/dev/null && tr '\0' ' ' < /proc/$OLD/cmdline 2>/dev/null | grep -q "start_swarm"; then
    echo "== ERROR: another start_swarm.sh is still running (PID $OLD)."
    echo "   Wait for its '== wall time ... everything is in' line (or press Ctrl+C in that terminal), then start again."
    exit 1
  fi
fi
echo $$ > "$PIDF"
for i in 1 2 3; do conda deactivate 2>/dev/null; done
unset PYTHONNOUSERSITE
source /opt/ros/humble/setup.bash; source ~/nidar_ws/install/setup.bash
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export PYTHONUNBUFFERED=1
MAVPROXY=$(command -v mavproxy.py || echo ~/.local/bin/mavproxy.py)
MAVPY=/usr/bin/python3; $MAVPY -c "import MAVProxy" 2>/dev/null || MAVPY=~/miniforge3/bin/python3

# ---- scenario -----------------------------------------------------------------------------
WORLD=~/ardupilot_gazebo/worlds/iris_runway.sdf; SCEN_DIR=""
case "$SCEN" in
  default) ;;
  random:*)
    SEED=${SCEN#random:}; SCEN_DIR=$S/scenarios/rand_$SEED
    if [ ! -f $SCEN_DIR/scenario.json ]; then
      echo "== generating random scenario, seed $SEED"
      python3 $S/scripts/make_area.py --seed $SEED --out $SCEN_DIR && \
      python3 $S/scripts/place_humans.py $SCEN_DIR/area.kml --seed $SEED || { echo "== ERROR: scenario generation failed"; exit 1; }
    fi ;;
  gen:*)
    SPEC=${SCEN#gen:}                                   # e.g. gen:shape=3,launch=7,people=2[,dist=120,bearing=270,layout=clustered]
    SCEN_DIR=$S/scenarios/gen_$(echo "$SPEC" | tr -c 'A-Za-z0-9\n' '_')
    if [ ! -f $SCEN_DIR/scenario.json ]; then
      echo "== generating scenario: $SPEC"
      python3 $S/scripts/make_scenario.py --spec "$SPEC" --out $SCEN_DIR || { echo "== ERROR: scenario generation failed"; exit 1; }
    fi ;;
  *.kml)
    [ -f "$SCEN" ] || { echo "== ERROR: $SCEN not found"; exit 1; }
    SCEN_DIR=$S/scenarios/$(basename "$SCEN" .kml)
    python3 $S/scripts/place_humans.py "$SCEN" --out $SCEN_DIR || { echo "== ERROR: scenario generation failed"; exit 1; } ;;
  *)
    SCEN_DIR=$S/scenarios/$SCEN
    [ -f $SCEN_DIR/scenario.json ] || { echo "== ERROR: no scenario '$SCEN' (expected $SCEN_DIR/scenario.json)"; exit 1; } ;;
esac
[ -n "$SCEN_DIR" ] && WORLD=$SCEN_DIR/world.sdf
[ -f "$WORLD" ] || { echo "== ERROR: world file $WORLD not found"; exit 1; }

RUN=$S/runs/$(date +%Y%m%d_%H%M%S)_swarm_${MODE}_sr${SR}_${PARM%.parm}_${SCEN_TAG}
mkdir -p "$RUN"; echo "== run folder: $RUN"
rm -f $S/detections_uav*.csv $S/deliveries_uav*.csv
cp "$WORLD" "$RUN/world.sdf"
if [ -n "$SCEN_DIR" ]; then
  cp $SCEN_DIR/scenario.json $SCEN_DIR/scenario.kml $SCEN_DIR/preview.svg "$RUN/" 2>/dev/null
  python3 - "$SCEN_DIR/scenario.json" << 'PY'
import json, sys
sc = json.load(open(sys.argv[1])); c = sc['checks']
print('== scenario %s: %.2f ha, %d survivors (%s), planned coverage %.1f%%, survivors per drone %s, survey %s km'
      % (sc['name'], sc['area_m2'] / 1e4, len(sc['humans']), sc['humans_params']['layout'],
         c['planned_coverage_pct'], c['survivors_per_drone'], c['path_km']))
PY
  echo "== view in Mission Planner: $SCEN_DIR/scenario.kml  (lanes: plan_uav1.waypoints, plan_uav2.waypoints; picture: preview.svg)"
else
  echo "== scenario: default (original fixed world)"
fi
T_START=$(date +%s)

# Per-drone settings. Homes must match the spawn poses in the world file.
UAVS="uav1 uav2"
declare -A INST=([uav1]=0 [uav2]=1) SYSID=([uav1]=1 [uav2]=2) IDX=([uav1]=0 [uav2]=1) ORIGIN=([uav1]="0 0" [uav2]="5 0")
declare -A YLIM=([uav1]="-170 -20" [uav2]="10 160") ALT=([uav1]=20 [uav2]=25)
# Launch positions come from the scenario (random inside the 12 ft grid), so the homes always match the world file.
if [ -n "$SCEN_DIR" ]; then
  eval "$(python3 - "$SCEN_DIR/scenario.json" << 'PY'
import json, sys
sp = json.load(open(sys.argv[1]))['spawns']
for u in ('uav1', 'uav2'):
    print('ORIGIN[%s]="%s %s"' % (u, sp[u][0], sp[u][1]))
PY
)"
  echo "== launch positions: uav1 (${ORIGIN[uav1]})  uav2 (${ORIGIN[uav2]})   [world metres; the 12 ft launch grid is centred on 0 0]"
fi
STAGGER=${STAGGER:-5}; declare -A DELAY=([uav1]=0 [uav2]=$STAGGER)      # the second drone waits so the two never climb side by side from the 12 ft grid
DROP_ALT=${DROP_ALT:-15}; REFINE_ALT=${REFINE_ALT:-15}     # override per run:  DROP_ALT=10 REFINE_ALT=10 start_swarm.sh ...

cleanup() {
  echo; echo "== stopping and archiving to $RUN"
  pkill -TERM -f "python3 .*rescue_mission" 2>/dev/null; pkill -TERM -f "python3 .*gcs_coordinator" 2>/dev/null
  [ -n "$LAUNCH_PID" ] && kill -INT $LAUNCH_PID 2>/dev/null && sleep 3     # ai_nodes write final CSVs
  if [ -n "$LAUNCH_PID" ]; then
    cp $S/detections_uav*.csv $S/deliveries_uav*.csv "$RUN/" 2>/dev/null
    python3 $S/scripts/compare_swarm.py "$RUN" > "$RUN/score.txt" 2>&1
    python3 $S/scripts/coord_report.py "$RUN" >> "$RUN/score.txt" 2>&1
    python3 $S/scripts/results_kml.py "$RUN" > /dev/null 2>&1
  else
    echo "== aborted before launch - nothing scored"
  fi
  git -C $S rev-parse --short HEAD > "$RUN/git_commit.txt"
  echo $(( $(date +%s) - T_START )) > "$RUN/wall_seconds.txt"
  [ "$(cat $PIDF 2>/dev/null)" = "$$" ] && rm -f "$PIDF"          # release the single-run guard (stack is stopped below)
  pkill -f "python3 .*pose_monitor"; pkill -9 -f "python3 .*rescue_mission"; pkill -9 -f "python3 .*gcs_coordinator"
  pkill -f "ros2 launch"; pkill -f mavros_node; pkill -f parameter_bridge
  pkill -9 -f mavproxy.py; pkill -9 -f arducopter; pkill -9 -f "gz sim"
  pkill -f "nidar_ws/install"; sleep 1; pkill -9 -f "nidar_ws/install"
  [ -f "$RUN/score.txt" ] && { echo "== score:"; cat "$RUN/score.txt"; }
  for u in $UAVS; do echo "== $u position feed: $(tail -1 $RUN/pose_monitor_$u.log 2>/dev/null)"; done
  [ -f "$RUN/results.kml" ] && echo "== results.kml written (survivors, detections, release points): open it in Mission Planner / Google Earth"
  echo "== live view stays up at http://localhost:8090 with the final state until the next run (stop it: pkill -f swarm_view)"
  echo "== wall time $(( ($(date +%s) - T_START) / 60 )) min | everything is in $RUN"
}
trap cleanup EXIT

echo "== clearing leftovers"
pkill -f "python3 .*pose_monitor"; pkill -9 -f "python3 .*rescue_mission"; pkill -9 -f "python3 .*gcs_coordinator"; pkill -f "python3 .*deliver_only"; pkill -9 -f "python3 .*swarm_view"
pkill -f "ros2 launch"; pkill -f mavros_node; pkill -f parameter_bridge
pkill -9 -f mavproxy.py; pkill -9 -f arducopter; pkill -9 -f "gz sim"
pkill -f "nidar_ws/install"; sleep 1; pkill -9 -f "nidar_ws/install"; sleep 2
for i in $(seq 10); do ss -ltn 2>/dev/null | grep -q ":8090 " || break; sleep 0.5; done   # the old live view must release its port

[ -f $S/params/$PARM ] || { echo "== ERROR: $S/params/$PARM not found"; exit 1; }
cp $S/params/$PARM "$RUN/"
DEFAULTS=~/ardupilot/Tools/autotest/default_params/copter.parm,$S/params/$PARM

echo "== starting Gazebo ($(basename $WORLD))"
gz sim -v1 -s -r --headless-rendering $WORLD > "$RUN/gz.log" 2>&1 &
sleep 8
if grep -q "Failed to load a world" "$RUN/gz.log"; then
  echo "== ERROR: Gazebo could not load the world:"; grep "\[Err\]" "$RUN/gz.log" | sort -u | head; exit 1
fi

for u in $UAVS; do
  D=$S/sitl/$u; mkdir -p $D; rm -f $D/eeprom.bin          # own folder = own parameter store
  I=${INST[$u]}
  ( cd $D && exec $BIN --model JSON --speedup 1 -I$I --sysid ${SYSID[$u]} --defaults $DEFAULTS ) > "$RUN/sitl_$u.log" 2>&1 &
  echo "== SITL $u: instance $I, sysid ${SYSID[$u]}, MAVLink TCP $((5760+10*I)) + $((5762+10*I)), physics UDP $((9002+10*I))"
done
sleep 5
$MAVPY $MAVPROXY --non-interactive --streamrate $SR --master=tcp:127.0.0.1:5760 --master=tcp:127.0.0.1:5770 \
  --out=127.0.0.1:14551 --logfile="$RUN/flight.tlog" > "$RUN/mavproxy.log" 2>&1 &
sleep 3
ros2 launch $S/launch/swarm_launch.py > "$RUN/launch.log" 2>&1 &
LAUNCH_PID=$!
python3 $S/scripts/swarm_view.py --port 8090 ${SCEN_DIR:+--scenario $SCEN_DIR} --world "$RUN/world.sdf" \
  --record "$RUN/viz.jsonl" > "$RUN/swarm_view.log" 2>&1 &
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo "== live view: http://localhost:8090   (another machine on the network: http://${IP:-this-pc}:8090)"

for u in $UAVS; do
  echo -n "== waiting for $u MAVROS "
  for i in $(seq 90); do
    timeout 3 ros2 topic echo --once /$u/mavros/state 2>/dev/null | grep -q "connected: true" && { echo "OK"; break; }
    echo -n "."; sleep 1
    [ $i -eq 90 ] && { echo " FAILED. Check $RUN/launch.log and $RUN/sitl_$u.log"; exit 1; }
  done
  OKS=0
  for t in 1 2 3; do
    if timeout 20 ros2 service call /$u/mavros/set_stream_rate mavros_msgs/srv/StreamRate \
         "{stream_id: 0, message_rate: $SR, on_off: true}" > "$RUN/streamrate_$u.log" 2>&1; then OKS=1; break; fi
    echo "   $u stream-rate request attempt $t failed, retrying"; sleep 2
  done
  [ $OKS = 1 ] && echo "== $u streams at $SR Hz" || echo "== WARNING: $u stream rate not set (see $RUN/streamrate_$u.log)"
done
N=$(pgrep -fc "install/ai_node/lib/ai_node/ai_node")
[ "$N" = 2 ] && echo "== two ai_nodes running" || { echo "== ERROR: $N ai_node processes (expected 2) - aborting"; exit 1; }

for u in $UAVS; do
  python3 $S/scripts/pose_monitor.py --ros-args -r __node:=pose_monitor_$u \
    -r /mavros/local_position/pose:=/$u/mavros/local_position/pose > "$RUN/pose_monitor_$u.log" 2>&1 &
done
sleep 12
for u in $UAVS; do echo "== $u pre-flight feed: $(tail -1 $RUN/pose_monitor_$u.log)"; done

if [ "$MODE" = "none" ]; then
  echo "== both drones up (Mission Planner on UDP 14551). Ctrl+C to stop and archive."
  while true; do sleep 3600; done
fi

echo "== launching both missions (scenario: $SCEN)"
if [ -n "$SCEN_DIR" ]; then
  python3 $S/scripts/gcs_coordinator.py --scenario $SCEN_DIR --uavs $UAVS --drop-alt $DROP_ALT --refine-alt $REFINE_ALT ${SURVEY_ALTS:+--survey-alts $SURVEY_ALTS} ${CRUISE_MS:+--cruise-ms $CRUISE_MS} --log "$RUN/gcs_log.jsonl" 2>&1 | sed -u "s/^/[gcs] /" | tee "$RUN/coordinator.log" &
  sleep 3
  echo "== GCS coordinator up (log: $RUN/gcs_log.jsonl)"
  [ -n "$FAULT" ] && { ( sleep 1; $S/scripts/inject_fault.sh $FAULT ) & }
fi
PIDS=""
for u in $UAVS; do
  if [ -n "$SCEN_DIR" ]; then
    CMD="python3 $S/scripts/rescue_mission_v4.py --ns /$u --origin ${ORIGIN[$u]} --alt ${ALT[$u]} --start-delay ${DELAY[$u]} --drop-alt $DROP_ALT --refine-alt $REFINE_ALT"
  else
    CMD="python3 $S/scripts/rescue_mission_v2.py 170 --ns /$u --origin ${ORIGIN[$u]} --ylim ${YLIM[$u]} --alt ${ALT[$u]}"
  fi
  $CMD 2>&1 | sed -u "s/^/[$u] /" | tee "$RUN/mission_$u.log" &
  PIDS="$PIDS $!"
done
wait $PIDS
