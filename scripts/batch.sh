#!/bin/bash
# Robustness batch: fly one scenario per argument, one after another, and tabulate the results.
# Usage: batch.sh SCENARIO [SCENARIO ...]     (each run takes roughly 10-15 min)
#   a plain number N means random:N;   otherwise anything start_swarm.sh accepts: a folder name in scenarios/, random:N, path.kml
#   gen:shape=3,launch=7,people=2   (three-axis scenario; commas become ; in the table)
#   e.g.  batch.sh 5 6 14 21          batch.sh 5 concave9 concave12
# Results: ~/rescueswarm_sim/runs/batch_<time>.csv   (each run's own folder has the full logs, score and results.kml)
S=~/rescueswarm_sim
[ $# -ge 1 ] || { echo "usage: batch.sh SCENARIO [SCENARIO ...]"; exit 1; }
OUT=$S/runs/batch_$(date +%Y%m%d_%H%M%S).csv
echo "scenario,found,total,false_pos,seen_by_both,delivered,dup_deliveries,to_nobody,uav1_kits,uav2_kits,geo_mean_m,drop_mean_m,drop_max_m,wall_min,run_folder" > $OUT
for arg in "$@"; do
  spec=$arg; [[ $arg =~ ^[0-9]+$ ]] && spec=random:$arg
  TAG=$(basename "$spec" .kml | tr ':/' '__')           # same tag start_swarm.sh puts at the end of the run folder name
  echo "===== $spec ($(date +%H:%M)) ====="
  T0=$(date +%s)
  timeout -s INT --kill-after=120 2400 $S/scripts/start_swarm.sh rescueswarm_12s.parm 20 mission "$spec" > /tmp/batch_$TAG.log 2>&1
  W=$(( ($(date +%s) - T0) / 60 ))
  R=$(ls -td $S/runs/*_swarm_mission_*_$TAG 2>/dev/null | head -1); F=$R/score.txt
  if [ -z "$R" ] || [ ! -s "$F" ]; then echo "${spec//,/;},FAILED,,,,,,,,,,,,$W,${R:-none}" >> $OUT; echo "  no score (see /tmp/batch_$TAG.log)"; continue; fi
  g() { grep -oP "$1" "$F" | head -1; }
  ROW="${spec//,/;},$(g 'found \K[0-9]+(?=/)'),$(g 'found [0-9]+/\K[0-9]+'),$(g 'false positives: \K[0-9]+'),$(g 'seen by both drones: \K[0-9]+'),$(g 'delivered \K[0-9]+(?=/)'),$(g 'delivered more than once: \K[0-9]+'),$(g 'deliveries to nobody: \K[0-9]+'),$(g 'uav1: \K[0-9]+(?= deliveries)'),$(g 'uav2: \K[0-9]+(?= deliveries)'),$(g 'best per survivor\): mean \K[0-9.]+'),$(g 'drop error: mean \K[0-9.]+'),$(g 'drop error: mean [0-9.]+ m, max \K[0-9.]+'),$W,$R"
  echo "$ROW" >> $OUT; echo "  $ROW"
done
echo; echo "== batch table: $OUT   (kits > 6 for one drone = that map needs the reload logic)"; (column -s, -t < $OUT 2>/dev/null || cat $OUT) | cut -c1-160
