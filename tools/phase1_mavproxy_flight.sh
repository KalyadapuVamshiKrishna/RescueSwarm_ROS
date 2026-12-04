#!/usr/bin/env bash
# Phase 1 step 2: fly ArduPilot SITL (no Gazebo) from MAVProxy with typed commands.
#
# This feeds MAVProxy the same commands you would type by hand, with pauses:
#   mode guided / arm throttle / takeoff 20 / guided <lat> <lon> 20 / mode rtl
# RTL flies home, lands and disarms by itself.
#
# Interactive version (with map and console windows), from the project root:
#   third_party/ardupilot-Copter-4.7.3/Tools/autotest/sim_vehicle.py -v ArduCopter -I0 --no-rebuild --console --map
# then type the commands above at the MAV> prompt.
#
# Output: results/phase1/mavproxy_<time>/ (MAVProxy transcript, SITL logs).
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
AP="$ROOT/$(python3 -c "import yaml;print(yaml.safe_load(open('$ROOT/config/sim.yaml'))['ardupilot']['dir'])")"
ALT=$(python3 -c "import yaml;print(yaml.safe_load(open('$ROOT/config/tests/phase1.yaml'))['takeoff_alt_m'])")
OUT="$ROOT/results/phase1/mavproxy_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT" && cd "$OUT"
export RS_PROJECT_ROOT="$ROOT"

# Target point: about 50 m north of SITL's default home (CMAC, -35.363261, 149.165230).
# 0.00045 deg latitude ~ 50 m. A demo point only, not a mission value.
TLAT=-35.362811; TLON=149.165230

{
  sleep 45; echo "mode guided"
  sleep 3;  echo "arm throttle"
  sleep 3;  echo "takeoff $ALT"
  sleep 30; echo "guided $TLAT $TLON $ALT"
  sleep 25; echo "mode rtl"
  sleep 70; echo "exit"
} | timeout 240 "$AP/Tools/autotest/sim_vehicle.py" -v ArduCopter -I0 --no-rebuild \
      --mavproxy-args="--state-basedir=$OUT" > mavproxy_transcript.txt 2>&1

echo "Transcript: $OUT/mavproxy_transcript.txt"
grep -aE "Mode |ARMED|DISARMED|Arming|Disarming|Reached|Takeoff|land|Land" mavproxy_transcript.txt | tail -25
bash "$ROOT/.claude/skills/rescueswarm-sim/scripts/cleanup.sh" --yes | tail -3
