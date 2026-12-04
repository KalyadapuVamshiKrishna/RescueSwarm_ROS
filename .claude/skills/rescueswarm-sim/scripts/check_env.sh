#!/usr/bin/env bash
# check_env.sh: health check for the RescueSwarm sim on the lab PC.
# Read-only: it installs nothing and changes nothing.
#
# Each line starts with OK, WARN or FAIL, followed by a plain-words explanation.
# Exit code = number of FAIL lines (0 means everything needed is in place).
#
# Expected versions come from docs/SIM_SPEC.md Section 3. Override with env vars
# if the spec changes: RS_EXPECT_ROS, RS_EXPECT_GZ_MAJOR, ARDUPILOT_DIR,
# ARDUPILOT_GAZEBO_DIR. Disk thresholds (GB) are RS_DISK_WARN_GB / RS_DISK_FAIL_GB.
set -u

SKILL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="${RS_PROJECT_ROOT:-$(cd "$SKILL_DIR/../../.." && pwd)}"
EXPECT_ROS="${RS_EXPECT_ROS:-humble}"   # decided 2026-12-04: build on Humble
EXPECT_GZ_MAJOR="${RS_EXPECT_GZ_MAJOR:-8}"
AP_DIR="${ARDUPILOT_DIR:-}"
if [ -z "$AP_DIR" ]; then   # spec: stable-tag worktree under third_party/, else the dev checkout
  AP_DIR=$(ls -d "$ROOT"/third_party/ardupilot* 2>/dev/null | head -1)
  [ -z "$AP_DIR" ] && AP_DIR="$HOME/ardupilot"
fi
APG_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
DISK_WARN="${RS_DISK_WARN_GB:-20}"   # below this: be careful with builds/bags
DISK_FAIL="${RS_DISK_FAIL_GB:-10}"   # spec Section 3: stop builds/batches below 10 GB (proposed)
FAILS=0

ok()   { printf 'OK    %s\n' "$*"; }
warn() { printf 'WARN  %s\n' "$*"; }
fail() { printf 'FAIL  %s\n' "$*"; FAILS=$((FAILS+1)); }
hdr()  { printf '\n== %s ==\n' "$*"; }

echo "RescueSwarm environment check — $(date '+%Y-%m-%d %H:%M')"
echo "Project folder: $ROOT"

hdr "Operating system"
os=$(lsb_release -ds 2>/dev/null || grep PRETTY_NAME /etc/os-release | cut -d= -f2 | tr -d '"')
case "$os" in
  *22.04*) ok "$os (matches the plan: Ubuntu 22.04 + ROS 2 Humble)";;
  *) warn "$os — the plan is Ubuntu 22.04 + ROS 2 Humble. Humble only installs from apt on 22.04.";;
esac

hdr "ROS 2"
distros=$(ls /opt/ros 2>/dev/null | tr '\n' ' ')
if [ -z "$distros" ]; then
  fail "No ROS 2 found in /opt/ros. Nothing ROS-based can run yet."
else
  if [ -d "/opt/ros/$EXPECT_ROS" ]; then ok "ROS 2 $EXPECT_ROS installed (/opt/ros: $distros)"
  else fail "ROS 2 $EXPECT_ROS (spec) is not installed. Found: $distros. The project builds on Humble."; fi
  if [ -n "${ROS_DISTRO:-}" ]; then ok "This shell has ROS sourced: ROS_DISTRO=$ROS_DISTRO"
  else warn "ROS is not sourced in this shell. Run: source /opt/ros/<distro>/setup.bash"; fi
  for d in /opt/ros/*; do
    if [ -d "$d/share/mavros" ]; then ok "MAVROS present for $(basename "$d")"
    else warn "MAVROS not installed for $(basename "$d") (needed from Phase 1; Vamshi runs: sudo apt install ros-$(basename "$d")-mavros ros-$(basename "$d")-mavros-extras)"; fi
    pb="$d/lib/ros_gz_bridge/parameter_bridge"
    if [ -x "$pb" ]; then
      if ldd "$pb" 2>/dev/null | grep -q 'gz-transport13'; then ok "system ros_gz bridge for $(basename "$d") is built for Harmonic"
      else warn "system ros_gz bridge for $(basename "$d") is built for Gazebo Fortress, not Harmonic: it can't talk to our sim. We build ros_gz from source in ros2_ws (Phase 4)."; fi
    else warn "no system ros_gz bridge for $(basename "$d") (we build it in ros2_ws in Phase 4)"; fi
  done
  if ls /usr/share/GeographicLib/geoids/* >/dev/null 2>&1; then ok "GeographicLib geoid datasets present (MAVROS needs them)"
  else warn "GeographicLib datasets missing: MAVROS will crash on start without them"; fi
fi

hdr "Gazebo"
if command -v gz >/dev/null; then
  gzv=$(timeout 15 gz sim --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+\.[0-9]+' | head -1)
  if [ -z "$gzv" ]; then fail "'gz' exists but 'gz sim --version' gave no version (broken install?)"
  elif [ "${gzv%%.*}" = "$EXPECT_GZ_MAJOR" ]; then ok "Gazebo Sim $gzv (Harmonic)"
  else fail "Gazebo Sim $gzv — the spec expects $EXPECT_GZ_MAJOR.x (Harmonic)"; fi
else
  fail "'gz' command not found: Gazebo is not installed or not on PATH"
fi
if [ "${GZ_VERSION:-}" = "harmonic" ]; then ok "GZ_VERSION=harmonic in this shell"
else warn "GZ_VERSION is '${GZ_VERSION:-unset}'. ros_gz builds need GZ_VERSION=harmonic"; fi
grep -q 'GZ_VERSION=harmonic' "$HOME/.bashrc" 2>/dev/null \
  && ok "~/.bashrc exports GZ_VERSION=harmonic" \
  || warn "~/.bashrc does not export GZ_VERSION=harmonic (new terminals won't have it)"

hdr "ArduPilot"
if [ -e "$AP_DIR/.git" ]; then
  tag=$(git -C "$AP_DIR" describe --tags 2>/dev/null)
  ok "ArduPilot checkout at $AP_DIR: $tag"
  case "$tag" in *beta*|*-g[0-9a-f]*) warn "That is not a clean Copter stable tag. The project should use a stable-tag worktree in third_party/ (Phase 0).";; esac
  if ls "$AP_DIR"/build/sitl/bin/arducopter >/dev/null 2>&1; then ok "SITL binary built (build/sitl/bin/arducopter)"
  else warn "SITL binary not built yet (./waf configure --board sitl && ./waf copter)"; fi
else
  fail "No ArduPilot checkout at $AP_DIR (set ARDUPILOT_DIR if it lives elsewhere)"
fi
sv=$(command -v sim_vehicle.py || true)
case "$sv" in
  "$AP_DIR"/*) ok "sim_vehicle.py on PATH is ours ($sv)";;
  "") warn "sim_vehicle.py not on PATH. Use $AP_DIR/Tools/autotest/sim_vehicle.py";;
  *) warn "sim_vehicle.py on PATH is $sv, not ours. Call $AP_DIR/Tools/autotest/sim_vehicle.py by full path";;
esac
command -v mavproxy.py >/dev/null && ok "MAVProxy on PATH" || warn "MAVProxy not on PATH"
if [ -d "$APG_DIR" ]; then
  [ -n "$(git -C "$APG_DIR" status --porcelain 2>/dev/null)" ] && warn "~/ardupilot_gazebo has local edits (not ours). We only use its plugin; models come from its git HEAD."
  if ls "$APG_DIR"/build/libArduPilotPlugin.so >/dev/null 2>&1; then ok "ardupilot_gazebo plugin built ($APG_DIR/build)"
  else warn "ardupilot_gazebo found but libArduPilotPlugin.so not built"; fi
  case ":${GZ_SIM_SYSTEM_PLUGIN_PATH:-}:" in *"$APG_DIR/build"*) ok "GZ_SIM_SYSTEM_PLUGIN_PATH includes the plugin";;
    *) warn "GZ_SIM_SYSTEM_PLUGIN_PATH does not include $APG_DIR/build (Gazebo won't find the ArduPilot plugin)";; esac
else
  fail "No ardupilot_gazebo checkout at $APG_DIR"
fi

hdr "Python venv"
VENV="$ROOT/.venv"
if [ -x "$VENV/bin/python" ]; then
  npv=$("$VENV/bin/python" -c 'import numpy; print(numpy.__version__)' 2>/dev/null)
  if [ -z "$npv" ]; then fail "venv exists but numpy cannot be imported in it"
  elif [ "${npv%%.*}" -ge 2 ]; then fail "venv numpy is $npv — must be <2 or cv_bridge crashes (the old ai_node bug)"
  else ok "venv numpy $npv (<2, safe for cv_bridge)"; fi
  grep -q 'include-system-site-packages = true' "$VENV/pyvenv.cfg" 2>/dev/null \
    && ok "venv sees system packages (--system-site-packages), so ROS Python works" \
    || fail "venv was made without --system-site-packages: ROS Python packages are invisible in it"
  [ "${VIRTUAL_ENV:-}" = "$VENV" ] && ok "venv is active in this shell" || warn "venv not active. Run: source $VENV/bin/activate"
else
  warn "No project venv yet at $VENV (Phase 0 creates it)"
fi

hdr "Disk and GPU"
free_gb=$(df -BG --output=avail "$ROOT" | tail -1 | tr -dc '0-9')
used=$(df -h --output=pcent "$ROOT" | tail -1 | tr -d ' ')
if [ "$free_gb" -lt "$DISK_FAIL" ]; then fail "Only ${free_gb} GB free ($used used). Clean results/ before building anything."
elif [ "$free_gb" -lt "$DISK_WARN" ]; then warn "${free_gb} GB free ($used used). Low: keep rosbags off, clean old results/."
else ok "${free_gb} GB free ($used used)"; fi
if command -v nvidia-smi >/dev/null; then
  g=$(nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader 2>/dev/null | head -1)
  [ -n "$g" ] && ok "GPU: $g (shared with other teams)" || warn "nvidia-smi present but returned nothing"
else
  warn "nvidia-smi not found: camera rendering needs the NVIDIA GPU"
fi

hdr "Leftover sim processes"
bash "$SKILL_DIR/scripts/cleanup.sh" --list | sed 's/^/      /'

echo
if [ "$FAILS" -eq 0 ]; then echo "Summary: no blocking problems."; else echo "Summary: $FAILS blocking problem(s) — see FAIL lines."; fi
exit "$FAILS"
