#!/usr/bin/env bash
# cleanup.sh: find and stop leftover Gazebo, ArduPilot SITL and MAVROS processes
# that belong to THIS project only.
#
# The lab PC is shared, so this never touches other people's processes or
# your own sims from other folders. A process counts as "ours" only if all of
# these are true:
#   1. It is owned by the current user.
#   2. It is a gz sim / SITL (arducopter, sim_vehicle.py, MAVProxy) / MAVROS process.
#   3. Its working folder is inside the project, OR its command line names the
#      project folder, OR its environment has RS_PROJECT_ROOT=<project folder>.
#      (Our launchers export RS_PROJECT_ROOT so this check is reliable.)
#
# Usage:
#   cleanup.sh            list what would be stopped (safe, changes nothing)
#   cleanup.sh --yes      stop them: Ctrl-C first, then TERM, then KILL
#   cleanup.sh --list     same as no arguments (used by check_env.sh)
set -u

ROOT="${RS_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)}"
MODE="list"
case "${1:-}" in
  --yes|-y) MODE="kill" ;;
  ""|--list) MODE="list" ;;
  -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
  *) echo "Unknown option: $1 (use --yes or --list)"; exit 2 ;;
esac

# Command-line patterns for the three kinds of process we manage.
PATTERN='(^|/| )(gz sim|gz-sim|ruby .*gz sim)|arducopter|sim_vehicle\.py|mavproxy\.py|MAVProxy|mavros_node|mavros/mavros|mavros\.launch'

# Our own shell and its parents must never be matched.
declare -A SKIP=()
p=$$
while [ "$p" -gt 1 ] 2>/dev/null; do
  SKIP[$p]=1
  p=$(awk '{print $4}' "/proc/$p/stat" 2>/dev/null) || break
done

ours=(); others=()
for d in /proc/[0-9]*; do
  pid=${d#/proc/}
  [ -n "${SKIP[$pid]:-}" ] && continue
  cmd=$(tr '\0' ' ' < "$d/cmdline" 2>/dev/null) || continue
  [ -z "$cmd" ] && continue
  echo "$cmd" | grep -Eq "$PATTERN" || continue
  echo "$cmd" | grep -Eq '(^| )(grep|pgrep|bash -c|/bin/bash -c)' && continue
  owner=$(stat -c %U "$d" 2>/dev/null)
  if [ "$owner" != "$USER" ]; then
    others+=("$pid|$owner|${cmd:0:110}"); continue
  fi
  cwd=$(readlink "$d/cwd" 2>/dev/null || true)
  mine=0
  case "$cwd/" in "$ROOT"/*) mine=1 ;; esac
  case "$cmd" in *"$ROOT"*) mine=1 ;; esac
  if [ $mine -eq 0 ] && tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx "RS_PROJECT_ROOT=$ROOT"; then
    mine=1
  fi
  if [ $mine -eq 1 ]; then ours+=("$pid|${cmd:0:110}")
  else others+=("$pid|$owner (other folder: ${cwd:-?})|${cmd:0:110}"); fi
done

echo "Project folder: $ROOT"
if [ ${#ours[@]} -eq 0 ]; then
  echo "No leftover gz sim / SITL / MAVROS processes from this project."
else
  echo "Leftover processes from this project (${#ours[@]}):"
  for e in "${ours[@]}"; do echo "  PID ${e%%|*}  ${e#*|}"; done
fi
if [ ${#others[@]} -gt 0 ]; then
  echo "Other sim processes on this PC (NOT ours, left alone):"
  for e in "${others[@]}"; do IFS='|' read -r a b c <<<"$e"; echo "  PID $a  $b  $c"; done
fi

# Ports our two-drone setup uses (spec Section 4). A busy port means a stale run.
if command -v ss >/dev/null; then
  busy=$(ss -Htulnp 2>/dev/null | grep -E ':(5760|5770|9002|9003|9012|9013)\b' || true)
  if [ -n "$busy" ]; then
    echo "Sim ports still in use (5760/5770 SITL, 9002/9012 Gazebo JSON):"
    echo "$busy" | sed 's/^/  /'
  fi
fi

[ "$MODE" = "list" ] && { [ ${#ours[@]} -gt 0 ] && echo "Run with --yes to stop them."; exit 0; }
[ ${#ours[@]} -eq 0 ] && exit 0

pids=(); for e in "${ours[@]}"; do pids+=("${e%%|*}"); done
alive() { local out=(); for q in "$@"; do kill -0 "$q" 2>/dev/null && out+=("$q"); done; echo "${out[@]:-}"; }

echo "Sending Ctrl-C (SIGINT) so they can shut down cleanly..."
kill -INT "${pids[@]}" 2>/dev/null; sleep 3
left=$(alive "${pids[@]}")
if [ -n "$left" ]; then echo "Still running: $left -> SIGTERM"; kill -TERM $left 2>/dev/null; sleep 3; fi
left=$(alive "${pids[@]}")
if [ -n "$left" ]; then echo "Still running: $left -> SIGKILL"; kill -KILL $left 2>/dev/null; sleep 1; fi
left=$(alive "${pids[@]}")
if [ -n "$left" ]; then echo "Could not stop: $left"; exit 1; fi
echo "All project sim processes stopped."
