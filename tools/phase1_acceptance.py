#!/usr/bin/env python3
"""Phase 1 acceptance test (SIM_SPEC Section 5, Phase 1, "Done when").

Starts one drone (SITL alone + MAVROS, rs_bringup/sitl_mavros.launch.py), runs
the rs_drone takeoff_land node for `repeats` cycles with no manual input,
stops everything, and checks:
  * every cycle armed, reached altitude, hovered, landed and disarmed
  * ArduPilot flight logs (*.BIN) were written into the run folder
  * no SITL / MAVROS process was left running

Settings come from config/tests/phase1.yaml. Needs `source env.sh` first.

    python tools/phase1_acceptance.py
Output: results/phase1/acceptance_<time>/ (summary.json, node_report.json,
launch.log, sitl.log, logs/*.BIN).
"""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(os.environ.get("RS_PROJECT_ROOT", Path(__file__).resolve().parents[1]))


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase1.yaml"))
    drone = cfg["drone"]
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    ns = sim["drones"][drone]["ros_namespace"]
    out = ROOT / "results" / "phase1" / time.strftime("acceptance_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    print(f"Phase 1 acceptance: {cfg['repeats']} x takeoff {cfg['takeoff_alt_m']} m / hover {cfg['hover_s']} s -> {out}")

    launch = subprocess.Popen(
        ["ros2", "launch", "rs_bringup", "sitl_mavros.launch.py", f"drone:={drone}", f"out_dir:={out}"],
        stdout=open(out / "launch.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)

    t = cfg["timeouts_s"]
    node_cmd = ["ros2", "run", "rs_drone", "takeoff_land", "--ros-args", "-r", f"__ns:={ns}",
                "-p", f"takeoff_alt_m:={float(cfg['takeoff_alt_m'])}", "-p", f"hover_s:={float(cfg['hover_s'])}",
                "-p", f"repeats:={int(cfg['repeats'])}", "-p", f"alt_tolerance_m:={float(cfg['alt_tolerance_m'])}",
                "-p", f"timeout_connect_s:={float(t['connect'])}",
                "-p", f"timeout_ready_to_arm_s:={float(t['ready_to_arm'])}",
                "-p", f"timeout_climb_s:={float(t['climb'])}", "-p", f"timeout_land_s:={float(t['land'])}",
                "-p", f"stream_rate_hz:={int(sim['mavros']['stream_rate_hz'])}",
                "-p", f"report_path:={out / 'node_report.json'}"]
    budget = t["connect"] + cfg["repeats"] * (t["ready_to_arm"] + t["climb"] + cfg["hover_s"] + t["land"] + 30)
    t0 = time.monotonic()
    try:
        node = subprocess.run(node_cmd, stdout=open(out / "node.log", "w"), stderr=subprocess.STDOUT, timeout=budget)
        node_rc = node.returncode
    except subprocess.TimeoutExpired:
        node_rc = "timeout"
    elapsed = round(time.monotonic() - t0, 1)

    # Stop the launch: SIGTERM to its whole process group, then wait.
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(launch.pid, sig)
            launch.wait(timeout=15)
            break
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue

    report = json.load(open(out / "node_report.json")) if (out / "node_report.json").exists() else {"passed": False}
    bins = sorted(str(p.relative_to(out)) for p in (out / "logs").glob("*.BIN")) if (out / "logs").exists() else []
    # Children (mavros_node, arducopter) may need a few seconds after the launch
    # process exits; only count them as leftovers if still there after 20 s.
    for _ in range(20):
        left = subprocess.run(["bash", str(ROOT / ".claude/skills/rescueswarm-sim/scripts/cleanup.sh"), "--list"],
                              capture_output=True, text=True).stdout
        if "No leftover" in left:
            break
        time.sleep(1)
    checks = {
        f"{cfg['repeats']} cycles in a row, no manual input": bool(report.get("passed")) and node_rc == 0,
        "ArduPilot logs saved in results/": len(bins) > 0,
        "no leftover SITL/MAVROS processes": "No leftover" in left,
    }
    summary = {"passed": all(checks.values()), "checks": checks, "node_exit": node_rc, "elapsed_s": elapsed,
               "ardupilot_logs": bins, "cycles": report.get("cycles", [])}
    json.dump(summary, open(out / "summary.json", "w"), indent=2)

    print(f"\n{'criterion':48} result")
    for k, v in checks.items():
        print(f"{k:48} {'PASS' if v else 'FAIL'}")
    for c in summary["cycles"]:
        if c.get("ok"):
            print(f"  cycle {c['cycle']}: arm tries {c['arm_tries']}, climb {c['climb_s']} s, "
                  f"hover alt {c['hover_alt_min_m']}-{c['hover_alt_max_m']} m, landed at {c['final_alt_m']} m, "
                  f"cycle {c['cycle_s']} s")
        else:
            print(f"  cycle {c['cycle']}: FAILED ({c.get('fail')})")
    print(f"ArduPilot logs: {', '.join(bins) or 'none'}")
    print(f"RESULT: {'PASS' if summary['passed'] else 'FAIL'}  ({out})")
    sys.exit(0 if summary["passed"] else 1)


if __name__ == "__main__":
    main()
