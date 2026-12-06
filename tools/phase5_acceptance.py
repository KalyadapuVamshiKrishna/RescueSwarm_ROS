#!/usr/bin/env python3
"""Phase 5 acceptance test (SIM_SPEC Section 5, Phase 5 "Done when"): one drone flies
the whole mission on a no-fault scenario with no operator input.

1. Scenario world + Gazebo + SITL (tools/sim_gazebo.py), then the ROS side:
   bridge, MAVROS, rs_detector (oracle), and the sim-only kit manager and judge
   (rs_bringup sim_drone.launch.py).
2. Starts rs_drone's mission node with the area KML and waits until it ends.
   This tool sends nothing to the drone: everything after the start is the node's.
3. Checks against truth: every person found once (search), and from the judge:
   every person served within 1 m, reload done without input, mission time.

    source env.sh && python tools/phase5_acceptance.py               # full mission
    python tools/phase5_acceptance.py --search-only                  # search part only
    python tools/phase5_acceptance.py --gui                          # also open the Gazebo window
                                                                     # (camera follows the drone)
While it runs, a live dashboard is at http://127.0.0.1:<dashboard.port in
config/sim.yaml>/ (rs_sim_tools dashboard; --no-dashboard to skip it).
Output: results/phase5/<acceptance|search>_<time>/ (summary.json, report.txt,
mission_drone1.json, judge.json, kit_events_drone1.jsonl, mission_map.png, logs)
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_gazebo  # noqa: E402
from drone_model import ROOT  # noqa: E402


class Listener:
    """True path (sim tool) and the drone's status messages."""

    def __init__(self, ns):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rs_interfaces.msg import DroneStatus
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("phase5_acceptance", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.lock = threading.Lock()
        self.path, self.status, self._last = [], None, -1.0
        self.node.create_subscription(Odometry, f"/sim{ns}/odometry", self.on_truth, qos_profile_sensor_data)
        self.node.create_subscription(DroneStatus, f"{ns}/status", self.on_status, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def on_truth(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self._last >= 0.5:
            p = m.pose.pose.position
            with self.lock:
                self.path.append((t, p.x, p.y, p.z))
            self._last = t

    def on_status(self, m):
        self.status = m

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def gui_follow(model, log, timeout_s=120):
    """Make the Gazebo window's camera follow the drone. The GUI's CameraTracking
    plugin offers /gui/follow once the window is up; retry until then."""
    def run():
        end = time.time() + timeout_s
        while time.time() < end:
            r = subprocess.run(["gz", "service", "-s", "/gui/follow", "--reqtype", "gz.msgs.StringMsg",
                                "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", f'data: "{model}"'],
                               capture_output=True, text=True)
            if "data: true" in r.stdout:
                # Camera 12 m behind, 12 m to the side and 10 m above the drone (world axes).
                subprocess.run(["gz", "service", "-s", "/gui/follow/offset", "--reqtype", "gz.msgs.Vector3d",
                                "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req",
                                "x: -12, y: -12, z: 10"], capture_output=True, text=True)
                log(f"Gazebo window: camera follows {model} (right-click the model in the window to change view)")
                return
            time.sleep(3)
        log("Gazebo window: could not make the camera follow the drone (no /gui/follow service); "
            "right-click the drone in the window and choose Follow")
    threading.Thread(target=run, daemon=True).start()


def plot(out, truth, mission, judge, path):
    fig, ax = plt.subplots(figsize=(9, 8))
    poly = np.array(truth["area"]["polygon"] + truth["area"]["polygon"][:1])
    ax.plot(poly[:, 0], poly[:, 1], color="#2b6cb0", lw=2, label="search area")
    for i, (a, b) in enumerate(mission.get("lines", [])):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#a0aec0", lw=1, ls="--", label="planned lines" if i == 0 else None)
    if path:
        p = np.array(path)
        ax.plot(p[:, 1], p[:, 2], color="#2d3748", lw=0.8, label="flown (true)")
    g = np.array(truth["launch"]["corners"] + truth["launch"]["corners"][:1])
    ax.plot(g[:, 0], g[:, 1], color="#38a169", lw=2, label="launch grid")
    pp = np.array([[p["x"], p["y"]] for p in truth["people"]])
    ax.scatter(pp[:, 0], pp[:, 1], s=60, facecolors="none", edgecolors="#e53e3e", lw=1.5, label="people (true)", zorder=3)
    tg = [t for t in mission.get("targets", []) if t["confirmed"]]
    if tg:
        t = np.array([x["xy"] for x in tg])
        ax.scatter(t[:, 0], t[:, 1], marker="+", s=80, color="#2b6cb0", label="confirmed targets", zorder=4)
    kits = (judge or {}).get("kits", [])
    if kits:
        k = np.array([x["xyz"][:2] for x in kits])
        ax.scatter(k[:, 0], k[:, 1], marker="s", s=20, color="#dd6b20", label="kits landed", zorder=5)
    ax.set_aspect("equal")
    ax.set(xlabel="east (m)", ylabel="north (m)", title=f"Phase 5 mission, {truth['scenario']}")
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "mission_map.png", dpi=110)


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("source env.sh first")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--search-only", action="store_true", help="search, then return and land (no deliveries)")
    ap.add_argument("--scenario", help="override the scenario in config/tests/phase5.yaml")
    ap.add_argument("--gui", action="store_true", help="open the Gazebo window too (needs a desktop); camera follows the drone")
    ap.add_argument("--no-dashboard", action="store_true", help="do not start the live web dashboard")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase5.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    mission_cfg = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    drone = cfg["drone"]
    ns = sim["drones"][drone]["ros_namespace"].rstrip("/")
    scenario = ROOT / (args.scenario or cfg["scenario"])
    if not args.search_only:
        missing = [k for k, v in (("delivery.drop_height_m", mission_cfg["delivery"]["drop_height_m"]),
                                  ("reload.time_s", mission_cfg["reload"]["time_s"])) if v is None]
        if missing:
            sys.exit(f"cannot run the full mission: {', '.join(missing)} not set in config/mission.yaml "
                     f"(TO CONFIRM). Use --search-only for the search part.")
    kind = "search" if args.search_only else "acceptance"
    out = ROOT / "results/phase5" / f"{kind}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    log(f"Phase 5 {kind}: {drone}, {scenario.name} -> {out}")
    gui = args.gui
    if gui and not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        log("--gui: no desktop display here (DISPLAY not set), running headless")
        gui = False
    procs = sim_gazebo.start(drone, out, gui=gui, scenario=scenario)
    if gui:
        gui_follow(f"rs_quad_{drone}", log)
    truth = json.load(open(out / "truth.json"))
    kml = out / "area.kml"
    shutil.copy(ROOT / "generated/worlds" / truth["scenario"] / "area.kml", kml)
    la = subprocess.Popen(["ros2", "launch", "rs_bringup", "sim_drone.launch.py", f"drone:={drone}",
                           f"truth_file:={out / 'truth.json'}", f"scenario_file:={scenario}", f"out_dir:={out}",
                           f"dashboard:={'false' if args.no_dashboard else 'true'}"],
                          stdout=open(out / "ros_launch.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    if not args.no_dashboard:
        log(f"LIVE DASHBOARD: open http://127.0.0.1:{sim['dashboard']['port']}/ in a browser on this PC")
    ros = Listener(ns)
    mission_cmd = ["ros2", "run", "rs_drone", "mission", "--ros-args", "-r", f"__node:=mission_{drone}",
                   "-p", "use_sim_time:=true", "-p", f"drone:={drone}", "-p", f"kml_file:={kml}",
                   "-p", f"out_dir:={out}"] + (["-p", "stop_after:=search"] if args.search_only else [])
    mi = None
    try:
        time.sleep(5)
        mi = subprocess.Popen(mission_cmd, stdout=open(out / "mission.log", "w"), stderr=subprocess.STDOUT,
                              start_new_session=True)
        last = None
        while mi.poll() is None:
            if time.time() - t_start > cfg["wall_timeout_s"]:
                log("wall-clock timeout: stopping the mission node")
                break
            s = ros.status
            if s is not None and (s.task, s.detail) != last:
                last = (s.task, s.detail)
                log(f"status: {s.task:8s} {s.detail}  (kits {s.kits_left}, lines {s.lines_done}/{s.lines_total}, "
                    f"targets {s.targets_served}/{s.targets_confirmed}, {s.mode})")
            time.sleep(1.0)
        time.sleep(5)       # let the judge see the last disarm
    finally:
        if mi is not None and mi.poll() is None:
            os.killpg(mi.pid, signal.SIGINT)
            try:
                mi.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(mi.pid, signal.SIGKILL)
        la.send_signal(signal.SIGINT)
        try:
            la.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(la.pid, signal.SIGKILL)
        path = list(ros.path)
        ros.close()
        sim_gazebo.stop(procs)

    mfile = out / f"mission_{drone}.json"
    mission = json.load(open(mfile)) if mfile.exists() else {}
    judge = json.load(open(out / "judge.json")) if (out / "judge.json").exists() else {}
    people = truth["people"]
    match = float(cfg["target_match_m"])
    conf = [t for t in mission.get("targets", []) if t["confirmed"]]
    found = {}
    false_targets = []
    for t in conf:
        d, p = min((math.hypot(p["x"] - t["xy"][0], p["y"] - t["xy"][1]), p["id"]) for p in people)
        if d <= match:
            found.setdefault(p, []).append(round(d, 3))
        else:
            false_targets.append(t)
    dup = {p: v for p, v in found.items() if len(v) > 1}
    found_err = [v[0] for v in found.values()]
    first_seen = sorted(t["first_t"] for t in conf)
    checks = {
        "mission node finished without error": bool(mission.get("ok")),
        "all search lines flown": mission.get("lines_done") == len(mission.get("lines", [])) > 0,
        f"every person found (confirmed target within {match} m)": len(found) == len(people),
        "each person counted once (no duplicate targets)": not dup,
        "no false targets (zero-noise oracle)": not false_targets,
    }
    if not args.search_only:
        checks.update({
            f"all {len(people)} people served within {judge.get('accuracy_m')} m": judge.get("people_served") == len(people),
            "no kit wasted": judge.get("kits_wasted", 1) == 0,
            "reload happened without operator input": judge.get("reloads", 0) >= 1,
            "mission time logged": judge.get("mission_time_s") is not None,
        })
    passed = all(checks.values())
    summary = {"passed": passed, "kind": kind, "scenario": scenario.name, "checks": checks,
               "lines": len(mission.get("lines", [])), "planned_search_path_m": mission.get("planned_search_path_m"),
               "flown_m": mission.get("flown_m"),
               "search_time_s": (mission["t_search_done"] - mission["t_takeoff"]) if mission.get("t_search_done") else None,
               "targets_confirmed": len(conf), "people_found": len(found),
               "found_error_m": {"max": max(found_err) if found_err else None,
                                 "mean": round(float(np.mean(found_err)), 3) if found_err else None},
               "duplicates": dup, "false_targets": false_targets,
               "time_all_found_s": (first_seen[len(people) - 1] - mission["t_takeoff"])
               if len(found) == len(people) and mission.get("t_takeoff") else None,
               "judge": {k: v for k, v in judge.items() if k not in ("people", "kits")},
               "error": mission.get("error")}
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    plot(out, truth, mission, judge, path)

    log(f"lines {summary['lines']}, planned search path {summary['planned_search_path_m']} m, flown {summary['flown_m']} m, "
        f"search took {summary['search_time_s'] and round(summary['search_time_s'])} s (sim)")
    log(f"targets confirmed {len(conf)}; people found {len(found)}/{len(people)}, position error max "
        f"{summary['found_error_m']['max']} m, mean {summary['found_error_m']['mean']} m; "
        f"all found {summary['time_all_found_s'] and round(summary['time_all_found_s'])} s after takeoff")
    if not args.search_only:
        j = summary["judge"]
        log(f"judge: served {j.get('people_served')}/{len(people)}, delivery error max {j.get('delivery_error_m')}, "
            f"wasted {j.get('kits_wasted')}, reloads {j.get('reloads')}, mission time {j.get('mission_time_s')} s "
            f"(cap {j.get('time_cap_s')}, target {j.get('time_target_s')})")
    if mission.get("error"):
        log(f"mission error: {mission['error']}")
    log(f"\n{'criterion':62} result")
    for k, v in checks.items():
        log(f"{k:62} {'PASS' if v else 'FAIL'}")
    left_over = subprocess.run(["pgrep", "-af", r"^(\S*/)?(arducopter|mavros_node|parameter_bridge|detector|kit_manager|judge|dashboard|mission) |^gz sim"],
                               capture_output=True, text=True).stdout.strip()
    log(f"processes left: {left_over or 'none'}")
    log(f"RESULT: {'PASS' if passed else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
