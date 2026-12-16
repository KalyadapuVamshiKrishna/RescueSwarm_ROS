#!/usr/bin/env python3
"""Phase 6 acceptance test (SIM_SPEC Section 5, Phase 6): two drones and the GCS fly one
mission together with no operator input except START.

1. Scenario world with both drones on the launch grid + Gazebo + two SITL (tools/sim_gazebo.py).
2. The ROS side for both (rs_bringup sim_swarm.launch.py): bridge, MAVROS, detector, kit
   manager per drone, one judge.
3. The GCS (rs_gcs gcs) and each drone's mission node (-p gcs:=true), then the operator's START.
4. Waits until both mission nodes end (the GCS recalls them when everyone is served).
5. Checks against truth: every person found once, every person served within the accuracy,
   no kit wasted, minimum distance between the drones while both are airborne.

    source env.sh && python tools/phase6_acceptance.py
    python tools/phase6_acceptance.py --scenario config/scenarios/base_lshape.yaml
Output: results/phase6/acceptance_<time>/ (summary.json, report.txt, gcs_summary.json,
mission_droneN.json, judge.json, paths.png, logs)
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
    """True paths of both drones (sim tool) and their status messages."""

    def __init__(self, drones, sim):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rs_interfaces.msg import DroneStatus
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("phase6_acceptance", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.lock = threading.Lock()
        self.path = {d: [] for d in drones}      # (t, x, y, z) true positions
        self.status = {d: None for d in drones}
        self._last = {d: -1.0 for d in drones}
        for d in drones:
            ns = sim["drones"][d]["ros_namespace"].rstrip("/")
            self.node.create_subscription(Odometry, f"/sim{ns}/odometry", lambda m, d=d: self.on_truth(d, m),
                                          qos_profile_sensor_data)
            self.node.create_subscription(DroneStatus, f"{ns}/status", lambda m, d=d: self.on_status(d, m), 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def on_truth(self, d, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self._last[d] >= 0.5:
            p = m.pose.pose.position
            with self.lock:
                self.path[d].append((t, p.x, p.y, p.z))
            self._last[d] = t

    def on_status(self, d, m):
        self.status[d] = m

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def min_separation(paths, drones, ground_z, airborne_above):
    """Smallest 3-D distance between the two drones over the times when both are more than
    airborne_above metres above the ground. Paths are sampled every 0.5 s of sim time."""
    a, b = (np.array(paths[d]) for d in drones[:2])
    if len(a) == 0 or len(b) == 0:
        return None, None
    best, at = None, None
    j = 0
    for row in a:
        while j + 1 < len(b) and abs(b[j + 1][0] - row[0]) <= abs(b[j][0] - row[0]):
            j += 1
        if abs(b[j][0] - row[0]) > 0.6:
            continue
        if row[3] - ground_z < airborne_above or b[j][3] - ground_z < airborne_above:
            continue
        d = float(np.linalg.norm(row[1:] - b[j][1:]))
        if best is None or d < best:
            best, at = d, float(row[0])
    return best, at


def plot(out, truth, gcs, paths, judge):
    fig, ax = plt.subplots(figsize=(8, 8.4))
    poly = np.array(truth["area"]["polygon"])
    ring = np.vstack([poly, poly[:1]])
    ax.plot(ring[:, 0], ring[:, 1], color="#4a7a3a", lw=1.5, label="search area")
    colours = {"drone1": "#1f77b4", "drone2": "#d95f02"}
    for n, pts in (gcs.get("areas") or {}).items():
        q = np.array(pts)
        ax.fill(q[:, 0], q[:, 1], color=colours.get(n, "grey"), alpha=0.12)
    g = np.vstack([truth["launch"]["corners"], truth["launch"]["corners"][:1]])
    ax.fill(g[:, 0], g[:, 1], color="#333333")
    for n, pts in paths.items():
        if pts:
            q = np.array(pts)
            ax.plot(q[:, 1], q[:, 2], lw=0.9, color=colours.get(n, "grey"), label=f"{n} path")
    marker = {"standing": "^", "sitting": "s", "lying": "o"}
    for p in truth["people"]:
        ax.scatter(p["x"], p["y"], marker=marker[p["pose"]], s=40, color="#c0392b", zorder=5)
    for k in judge.get("kits", []) if isinstance(judge.get("kits"), list) else []:
        pass
    ax.set(aspect="equal", xlabel="east (m)", ylabel="north (m)", title="Phase 6: two drones")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=3, frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(out / "paths.png", dpi=110)
    plt.close(fig)


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("source env.sh first")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", help="override the scenario in config/tests/phase6.yaml")
    ap.add_argument("--gui", action="store_true", help="open the Gazebo window too (needs a desktop)")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase6.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    mission_cfg = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    drones = cfg["drones"]
    scenario = ROOT / (args.scenario or cfg["scenario"])
    out = ROOT / "results/phase6" / f"acceptance_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    log(f"Phase 6 acceptance: {', '.join(drones)}, {scenario.name} -> {out}")
    gui = args.gui and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    procs = sim_gazebo.start(drones, out, gui=gui, scenario=scenario)
    truth = json.load(open(out / "truth.json"))
    kml = out / "area.kml"
    shutil.copy(ROOT / "generated/worlds" / truth["scenario"] / "area.kml", kml)

    def spawn(name, cmd):
        return subprocess.Popen(cmd, stdout=open(out / f"{name}.log", "w"), stderr=subprocess.STDOUT,
                                start_new_session=True)

    def stop(p, sig=signal.SIGINT, wait=20):
        if p is not None and p.poll() is None:
            os.killpg(p.pid, sig)
            try:
                p.wait(wait)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)

    la = spawn("ros_launch", ["ros2", "launch", "rs_bringup", "sim_swarm.launch.py", f"drones:={','.join(drones)}",
                              f"truth_file:={out / 'truth.json'}", f"scenario_file:={scenario}", f"out_dir:={out}"])
    ros = Listener(drones, sim)
    missions, gcs = {}, None
    ros_args = ["--ros-args", "-p", "use_sim_time:=true"]
    try:
        time.sleep(5)
        gcs = spawn("gcs", ["ros2", "run", "rs_gcs", "gcs", *ros_args, "-p", f"area_file:={kml}",
                            "-p", f"out_dir:={out}", "-p", f"drones:=[{','.join(drones)}]"])
        for d in drones:
            missions[d] = spawn(f"mission_{d}", ["ros2", "run", "rs_drone", "mission", *ros_args,
                                                 "-r", f"__node:=mission_{d}", "-p", f"drone:={d}",
                                                 "-p", "gcs:=true", "-p", f"out_dir:={out}"])
        # START once both drones report where they stand (MAVROS up, EKF origin known).
        end = time.time() + 300
        while time.time() < end and not all(
                ros.status[d] is not None and math.isfinite(ros.status[d].lat) for d in drones):
            time.sleep(1)
        log("both drones report a position; operator: START")
        subprocess.run(["ros2", "run", "rs_gcs", "operator", "start"], check=False, capture_output=True, timeout=60)
        last = {}
        while any(m.poll() is None for m in missions.values()):
            if time.time() - t_start > cfg["wall_timeout_s"]:
                log("wall-clock timeout: stopping")
                break
            for d in drones:
                s = ros.status[d]
                if s is not None and (s.task, s.detail) != last.get(d):
                    last[d] = (s.task, s.detail)
                    log(f"{d}: {s.task:8s} {s.detail}  (kits {s.kits_left}, lines {s.lines_done}/{s.lines_total}, "
                        f"served {s.targets_served}, {s.mode})")
            time.sleep(1.0)
        time.sleep(5)
    finally:
        for m in missions.values():
            stop(m)
        stop(gcs)                                    # writes gcs_summary.json on SIGINT
        stop(la, wait=30)
        paths = {d: list(ros.path[d]) for d in drones}
        ros.close()
        sim_gazebo.stop(procs)

    mj = {d: (json.load(open(out / f"mission_{d}.json")) if (out / f"mission_{d}.json").exists() else {}) for d in drones}
    judge = json.load(open(out / "judge.json")) if (out / "judge.json").exists() else {}
    gsum = json.load(open(out / "gcs_summary.json")) if (out / "gcs_summary.json").exists() else {}
    people = truth["people"]
    match = float(cfg["target_match_m"])
    found, false_people = {}, []
    for gid, g in (gsum.get("people") or {}).items():
        d, pid = min((math.hypot(p["x"] - g["xy"][0], p["y"] - g["xy"][1]), p["id"]) for p in people)
        (found.setdefault(pid, []).append(gid) if d <= match else false_people.append(gid))
    dup = {p: v for p, v in found.items() if len(v) > 1}
    ground = truth["drones"][drones[0]]["z"]
    sep, sep_t = min_separation(paths, drones, ground, float(cfg["airborne_above_m"]))
    min_sep = float(mission_cfg["coordination"]["min_separation_m"])
    checks = {
        "both mission nodes finished without error": all(m.get("ok") for m in mj.values()),
        "GCS found every person (within the match distance)": len(found) == len(people),
        "each person counted once at the GCS": not dup,
        "no false people at the GCS (zero-noise oracle)": not false_people,
        f"all {len(people)} people served within {judge.get('accuracy_m')} m": judge.get("people_served") == len(people),
        "no kit wasted": judge.get("kits_wasted", 1) == 0,
        f"drones never closer than {min_sep} m while both airborne": sep is not None and sep >= min_sep,
    }
    passed = all(checks.values())
    summary = {"passed": passed, "scenario": scenario.name, "checks": checks,
               "min_separation_m": None if sep is None else round(sep, 2), "min_separation_at_s": sep_t,
               "people_found": len(found), "false_people": false_people, "duplicates": dup,
               "areas_ha": gsum.get("areas_ha"), "alt_m": gsum.get("alt_m"),
               "judge": {k: v for k, v in judge.items() if k not in ("people", "kits")},
               "per_drone": {d: {"ok": mj[d].get("ok"), "error": mj[d].get("error"), "flown_m": mj[d].get("flown_m"),
                                 "t_takeoff": mj[d].get("t_takeoff"), "t_search_done": mj[d].get("t_search_done"),
                                 "kits_left": mj[d].get("kits_left")} for d in drones}}
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    plot(out, truth, gsum, paths, judge)
    j = summary["judge"]
    log(f"areas {summary['areas_ha']} ha at {summary['alt_m']} m; people found {len(found)}/{len(people)}")
    log(f"judge: served {j.get('people_served')}/{len(people)}, delivery error {j.get('delivery_error_m')}, "
        f"wasted {j.get('kits_wasted')}, reloads {j.get('reloads')}, mission time {j.get('mission_time_s')} s "
        f"(cap {j.get('time_cap_s')}, target {j.get('time_target_s')})")
    log(f"min distance between the drones while both airborne: {summary['min_separation_m']} m"
        + (f" at t={sep_t:.0f} s" if sep_t else ""))
    for d in drones:
        if mj[d].get("error"):
            log(f"{d} error: {mj[d]['error']}")
    log(f"\n{'criterion':66} result")
    for k, v in checks.items():
        log(f"{k:66} {'PASS' if v else 'FAIL'}")
    left_over = subprocess.run(["pgrep", "-af", r"^(\S*/)?(arducopter|mavros_node|parameter_bridge|detector|kit_manager|judge|gcs|mission) |^gz sim"],
                               capture_output=True, text=True).stdout.strip()
    log(f"processes left: {left_over or 'none'}")
    log(f"RESULT: {'PASS' if passed else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
