#!/usr/bin/env python3
"""Phase 4 acceptance test, oracle mode (SIM_SPEC Section 5, Phase 4 "Done when"):
"in oracle mode with zero noise at 30 m, geotag error is under 0.3 m".

1. Generates the scenario world with the drone on its launch grid and starts
   Gazebo + SITL (tools/sim_gazebo.py), then the ROS side: bridge, MAVROS and
   rs_detector in oracle mode (rs_bringup sim_drone.launch.py).
2. Flies a scripted pass with pymavlink on the drone's test port (this tool
   plays the pilot): take off to 30 m, fly over the first N people (nearest
   first) at ArduPilot's waypoint speed, hold over each, return to launch and land.
3. Listens to /<drone>/detections. Each geotag is matched to the nearest true
   person; error = distance on the ground. Frames are labelled "hold" or
   "moving" from the drone's true speed at the frame time.
4. Saves camera frames with the oracle's pixels drawn on them, to check the
   projection lands on the rendered people.

Ground truth (truth.json, /sim/<ns>/odometry) is read here because this is a
sim tool. The detector's geotags use only MAVROS + camera_info.

    source env.sh && python tools/phase4_acceptance.py
Output: results/phase4/acceptance_<time>/ (summary.json, report.txt,
detections.json, geotag_errors.png, frames/*.png, logs)
"""
import json
import math
import os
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
from pymavlink import mavutil  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geo  # noqa: E402
import sim_gazebo  # noqa: E402
from drone_model import ROOT  # noqa: E402
from mav_flight import Flight  # noqa: E402

MATCH_RADIUS_M = 3.0      # a geotag farther than this from every person counts as unmatched
HOLD_SPEED_MS = 0.3       # true speed below this = hovering ("hold" frames)
ARRIVE_RADIUS_M = 0.5     # leg ends when the EKF position is this close to the target


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


class Listener:
    """ROS side of the test: detections, true pose, and camera frames on demand."""

    def __init__(self, ns):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rs_interfaces.msg import DetectionArray
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("phase4_acceptance", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.ns = ns
        self.lock = threading.Lock()
        self.dets, self.truth, self.frames_by_stamp, self.ekf_t = [], [], {}, []
        self.want_image = None
        self.node.create_subscription(DetectionArray, f"{ns}/detections", self.on_det, 50)
        self.node.create_subscription(Odometry, f"/sim{ns}/odometry", self.on_truth, qos_profile_sensor_data)
        from geometry_msgs.msg import PoseStamped
        self.node.create_subscription(PoseStamped, f"{ns}/mavros/local_position/pose",
                                      lambda m: self.ekf_t.append(stamp_s(m.header.stamp)), qos_profile_sensor_data)
        self.thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.thread.start()

    def on_det(self, m):
        with self.lock:
            self.dets.append(m)
            self.frames_by_stamp[stamp_s(m.header.stamp)] = m

    def on_truth(self, m):
        p = m.pose.pose.position
        with self.lock:
            self.truth.append((stamp_s(m.header.stamp), p.x, p.y, p.z))

    def grab_image(self, timeout=10.0):
        """One camera frame (subscribed only for the moment: images are 6 MB)."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        got = {}
        sub = self.node.create_subscription(Image, f"{self.ns}/camera/image_raw",
                                            lambda m: got.setdefault("m", m), qos_profile_sensor_data)
        end = time.time() + timeout
        while "m" not in got and time.time() < end:
            time.sleep(0.05)
        self.node.destroy_subscription(sub)
        return got.get("m")

    def speed_at(self, t):
        with self.lock:
            tr = list(self.truth)
        ts = np.array([r[0] for r in tr])
        i = int(np.searchsorted(ts, t))
        if i <= 0 or i >= len(tr):
            return None
        a, b = tr[max(i - 5, 0)], tr[min(i + 5, len(tr) - 1)]
        return math.hypot(b[1] - a[1], b[2] - a[2]) / max(b[0] - a[0], 1e-6)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def save_overlay(img, det, path, crop_px=160):
    """Frame with the oracle's pixels circled, plus a strip of zoomed crops."""
    import cv2
    a = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, -1)[:, :, :3]
    bgr = cv2.cvtColor(a, cv2.COLOR_RGB2BGR).copy()
    crops = []
    for d in det.detections:
        u, v = int(round(d.u)), int(round(d.v))
        x0, y0 = max(u - crop_px // 2, 0), max(v - crop_px // 2, 0)
        c = bgr[y0:y0 + crop_px, x0:x0 + crop_px].copy()
        c = cv2.resize(c, (crop_px * 2, crop_px * 2), interpolation=cv2.INTER_NEAREST)
        cv2.drawMarker(c, ((u - x0) * 2, (v - y0) * 2), (0, 0, 255), cv2.MARKER_CROSS, 30, 2)
        crops.append(c)
    for d in det.detections:
        cv2.circle(bgr, (int(round(d.u)), int(round(d.v))), 40, (0, 0, 255), 3)
    cv2.drawMarker(bgr, (img.width // 2, img.height // 2), (255, 255, 255), cv2.MARKER_CROSS, 40, 1)
    cv2.imwrite(str(path), bgr)
    if crops:
        cv2.imwrite(str(path.with_name(path.stem + "_zoom.png")), np.hstack(crops))


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase4.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    drone, alt = cfg["drone"], float(cfg["alt_m"])
    dcfg = sim["drones"][drone]
    ns = dcfg["ros_namespace"].rstrip("/")
    tmo = cfg["timeouts"]
    scenario = ROOT / cfg["scenario"]
    out = ROOT / "results" / "phase4" / time.strftime("acceptance_%Y%m%d_%H%M%S")
    (out / "frames").mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    log(f"Phase 4 acceptance (oracle, zero noise), {drone}, {scenario.name}, {alt} m -> {out}")
    procs = sim_gazebo.start(drone, out, scenario=scenario)
    truth = json.load(open(out / "truth.json"))
    origin = truth["origin"]
    la = subprocess.Popen(["ros2", "launch", "rs_bringup", "sim_drone.launch.py", f"drone:={drone}", "mode:=oracle",
                           f"truth_file:={out / 'truth.json'}", f"scenario_file:={scenario}", f"out_dir:={out}"],
                          stdout=open(out / "ros_launch.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    ros = Listener(ns)
    summary = {"passed": False}
    visits = []
    t_air = None
    try:
        f = Flight(f"tcp:127.0.0.1:{dcfg['gcs_tcp_port']}", int(sim["mavros"]["stream_rate_hz"]), log)
        f.wait(lambda: "LOCAL_POSITION_NED" in f.last and f.rel_alt() is not None, tmo["ready_s"], "EKF position")
        f.wait(lambda: len(ros.dets) > 0, tmo["ready_s"], "first DetectionArray from rs_detector")
        log("detector publishing; taking off")
        f.takeoff(alt, tmo["ready_s"], tmo["takeoff_s"], log)
        t_air = ros.ekf_t[-1] if ros.ekf_t else 0.0  # sim time at the start of the pass

        # People to fly over: nearest first from the launch spot (true positions; test tool only).
        here = np.array([truth["drones"][drone]["x"], truth["drones"][drone]["y"]])
        left = list(truth["people"])
        for _ in range(int(cfg["people_to_visit"])):
            p = min(left, key=lambda q: np.hypot(q["x"] - here[0], q["y"] - here[1]))
            left.remove(p)
            log(f"leg to {p['id']} ({p['pose']}) at E {p['x']:.1f} N {p['y']:.1f}")
            f.goto_local(p["y"], p["x"], alt)
            end = time.time() + tmo["leg_s"]

            def dist():
                lp = f.last["LOCAL_POSITION_NED"]
                return math.hypot(lp.x - p["y"], lp.y - p["x"])
            while dist() > ARRIVE_RADIUS_M:
                if time.time() > end:
                    raise TimeoutError(f"did not reach {p['id']}")
                f.goto_local(p["y"], p["x"], alt)
                f.run_for(1.0, None)
            f.run_for(float(cfg["settle_s"]), None)
            t_hold0 = len(ros.dets)
            f.run_for(float(cfg["hold_s"]) / 2, None)
            img = ros.grab_image()
            f.run_for(float(cfg["hold_s"]) / 2, None)
            if img is not None:
                det = ros.frames_by_stamp.get(stamp_s(img.header.stamp))
                if det is not None:
                    save_overlay(img, det, out / "frames" / f"{p['id']}_{p['pose']}.png")
                    log(f"  frame saved: {len(det.detections)} detection(s) in view, camera {det.height_agl_m:.2f} m AGL")
                else:
                    log("  frame grabbed but no detection message with the same time")
            visits.append({"id": p["id"], "pose": p["pose"], "first_msg": t_hold0, "last_msg": len(ros.dets)})
            here = np.array([p["x"], p["y"]])

        # RTL: back to the launch grid, then land. (LAND lands where it is, and
        # the last hover is right above a person: on 2026-12-04 the drone
        # landed on a standing person and fell over.)
        log("RTL to the launch grid")
        f.m.set_mode("RTL")
        f.wait(lambda: not f.armed(), 300, "landed and disarmed at home")
        log("landed")
    finally:
        os.kill(la.pid, signal.SIGINT)
        try:
            la.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(la.pid, signal.SIGKILL)
        ros.close()
        sim_gazebo.stop(procs)

    # --- analysis ------------------------------------------------------------
    people_enu = {p["id"]: np.array([p["x"], p["y"]]) for p in truth["people"]}
    rows, unmatched = [], 0
    for i, m in enumerate(ros.dets):
        t = stamp_s(m.header.stamp)
        spd = ros.speed_at(t)
        for d in m.detections:
            e = np.array(geo.geo_to_enu(d.lat, d.lon, origin))
            pid = min(people_enu, key=lambda k: np.linalg.norm(people_enu[k] - e))
            err = float(np.linalg.norm(people_enu[pid] - e))
            if err > MATCH_RADIUS_M:
                unmatched += 1
                continue
            rows.append({"t": t, "msg": i, "person": pid, "err_m": err, "dx": float(e[0] - people_enu[pid][0]),
                         "dy": float(e[1] - people_enu[pid][1]), "height_agl_m": m.height_agl_m,
                         "tilt_deg": m.tilt_deg, "speed_ms": spd, "u": d.u, "v": d.v})
    json.dump({"rows": rows, "unmatched": unmatched}, open(out / "detections.json", "w"))
    err = np.array([r["err_m"] for r in rows])
    hold = np.array([r["err_m"] for r in rows if r["speed_ms"] is not None and r["speed_ms"] < HOLD_SPEED_MS])
    moving = np.array([r["err_m"] for r in rows if r["speed_ms"] is not None and r["speed_ms"] >= HOLD_SPEED_MS])
    heights = np.array([m.height_agl_m for v in visits for m in ros.dets[v["first_msg"]:v["last_msg"]]])
    seen = {v["id"]: sum(1 for r in rows if r["person"] == v["id"] and v["first_msg"] <= r["msg"] < v["last_msg"])
            for v in visits}
    et = np.array(ros.ekf_t)
    gaps = np.diff(et) if len(et) > 1 else np.array([0.0])
    gap_list = [{"sim_t": round(float(et[i]), 2), "gap_s": round(float(g), 3),
                 "phase": "before takeoff" if t_air is None or et[i] < t_air else "in flight"}
                for i, g in enumerate(gaps) if g > 0.15]
    sim_span = stamp_s(ros.dets[-1].header.stamp) - stamp_s(ros.dets[0].header.stamp) if ros.dets else 0
    fps = len(ros.dets) / sim_span if sim_span else 0

    def stats(a):
        return {"n": int(len(a)), "mean": float(a.mean()) if len(a) else None,
                "p95": float(np.percentile(a, 95)) if len(a) else None, "max": float(a.max()) if len(a) else None}

    lim = float(cfg["max_geotag_error_m"])
    checks = {
        f"geotag error < {lim} m, every detection (zero noise)": bool(len(err) and err.max() < lim),
        "every person flown over was detected while holding": bool(visits and all(n > 0 for n in seen.values())),
        "no geotag far from every person (zero false positives set)": unmatched == 0,
        f"camera at {alt:g} m +- 1 m while holding": bool(len(heights) and abs(np.median(heights) - alt) < 1.0),
    }
    summary = {"passed": all(checks.values()), "checks": checks, "all": stats(err), "hold": stats(hold),
               "moving": stats(moving), "unmatched": unmatched, "per_person_hold_detections": seen,
               "camera_height_median_m": float(np.median(heights)) if len(heights) else None,
               "mavros_pose_gap_s": {"median": float(np.median(gaps)), "max": float(gaps.max()),
                                     "over_0.15s": int((gaps > 0.15).sum()), "list": gap_list},
               "frames_processed": len(ros.dets), "frames_per_sim_s": round(fps, 1), "out": str(out)}
    json.dump(summary, open(out / "summary.json", "w"), indent=2)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6))
    if len(rows):
        for label, sel, col in (("holding", lambda r: r["speed_ms"] is not None and r["speed_ms"] < HOLD_SPEED_MS, "#1f6f8b"),
                                ("moving", lambda r: r["speed_ms"] is not None and r["speed_ms"] >= HOLD_SPEED_MS, "#e07a2f")):
            rr = [r for r in rows if sel(r)]
            a1.scatter([r["dx"] * 100 for r in rr], [r["dy"] * 100 for r in rr], s=6, alpha=0.5, color=col,
                       label=f"{label} ({len(rr)})")
        circ = np.linspace(0, 2 * np.pi, 100)
        a1.plot(lim * 100 * np.cos(circ), lim * 100 * np.sin(circ), color="#c0392b", lw=1, label=f"{lim} m limit")
        a1.set(aspect="equal", xlabel="east error (cm)", ylabel="north error (cm)", title="Geotag minus true position")
        a1.legend(frameon=False, fontsize=8)
        a2.hist([hold * 100, moving * 100], bins=40, stacked=True, color=["#1f6f8b", "#e07a2f"], label=["holding", "moving"])
        a2.axvline(lim * 100, color="#c0392b", lw=1)
        a2.set(xlabel="error (cm)", ylabel="detections", title="Geotag error, oracle zero noise, 30 m")
        a2.legend(frameon=False, fontsize=8)
        for a in (a1, a2):
            a.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "geotag_errors.png", dpi=110)

    log(f"frames processed {len(ros.dets)} ({fps:.1f} per sim second); detections matched {len(err)}, unmatched {unmatched}")
    for k in ("all", "hold", "moving"):
        s = summary[k]
        if s["n"]:
            log(f"geotag error {k:6s}: n {s['n']:5d}  mean {s['mean'] * 100:5.1f} cm  p95 {s['p95'] * 100:5.1f} cm  max {s['max'] * 100:5.1f} cm")
    log(f"detections per person while holding: {seen}")
    log(f"MAVROS pose gaps (as received by this test): median {np.median(gaps) * 1000:.0f} ms, max {gaps.max() * 1000:.0f} ms, "
        f"{int((gaps > 0.15).sum())} over 150 ms: {gap_list}")
    log(f"\n{'criterion':62} result")
    for k, v in checks.items():
        log(f"{k:62} {'PASS' if v else 'FAIL'}")
    # Anchored at the start of the command line, so this tool's own shell does not match.
    left_over = subprocess.run(["pgrep", "-af", r"^(\S*/)?(arducopter|mavros_node|parameter_bridge|detector) |^gz sim"],
                               capture_output=True, text=True).stdout.strip()
    log(f"processes left: {left_over or 'none'}")
    log(f"RESULT: {'PASS' if summary['passed'] else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if summary["passed"] else 1)


if __name__ == "__main__":
    main()
