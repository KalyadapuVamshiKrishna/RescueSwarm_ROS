#!/usr/bin/env python3
"""Safety layer check (docs/SAFETY.md): two drones + GCS on one mission, with one fault
injected. Settings: config/tests/safety.yaml.

    source env.sh && python tools/safety_check.py --case link
    python tools/safety_check.py --case battery

link     the GCS radio link to one drone is cut (sim-only GCS fault hook) as it starts
         descending to a person. Expected: it notices after coordination.gcs_lost_s, stops,
         climbs to its own layer, releases nothing, holds; carries on when the link is back;
         the mission still serves everyone.
battery  one drone's simulated battery drops below battery.low_voltage_v as it starts
         descending to a person. Expected: ArduPilot's failsafe RTL takes it home on its own
         layer (RTL_ALT_M), rs_drone keeps its hands off, the GCS holds the launch pad for it
         and clears nobody else until it has landed. Then the operator recalls the other
         drone (drone-loss handling is Phase 6 step 5, not built yet).

Output: results/safety/<case>_<time>/ (summary.json, report.txt, logs, paths.png)
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_gazebo  # noqa: E402
from drone_model import ROOT  # noqa: E402
from phase6_acceptance import Listener, min_separation, plot  # noqa: E402


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Mav:
    """A pymavlink connection to one SITL's spare port (gcs_tcp_port): sim tool only."""

    def __init__(self, port):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", source_system=251)
        self.m.wait_heartbeat(timeout=30)

    def get(self, name, timeout=10):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
        end = time.time() + timeout
        while time.time() < end:
            r = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if r is not None and r.param_id.rstrip("\x00") == name:
                return float(r.param_value)
        return None

    def set(self, name, value):
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), float(value),
                                  self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        return self.get(name)


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("source env.sh first")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", choices=["link", "battery"], required=True)
    ap.add_argument("--gui", action="store_true")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(ROOT / "config/tests/safety.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    mc = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    co = mc["coordination"]
    drones = cfg["drones"]
    case = cfg[args.case]
    victim = case["drone"]
    other = [d for d in drones if d != victim][0]
    layer = {d: float(mc["search"]["altitude_m"]) + i * float(co["search_altitude_stagger_m"])
             for i, d in enumerate(sim["drones"])}
    scenario = ROOT / cfg["scenario"]
    out = ROOT / "results/safety" / f"{args.case}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t0 = time.time()

    def log(msg):
        line = f"[{time.time() - t0:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    log(f"safety check '{args.case}' on {victim}: {case} -> {out}")
    procs = sim_gazebo.start(drones, out, gui=args.gui and bool(os.environ.get("DISPLAY")), scenario=scenario)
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
    from std_msgs.msg import String
    fault_pub = ros.node.create_publisher(String, "/sim/faults/gcs_link", 10)
    ros_args = ["--ros-args", "-p", "use_sim_time:=true"]
    missions, gcs = {}, None
    ev = {"tasks": {d: [] for d in drones}, "modes": {d: [] for d in drones}, "inject_t": None,
          "rtl_param": {}, "recall_sent": False}
    try:
        time.sleep(5)
        gcs = spawn("gcs", ["ros2", "run", "rs_gcs", "gcs", *ros_args, "-p", f"area_file:={kml}", "-p", f"out_dir:={out}",
                            "-p", f"drones:=[{','.join(drones)}]", "-p", "sim_faults:=true"])
        for d in drones:
            missions[d] = spawn(f"mission_{d}", ["ros2", "run", "rs_drone", "mission", *ros_args, "-r",
                                                 f"__node:=mission_{d}", "-p", f"drone:={d}", "-p", "gcs:=true",
                                                 "-p", f"out_dir:={out}"])
        end = time.time() + 300
        while time.time() < end and not all(ros.status[d] is not None and math.isfinite(ros.status[d].lat)
                                            for d in drones):
            time.sleep(1)
        log("both drones report a position; operator: START")
        subprocess.run(["ros2", "run", "rs_gcs", "operator", "start"], check=False, capture_output=True, timeout=60)
        last = {}
        while any(m.poll() is None for m in missions.values()):
            if time.time() - t0 > cfg["wall_timeout_s"]:
                log("wall-clock timeout: stopping")
                break
            for d in drones:
                s = ros.status[d]
                if s is None:
                    continue
                t = stamp(s)
                if (s.task, s.detail) != last.get(d):
                    last[d] = (s.task, s.detail)
                    ev["tasks"][d].append((t, s.task, s.detail))
                    log(f"{d}: {s.task:8s} {s.detail}  (kits {s.kits_left}, lines {s.lines_done}/{s.lines_total}, "
                        f"served {s.targets_served}, {s.mode}, {s.height_agl_m:.0f} m)")
                if not ev["modes"][d] or ev["modes"][d][-1][1] != (s.mode, s.armed):
                    ev["modes"][d].append((t, (s.mode, s.armed)))
            s = ros.status[victim]
            if ev["inject_t"] is None and s is not None and s.task == case["at_task"]:
                ev["inject_t"] = stamp(s)
                if args.case == "link":
                    fault_pub.publish(String(data=f"{victim} {case['cut_s']}"))
                    log(f"INJECT: GCS link to {victim} cut for {case['cut_s']} s (sim) at t={ev['inject_t']:.1f}")
                else:
                    mav = Mav(sim["drones"][victim]["gcs_tcp_port"])
                    ev["rtl_param"][victim] = mav.get("RTL_ALT_M")
                    v = mav.set("SIM_BATT_VOLTAGE", case["sim_batt_voltage"])
                    log(f"INJECT: {victim} SIM_BATT_VOLTAGE -> {v} V at t={ev['inject_t']:.1f} "
                        f"(RTL_ALT_M on the autopilot: {ev['rtl_param'][victim]})")
            if args.case == "battery" and ev["inject_t"] is not None and not ev["recall_sent"] and s is not None \
                    and not s.armed and s.task == "override":
                log(f"{victim} landed under autopilot control; operator: RECALL")
                r = subprocess.run(["ros2", "run", "rs_gcs", "operator", "recall"], check=False, capture_output=True,
                                   text=True, timeout=60)
                log(f"operator CLI: {(r.stdout + r.stderr).strip()[-200:]} (exit {r.returncode})")
                ev["recall_sent"] = True
            time.sleep(1.0)
        time.sleep(5)
        try:
            for d in drones:
                if d not in ev["rtl_param"]:
                    ev["rtl_param"][d] = Mav(sim["drones"][d]["gcs_tcp_port"]).get("RTL_ALT_M")
        except Exception as e:  # noqa: BLE001 - a read-back problem must not hide the results
            log(f"RTL_ALT_M read-back failed: {e}")
    finally:
        for m in missions.values():
            stop(m)
        stop(gcs)
        stop(la, wait=30)
        paths = {d: list(ros.path[d]) for d in drones}
        ros.close()
        sim_gazebo.stop(procs)

    mj = {d: (json.load(open(out / f"mission_{d}.json")) if (out / f"mission_{d}.json").exists() else {}) for d in drones}
    judge = json.load(open(out / "judge.json")) if (out / "judge.json").exists() else {}
    gsum = json.load(open(out / "gcs_summary.json")) if (out / "gcs_summary.json").exists() else {}
    ground = truth["drones"][drones[0]]["z"]
    sep, sep_t = min_separation(paths, drones, ground, float(cfg["airborne_above_m"]))
    min_sep = float(co["min_separation_m"])
    ti = ev["inject_t"]
    vt = ev["tasks"][victim]
    vlog = mj.get(victim, {}).get("log", [])
    path_v = np.array(paths[victim]) if paths[victim] else np.zeros((0, 4))
    tol = float(case.get("layer_tolerance_m", 5))
    checks = {"fault injected": ti is not None}
    if args.case == "link" and ti is not None:
        cut_end = ti + float(case["cut_s"])
        lost = [t for t, task, _ in vt if task == "gcs lost" and t >= ti]
        win = path_v[(path_v[:, 0] >= ti) & (path_v[:, 0] <= cut_end)] if len(path_v) else path_v
        top = float(win[:, 3].max() - ground) if len(win) else float("nan")
        released = [r for r in vlog if "released kit" in r["msg"] and ti <= r["t"] <= cut_end]
        back = [r for r in vlog if "GCS link back" in r["msg"]]
        checks.update({
            f"{victim} noticed within gcs_lost_s + 5 s ({co['gcs_lost_s'] + 5} s)":
                bool(lost) and lost[0] - ti <= co["gcs_lost_s"] + 5,
            f"{victim} climbed to its layer ({layer[victim]:.0f} m, -{tol:g}) while cut (top {top:.1f} m)":
                top >= layer[victim] - tol,
            f"{victim} released nothing while cut": not released,
            f"{victim} carried on after the link came back": bool(back),
            "both mission nodes finished without error": all(m.get("ok") for m in mj.values()),
            f"all {len(truth['people'])} people served within {judge.get('accuracy_m')} m":
                judge.get("people_served") == len(truth["people"]),
            "no kit wasted": judge.get("kits_wasted", 1) == 0,
        })
    elif args.case == "battery" and ti is not None:
        modes = ev["modes"][victim]
        rtl = [t for t, (mode, armed) in modes if mode == "RTL" and t >= ti]
        t_rtl = rtl[0] if rtl else None
        landed = [t for t, (mode, armed) in modes if not armed and t >= ti]
        t_land = landed[0] if landed else None
        guided_again = [t for t, (mode, armed) in modes if t_rtl and t > t_rtl and armed and mode == "GUIDED"]
        home = np.array(truth["drones"][victim]["xy"]) if "xy" in truth["drones"][victim] else \
            np.array([truth["drones"][victim]["x"], truth["drones"][victim]["y"]])
        low_far = []
        if t_rtl is not None and len(path_v):
            seg = path_v[(path_v[:, 0] >= t_rtl) & (path_v[:, 0] <= (t_land or 1e18))]
            start_xy = seg[0, 1:3] if len(seg) else None
            for row in seg:
                moved = np.linalg.norm(row[1:3] - start_xy) > 10.0         # past the vertical climb
                near_pad = np.linalg.norm(row[1:3] - home) < float(co["pad_zone_radius_m"])
                if moved and not near_pad and row[3] - ground < layer[victim] - tol:
                    low_far.append((round(float(row[0]), 1), round(float(row[3] - ground), 1)))
        events = gsum.get("events", [])
        held = [t for t, x in events if f"launch pad held for {victim}" in x]
        freed = [t for t, x in events if "launch pad no longer held" in x]
        h0 = held[0] if held else None
        h1 = next((t for t in freed if h0 is not None and t >= h0), 1e18)
        cleared_other = [t for t, x in events if f"launch pad cleared for {other}" in x and h0 is not None
                         and h0 <= t < h1]
        checks.update({
            f"{victim} RTL_ALT_M on the autopilot = its layer {layer[victim]:.0f} m":
                ev["rtl_param"].get(victim) is not None and abs(ev["rtl_param"][victim] - layer[victim]) < 0.5,
            f"{other} RTL_ALT_M on the autopilot = its layer {layer[other]:.0f} m":
                ev["rtl_param"].get(other) is not None and abs(ev["rtl_param"][other] - layer[other]) < 0.5,
            f"ArduPilot failsafe switched {victim} to RTL within 30 s": t_rtl is not None and t_rtl - ti <= 30,
            f"rs_drone on {victim} kept its hands off (task override, never GUIDED again)":
                any(task == "override" for _, task, _ in vt) and not guided_again,
            f"{victim} flew home on its layer (no point below {layer[victim] - tol:.0f} m away from the pad)":
                t_rtl is not None and not low_far,
            f"GCS held the launch pad for {victim}": h0 is not None,
            f"GCS cleared nobody else for the pad while {victim} was under autopilot control": not cleared_other,
            f"{victim} landed": t_land is not None,
            "the GCS received the operator's RECALL": any("operator: RECALL" in x for _, x in events),
            f"after RECALL, {other} landed and its mission node finished OK": bool(mj.get(other, {}).get("ok")),
        })
        if low_far:
            log(f"{victim} below its layer away from the pad at (t, height): {low_far[:10]}")
    checks[f"drones never closer than {min_sep} m while both airborne"] = sep is not None and sep >= min_sep
    passed = all(checks.values())
    summary = {"case": args.case, "passed": passed, "checks": checks, "inject_t": ti,
               "min_separation_m": None if sep is None else round(sep, 2), "min_separation_at_s": sep_t,
               "rtl_alt_m": ev["rtl_param"], "judge": {k: v for k, v in judge.items() if k not in ("people", "kits")},
               "per_drone": {d: {"ok": mj[d].get("ok"), "error": mj[d].get("error")} for d in drones}}
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    plot(out, truth, gsum, paths, judge)
    j = summary["judge"]
    log(f"judge: served {j.get('people_served')}/{len(truth['people'])}, error {j.get('delivery_error_m')}, "
        f"wasted {j.get('kits_wasted')}, mission time {j.get('mission_time_s')} s")
    log(f"min distance between the drones while both airborne: {summary['min_separation_m']} m")
    for t, x in gsum.get("events", []):
        if any(k in x for k in ("link", "pad held", "no longer held", "autopilot", "withdrawn", "SIM FAULT", "SEPARATION")):
            log(f"  GCS t={t}: {x}")
    log(f"\n{'criterion':86} result")
    for k, v in checks.items():
        log(f"{k:86} {'PASS' if v else 'FAIL'}")
    left = subprocess.run(["pgrep", "-af", r"^(\S*/)?(arducopter|mavros_node|parameter_bridge|detector|kit_manager|judge|gcs|mission) |^gz sim"],
                          capture_output=True, text=True).stdout.strip()
    log(f"processes left: {left or 'none'}")
    log(f"RESULT: {'PASS' if passed else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
