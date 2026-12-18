#!/usr/bin/env python3
"""One headless run of one scenario, start to finish (SIM_SPEC Phase 8, run_scenario.py).

    source env.sh && python runner/run_scenario.py config/scenarios/base_lshape.yaml
    python runner/run_scenario.py <scenario.yaml> --block 2 --out results/batch/x/run_07

1. Port block (--block, default 0 = the ports in config/sim.yaml): every process of this run
   gets its own SITL instances / ports (sim.yaml `batch`), ROS domain (localhost only) and
   Gazebo partition, so several runs can share the PC (runner/batch.py).
2. Gazebo + one SITL per drone (tools/sim_gazebo.py), the ROS side (sim_swarm.launch.py:
   bridge, MAVROS, detector with the scenario's detector settings, kit manager, judge), the
   GCS with the area KML, one mission node per drone, operator START.
3. Waits until every mission node has ended (the GCS recalls them when it is done) or
   limits.timeout_s of sim time / sim.yaml batch.wall_timeout_s has passed.
4. Stops everything and checks nothing of this run is left running.
5. Writes <out>/metrics.json (the spec's metric list) and <out>/summary.json (checks,
   PASS/FAIL), plus the logs, judge.json, gcs_summary.json, paths.png.

Number of drones: the scenario's drones.count (the first N names in config/sim.yaml).
Faults: only the detector settings (scenario `detector:`) exist yet. A scenario with any other
`faults:` entry is refused (exit 3) rather than run without its fault (Phase 7 builds them).
Pass = every mission node ended without error, every person served within the accuracy, no
kit wasted, the drones never closer than coordination.min_separation_m, plus the scenario's
optional `expect:` (e.g. coverage_min_pct).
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
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(HERE))

EXIT_FAIL, EXIT_REFUSED = 1, 3
SUPPORTED_FAULTS = set()          # Phase 7 adds wind, drone loss, GPS, link ...


def set_block_env(block, sim):
    """Environment for every process of this run (inherited by all children)."""
    os.environ["RS_PROJECT_ROOT"] = str(ROOT)
    os.environ["RS_PORT_BLOCK"] = str(block)
    if block > 0:
        b = sim["batch"]
        os.environ["ROS_DOMAIN_ID"] = str(int(b["ros_domain_base"]) + block)
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        os.environ["GZ_PARTITION"] = f"rs_block{block}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--block", type=int, default=0, help="port block (0 = sim.yaml ports; batch uses 1..max_parallel)")
    ap.add_argument("--out", type=Path, help="run folder (default results/runs/<id>_<time>)")
    ap.add_argument("--gui", action="store_true")
    args = ap.parse_args()
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    mc = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    dcfg = yaml.safe_load(open(ROOT / "config/drone.yaml"))
    scenario = args.scenario.resolve()
    sc = yaml.safe_load(open(scenario))
    out = (args.out or ROOT / "results/runs" / f"{sc['id']}_{time.strftime('%Y%m%d_%H%M%S')}").resolve()
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(scenario, out / "scenario.yaml")
    rep = open(out / "report.txt", "w")
    t0 = time.time()

    def log(msg):
        line = f"[{time.time() - t0:7.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")
        rep.flush()

    unsupported = sorted(set((sc.get("faults") or {}).keys()) - SUPPORTED_FAULTS)
    if unsupported:
        log(f"REFUSED: fault(s) {unsupported} are not built yet (Phase 7); not running without them")
        (out / "summary.json").write_text(json.dumps({"passed": False, "refused": f"unsupported faults {unsupported}",
                                                      "scenario": sc["id"]}, indent=1))
        sys.exit(EXIT_REFUSED)

    set_block_env(args.block, sim)
    import sim_gazebo  # noqa: E402  (after the environment is set)
    from metrics import Camera, coverage, detection_times, recall_precision  # noqa: E402
    from phase6_acceptance import Listener, min_separation, plot  # noqa: E402

    n = int((sc.get("drones") or {}).get("count", 2))
    drones = list(sim["drones"])[:n]
    if len(drones) < n:
        log(f"REFUSED: scenario wants {n} drones, config/sim.yaml has {len(sim['drones'])}")
        sys.exit(EXIT_REFUSED)
    sim_timeout = float((sc.get("limits") or {}).get("timeout_s", mc["rules"]["time_cap_s"]))
    wall_timeout = float(sim["batch"]["wall_timeout_s"])
    log(f"run {sc['id']} (seed {sc['seed']}), drones {drones}, block {args.block} "
        f"(ROS domain {os.environ.get('ROS_DOMAIN_ID', 'default')}), detector {sc.get('detector')} -> {out}")

    procs = sim_gazebo.start(drones, out, gui=args.gui and bool(os.environ.get("DISPLAY")), scenario=scenario)
    truth = json.load(open(out / "truth.json"))
    kml = out / "area.kml"
    shutil.copy(ROOT / "generated/worlds" / truth["scenario"] / "area.kml", kml)

    def spawn(name, cmd):
        return subprocess.Popen(cmd, stdout=open(out / f"{name}.log", "w"), stderr=subprocess.STDOUT,
                                start_new_session=True)

    def stop(p, sig=signal.SIGINT, wait=20):
        if p is not None and p.poll() is None:
            try:
                os.killpg(p.pid, sig)
                p.wait(wait)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    class PoseListener(Listener):
        """Also keeps the true attitude (for measured coverage) and status history."""

        def __init__(self, *a):
            self.pose = {d: [] for d in a[0]}
            self.hist = {d: [] for d in a[0]}
            self._lp = {d: -1.0 for d in a[0]}
            super().__init__(*a)

        def on_truth(self, d, m):
            super().on_truth(d, m)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t - self._lp[d] >= 0.5:
                p, q = m.pose.pose.position, m.pose.pose.orientation
                self.pose[d].append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                self._lp[d] = t

        def on_status(self, d, m):
            super().on_status(d, m)
            self.hist[d].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.mode, m.armed,
                                 m.battery_pct, m.task))

    la = spawn("ros_launch", ["ros2", "launch", "rs_bringup", "sim_swarm.launch.py", f"drones:={','.join(drones)}",
                              f"truth_file:={out / 'truth.json'}", f"scenario_file:={scenario}", f"out_dir:={out}"])
    ros = PoseListener(drones, sim)
    ros_args = ["--ros-args", "-p", "use_sim_time:=true"]
    missions, gcs, stop_reason = {}, None, None
    t_start_sim = None
    try:
        time.sleep(5)
        gcs = spawn("gcs", ["ros2", "run", "rs_gcs", "gcs", *ros_args, "-p", f"area_file:={kml}", "-p", f"out_dir:={out}",
                            "-p", f"drones:=[{','.join(drones)}]"])
        for d in drones:
            missions[d] = spawn(f"mission_{d}", ["ros2", "run", "rs_drone", "mission", *ros_args, "-r",
                                                 f"__node:=mission_{d}", "-p", f"drone:={d}", "-p", "gcs:=true",
                                                 "-p", f"out_dir:={out}"])
        end = time.time() + 300
        while time.time() < end and not all(ros.status[d] is not None and math.isfinite(ros.status[d].lat)
                                            for d in drones):
            time.sleep(1)
        if not all(ros.status[d] is not None for d in drones):
            stop_reason = "drones never reported a position (startup failed)"
        else:
            r = subprocess.run(["ros2", "run", "rs_gcs", "operator", "start"], capture_output=True, text=True, timeout=60)
            log(f"operator START: {(r.stdout + r.stderr).strip()[-120:]}")
        last = {}
        while stop_reason is None and any(m.poll() is None for m in missions.values()):
            if time.time() - t0 > wall_timeout:
                stop_reason = f"wall-clock timeout {wall_timeout:.0f} s"
                break
            sims = [ros.status[d].header.stamp.sec for d in drones if ros.status[d] is not None]
            if sims:
                t_start_sim = t_start_sim if t_start_sim is not None else min(sims)
                if max(sims) - t_start_sim > sim_timeout:
                    stop_reason = f"sim-time limit {sim_timeout:.0f} s (scenario limits.timeout_s)"
                    break
            for d in drones:
                s = ros.status[d]
                if s is not None and (s.task, s.kits_left, s.targets_served) != last.get(d):
                    last[d] = (s.task, s.kits_left, s.targets_served)
                    log(f"{d}: {s.task:8s} {s.detail[:70]}  (kits {s.kits_left}, served {s.targets_served}, {s.mode})")
            time.sleep(1.0)
        if stop_reason:
            log(f"STOPPING: {stop_reason}")
        time.sleep(5)
    finally:
        for m in missions.values():
            stop(m)
        stop(gcs)
        stop(la, wait=30)
        paths = {d: list(ros.path[d]) for d in drones}
        poses = {d: list(ros.pose[d]) for d in drones}
        hist = {d: list(ros.hist[d]) for d in drones}
        ros.close()
        sim_gazebo.stop(procs)

    # --- metrics -----------------------------------------------------------------------
    rd = lambda v, k=2: None if v is None or (isinstance(v, float) and not math.isfinite(v)) else round(v, k)  # noqa: E731
    mj = {d: (json.load(open(out / f"mission_{d}.json")) if (out / f"mission_{d}.json").exists() else {}) for d in drones}
    judge = json.load(open(out / "judge.json")) if (out / "judge.json").exists() else {}
    gsum = json.load(open(out / "gcs_summary.json")) if (out / "gcs_summary.json").exists() else {}
    people = truth["people"]
    match = float(mc["rules"]["delivery_accuracy_m"])
    ground = 0.0                                  # flat world: the ground plane is z = 0
    cov, _, _ = coverage(truth["area"]["polygon"], poses, Camera(dcfg, mc), ground)
    events = gsum.get("events", [])
    t_go = next((t for t, x in events if x.startswith("operator: START")), None)
    first = detection_times(events, people, match)
    t_all = (max(first.values()) - t_go) if len(first) == len(people) and t_go is not None else None
    found, false, recall, precision = recall_precision(gsum.get("people"), people, match)
    sep, sep_t = min_separation(paths, drones, truth["drones"][drones[0]]["z"], float(mc["coordination"]["airborne_above_m"]))
    batt, modes, failsafes = {}, {}, {}
    for d in drones:
        pct = [h[3] for h in hist[d] if h[3] is not None and h[3] >= 0]
        # SITL with Gazebo (JSON backend) gets no motor current: the simulated battery stays full
        # (found 2026-12-18). A reading that never moves is "not simulated", not "0 % used".
        batt[d] = rd(pct[0] - pct[-1], 1) if len(pct) >= 2 and pct[0] != pct[-1] else None
        seq, fs = [], []
        for t, mode, armed, _, task in hist[d]:
            if not seq or seq[-1][1] != mode:
                seq.append((round(t, 1), mode))
                # failsafe = the autopilot's own RTL / LAND / BRAKE, not our LAND at the end of a return
                if armed and (mode in ("RTL", "SMART_RTL", "BRAKE") or (mode == "LAND" and task != "return")):
                    fs.append((round(t, 1), mode, task))
        modes[d] = seq
        failsafes[d] = fs
    metrics = {
        "scenario": sc["id"], "seed": sc["seed"], "shape": truth["area"]["shape"], "drones": drones,
        "mission_time_s": judge.get("mission_time_s"),
        "search_coverage_pct": rd(cov),
        "time_all_detected_s": rd(t_all, 1),
        "delivery_error_m": judge.get("delivery_error_m"),
        "delivery_error_per_person_m": {p.get("id"): p.get("error_m") for p in judge.get("people", [])}
        if isinstance(judge.get("people"), list) else judge.get("people"),
        "people_served": judge.get("people_served"), "people_total": len(people),
        "kits_wasted": judge.get("kits_wasted"), "reloads": judge.get("reloads"),
        "min_separation_m": rd(sep), "min_separation_at_s": rd(sep_t, 1),
        "battery_used_pct": batt,           # null = not simulated (SITL + Gazebo: battery stays full)
        "distance_flown_m": {d: mj[d].get("flown_m") for d in drones},
        "mode_changes": modes, "failsafes": failsafes,
        "detector_recall": rd(recall, 3), "detector_precision": rd(precision, 3),
        "gcs_people": len(gsum.get("people") or {}), "gcs_false_people": false,
        "wall_time_s": round(time.time() - t0, 1), "stopped": stop_reason,
        "errors": {d: mj[d].get("error") for d in drones if mj[d].get("error")},
    }
    (out / "metrics.json").write_text(json.dumps(metrics, indent=1))
    min_sep = float(mc["coordination"]["min_separation_m"])
    expect = sc.get("expect") or {}
    checks = {
        "run finished on its own (no timeout)": stop_reason is None,
        "every mission node ended without error": all(m.get("ok") for m in mj.values()) and len(mj) == len(drones),
        f"all {len(people)} people served within {match} m": judge.get("people_served") == len(people),
        "no kit wasted": judge.get("kits_wasted", 1) == 0,
        f"drones never closer than {min_sep:g} m while airborne": len(drones) < 2 or (sep is not None and sep >= min_sep),
    }
    if "coverage_min_pct" in expect:
        checks[f"search coverage >= {expect['coverage_min_pct']} %"] = cov >= float(expect["coverage_min_pct"])
    passed = all(checks.values())
    (out / "summary.json").write_text(json.dumps({"passed": passed, "scenario": sc["id"], "checks": checks}, indent=1))
    try:
        plot(out, truth, gsum, paths, judge)
    except Exception as e:  # noqa: BLE001 - a plot problem must not hide the result
        log(f"plot failed: {e}")
    log(f"metrics: served {metrics['people_served']}/{len(people)}, error {metrics['delivery_error_m']}, wasted "
        f"{metrics['kits_wasted']}, mission {metrics['mission_time_s']} s, coverage {metrics['search_coverage_pct']} %, "
        f"all found at {metrics['time_all_detected_s']} s, recall {metrics['detector_recall']}, precision "
        f"{metrics['detector_precision']}, min sep {metrics['min_separation_m']} m")
    for k, v in checks.items():
        log(f"  {'PASS' if v else 'FAIL'}  {k}")
    left = subprocess.run(["pgrep", "-af", "--", f"-I {drones_instances(sim, drones, args.block)}"], capture_output=True,
                          text=True).stdout.strip()
    log(f"SITL left from this run: {left or 'none'}")
    log(f"RESULT: {'PASS' if passed else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if passed else EXIT_FAIL)


def drones_instances(sim, drones, block):
    """Regex fragment matching this run's SITL instance numbers (for the leftover check)."""
    per = int(sim["batch"]["instances_per_block"])
    return "(" + "|".join(str(sim["drones"][d]["sitl_instance"] + block * per) for d in drones) + ")$"


if __name__ == "__main__":
    main()
