#!/usr/bin/env python3
"""Check the GCS web page against a live two-drone sim (Phase 6), the way a browser uses it.

Starts Gazebo + two SITL, the ROS side, the GCS with its page, and both drones' mission
nodes. Then, over HTTP only: refuses a request from another page, loads the map (KML),
checks the video, presses START, watches the page's state, takes a screenshot of the real
page with headless Chrome, presses ABORT and then RECALL, and checks both drones obey.

    source env.sh && python tools/phase6_web_check.py
Output: results/phase6/webcheck_<time>/ (report.txt, page_*.png, state_*.json, video_*.jpg)
"""
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_gazebo  # noqa: E402
from drone_model import ROOT  # noqa: E402

HDR = {"X-Requested-With": "gcs-web"}


def http(base, path, data=None, headers=None, timeout=20):
    req = urllib.request.Request(base + path, data=data, headers=headers or {}, method="POST" if data is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("source env.sh first")
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase6.yaml"))
    drones, scenario = cfg["drones"], ROOT / cfg["scenario"]
    base = f"http://127.0.0.1:{sim['gcs_web']['port']}"
    out = ROOT / "results/phase6" / f"webcheck_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t0 = time.time()
    results = []

    def log(m):
        line = f"[{time.time() - t0:6.1f}s] {m}"
        print(line, flush=True)
        rep.write(line + "\n")

    def check(name, ok, extra=""):
        results.append((name, bool(ok)))
        log(f"{'PASS' if ok else 'FAIL'}  {name} {extra}")

    def state():
        code, body = http(base, "/state.json")
        return json.loads(body) if code == 200 else None

    def shot(name):
        subprocess.run(["google-chrome", "--headless=new", "--no-sandbox", "--disable-gpu", "--hide-scrollbars",
                        f"--screenshot={out / name}", "--window-size=1500,1000", "--virtual-time-budget=6000", base + "/"],
                       capture_output=True, timeout=90)

    def spawn(name, cmd):
        return subprocess.Popen(cmd, stdout=open(out / f"{name}.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)

    def stop(p, sig=signal.SIGINT, wait=20):
        if p is not None and p.poll() is None:
            os.killpg(p.pid, sig)
            try:
                p.wait(wait)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)

    log(f"web check: {', '.join(drones)}, {scenario.name} -> {out}")
    procs = sim_gazebo.start(drones, out, gui=False, scenario=scenario)
    truth = json.load(open(out / "truth.json"))
    kml = out / "area.kml"
    shutil.copy(ROOT / "generated/worlds" / truth["scenario"] / "area.kml", kml)
    la = spawn("ros_launch", ["ros2", "launch", "rs_bringup", "sim_swarm.launch.py", f"drones:={','.join(drones)}",
                              f"truth_file:={out / 'truth.json'}", f"scenario_file:={scenario}", f"out_dir:={out}"])
    gcs = missions = None
    missions = {}
    try:
        time.sleep(5)
        gcs = spawn("gcs", ["ros2", "launch", "rs_bringup", "gcs.launch.py", f"out_dir:={out}"])
        for d in drones:
            missions[d] = spawn(f"mission_{d}", ["ros2", "run", "rs_drone", "mission", "--ros-args", "-p", "use_sim_time:=true",
                                                 "-r", f"__node:=mission_{d}", "-p", f"drone:={d}", "-p", "gcs:=true",
                                                 "-p", f"out_dir:={out}"])
        end = time.time() + 120
        s = None
        while time.time() < end and s is None:
            time.sleep(2)
            try:
                s = state()
            except OSError:
                s = None
        check("the page's server answers", s is not None)
        code, body = http(base, "/")
        check("the page is served", code == 200 and b"RescueSwarm GCS" in body)
        end = time.time() + 300
        while time.time() < end and not all(state()["drones"][d]["online"] and state()["drones"][d]["xy"] for d in drones):
            time.sleep(2)
        s = state()
        check("both drones show as online with a position", all(s["drones"][d]["online"] and s["drones"][d]["xy"] for d in drones))
        check("heading and battery volts reach the page", all(s["drones"][d]["heading_deg"] is not None and
                                                            s["drones"][d]["battery_v"] is not None for d in drones),
              str({d: (s["drones"][d]["heading_deg"], s["drones"][d]["battery_v"]) for d in drones}))
        # guards
        code, _ = http(base, "/api/cmd", json.dumps({"cmd": "start"}).encode())
        check("POST without the custom header is refused", code == 403)
        code, _ = http(base, "/api/cmd", json.dumps({"cmd": "start"}).encode(), {**HDR, "Origin": "http://evil.example"})
        check("POST from another origin is refused", code == 403)
        code, _ = http(base, "/state.json", headers={"Host": "rebind.example"})
        check("unknown Host header is refused", code == 403)
        code, body = http(base, "/api/cmd", json.dumps({"cmd": "start"}).encode(), HDR)
        check("START without a map is refused with a reason", code == 400 and b"map" in body, body.decode()[:80])
        shot("page_1_before_map.png")
        # map
        code, body = http(base, "/api/area", kml.read_bytes(), HDR)
        check("the map (KML) loads", code == 200, body.decode()[:80])
        s = state()
        check("the page state has the area (10 ha)", s["area"] and abs(s["area_ha"] - 10) < 0.1)
        # video
        got = {}
        end = time.time() + 60
        while time.time() < end and len(got) < len(drones):
            for d in drones:
                code, body = http(base, f"/video/{d}.jpg")
                if code == 200 and body[:2] == b"\xff\xd8":
                    got[d] = body
            time.sleep(2)
        for d, b in got.items():
            (out / f"video_{d}.jpg").write_bytes(b)
        check("video frames from both drones", len(got) == len(drones), f"({', '.join(f'{d} {len(b)} bytes' for d, b in got.items())})")
        # start
        code, body = http(base, "/api/cmd", json.dumps({"cmd": "start"}).encode(), HDR)
        check("START is accepted", code == 200, body.decode()[:60])
        end = time.time() + 240
        while time.time() < end:
            s = state()
            if all(s["drones"][d]["task"] == "search" for d in drones) and any(s["drones"][d]["lines_done"] >= 1 for d in drones):
                break
            time.sleep(3)
        s = state()
        check("the area is split and both drones search", s["areas"] and all(s["drones"][d]["task"] == "search" for d in drones),
              str({d: s['drones'][d]['task'] for d in drones}))
        check("drone tracks reach the page", all(len(s["drones"][d]["trail"]) > 3 for d in drones))
        (out / "state_searching.json").write_text(json.dumps(s))
        shot("page_2_searching.png")
        code, _ = http(base, "/api/area", kml.read_bytes(), HDR)
        check("changing the map after START is refused", code == 400)
        # abort
        code, body = http(base, "/api/cmd", json.dumps({"cmd": "abort"}).encode(), HDR)
        check("ABORT is accepted", code == 200)
        end = time.time() + 60
        while time.time() < end and not all(state()["drones"][d]["task"] == "aborted" for d in drones):
            time.sleep(2)
        s = state()
        check("both drones hold after ABORT", all(s["drones"][d]["task"] == "aborted" and s["drones"][d]["armed"] for d in drones),
              str({d: (s['drones'][d]['task'], s['drones'][d]['armed']) for d in drones}))
        time.sleep(10)                              # a drone flying 10 m/s needs ~20 m to brake: let it settle
        s = state()
        p0 = {d: s["drones"][d]["xy"] for d in drones}
        time.sleep(8)
        s = state()
        drift = max(math.dist(p0[d], s["drones"][d]["xy"]) for d in drones)
        check("they stay put once settled (drift < 3 m in 8 s)", drift < 3.0, f"(max {drift:.1f} m)")
        shot("page_3_aborted.png")
        # recall
        code, _ = http(base, "/api/cmd", json.dumps({"cmd": "recall"}).encode(), HDR)
        check("RECALL is accepted", code == 200)
        end = time.time() + 600                     # they land one at a time over the shared pad
        while time.time() < end and not all(state()["drones"][d]["task"] == "done" for d in drones):
            time.sleep(3)
        s = state()
        check("both drones land after RECALL", all(s["drones"][d]["task"] == "done" and not s["drones"][d]["armed"] for d in drones),
              str({d: (s['drones'][d]['task'], s['drones'][d]['armed']) for d in drones}))
        (out / "state_final.json").write_text(json.dumps(s))
        shot("page_4_recalled.png")
    finally:
        for m in missions.values():
            stop(m)
        stop(gcs)
        stop(la, wait=30)
        sim_gazebo.stop(procs)
    left = subprocess.run(["pgrep", "-af", r"^(\S*/)?(arducopter|mavros_node|parameter_bridge|detector|kit_manager|judge|gcs|mission) |^gz sim"],
                          capture_output=True, text=True).stdout.strip()
    check("no process left", not left, left[:80])
    ok = all(r for _, r in results)
    log(f"RESULT: {'PASS' if ok else 'FAIL'} ({sum(r for _, r in results)}/{len(results)})  {out}")
    rep.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
