#!/usr/bin/env python3
"""GCS demo mode: the real GCS page and the real coordinator, with a pretend fleet.

No Gazebo, no SITL, no ROS traffic: N simple pretend drones (take off one at a time over
the shared pad, search their piece of the area, find people, deliver, return and land)
talk to the same Coordinator the GCS uses in flight, and the page is the real one. For
trying the page with any number of drones, operator training and screenshots. The
pretend drones are crude (straight lines, constant speeds): nothing here is a flight test.

    source env.sh
    python tools/gcs_demo.py --drones 4            # then open http://127.0.0.1:8781/
    python tools/gcs_demo.py --drones 3 --auto --screenshot /tmp/gcs.png --at 120

--auto loads the demo area and presses START itself; --speed runs pretend time faster.
"""
import argparse
import math
import random
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/rs_gcs"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/rs_detector"))
from rs_gcs import gcs_node  # noqa: E402
from rs_gcs.coordinator import COMMAND_ABORT, COMMAND_RECALL, Coordinator  # noqa: E402
from rs_gcs.web import WebServer  # noqa: E402

CLIMB, SPEED, DROP_H, SEE_M = 3.0, 8.0, 10.0, 30.0     # pretend m/s, m/s, m, detection reach m


class Pretend:
    """One pretend drone: a little state machine driven by the coordinator's assignment."""

    def __init__(self, name, home, layer, kits):
        self.name, self.home, self.layer = name, np.array(home, float), layer
        self.xy, self.h, self.hdg = self.home.copy(), 0.0, 0.0
        self.task, self.detail, self.armed, self.kits = "standby", "waiting for the GCS", False, kits
        self.route, self.lines_done, self.lines_total, self.search_done = [], 0, 0, False
        self.target, self.served, self.pad, self.wait = None, 0, False, 0.0
        self.batt = 25.2

    def goto(self, p, dt, alt):
        """Climb/descend first, then fly straight. True when there."""
        if abs(self.h - alt) > 0.3:
            self.h += max(-CLIMB * dt, min(CLIMB * dt, alt - self.h))
            return False
        d = np.asarray(p, float) - self.xy
        dist = float(np.linalg.norm(d))
        if dist < 0.5:
            return True
        self.hdg = math.degrees(math.atan2(d[0], d[1])) % 360
        self.xy += d / dist * min(dist, SPEED * dt)
        return False


class Demo(gcs_node.GcsNode):
    """The real GcsNode page interface (state, set_area_kml, command, frame) without ROS."""

    def __init__(self, n, speed):          # noqa: D401  (no Node.__init__: nothing ROS here)
        sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
        mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
        dcfg = yaml.safe_load(open(ROOT / "config/drone.yaml"))
        self.o = (float(mission["origin"]["lat_deg"]), float(mission["origin"]["lon_deg"]))
        co = mission["coordination"]
        self.limits_ha, self.timeout_s = co["area_limits_ha"], float(co["status_timeout_s"])
        self.low_v = float(dcfg["battery"]["low_voltage_v"])
        self.drones = [f"drone{i + 1}" for i in range(n)]
        self.lock = threading.RLock()
        self.co = Coordinator(mission, dcfg, self.drones, None)
        self.tel = {d: {"heading": None, "battery_v": None, "battery_pct": None, "trail": deque(maxlen=gcs_node.TRAIL_POINTS),
                        "height": None, "mode": "", "armed": False, "detail": ""} for d in self.drones}
        self.jpg = {d: (0, None) for d in self.drones}
        self.t, self.speed = 0.0, speed
        kits = int(mission["delivery"]["kits_per_sortie"]) if "kits_per_sortie" in mission["delivery"] else 6
        cols = math.ceil(math.sqrt(n))
        self.fleet = {d: Pretend(d, (-12 + 3.0 * (i % cols), -12 + 3.0 * (i // cols)), self.co.alt[d], kits)
                      for i, d in enumerate(self.drones)}
        rng = random.Random(7)
        self.people = [np.array([rng.uniform(15, 300), rng.uniform(15, 300)]) for _ in range(10)]
        self.seen = {}

    def now(self):
        return self.t

    def get_logger(self):
        class L:
            def info(self, m): print(m)
            def warn(self, m, **k): print(m)
        return L()

    # --- the pretend world ---------------------------------------------------
    def assignment(self, name):
        return self.co._assignment(name) if self.co.phase != "idle" and self.co.areas else None

    def step(self, dt):
        with self.lock:
            self.t += dt
            for p in self.fleet.values():
                self.fly(p, dt)
                p.batt = max(19.5, p.batt - (0.004 if p.armed else 0) * dt)
                self.co.on_status(p.name, p.xy.copy(), p.task, p.kits, p.search_done,
                                  -1 if p.target is None else p.target, p.armed, self.t, height=p.h, pad_request=p.pad)
                t = self.tel[p.name]
                t.update(heading=p.hdg, battery_v=p.batt, battery_pct=None, height=p.h, mode="GUIDED" if p.armed else "STABILIZE",
                         armed=p.armed, detail=p.detail, lines_done=p.lines_done, lines_total=p.lines_total, served=p.served)
                if not t["trail"] or math.dist(t["trail"][-1], p.xy) >= gcs_node.TRAIL_STEP_M:
                    t["trail"].append(tuple(p.xy))
            self.co.step(self.t)

    def fly(self, p, dt):
        a = self.assignment(p.name)
        cmd = a.command if a else None
        if cmd == COMMAND_ABORT and p.armed:
            p.task, p.detail = "aborted", "holding position; waiting for a recall"
            return
        if cmd == COMMAND_RECALL and p.task not in ("done", "return") and p.armed:
            p.task, p.detail, p.pad = "standby", "waiting for the launch pad to be clear", True
            p.route = []
        if p.task == "done":
            return
        if p.pad and not p.armed:                                     # waiting to take off
            if a and a.pad_clear:
                p.armed, p.task, p.detail = True, "takeoff", f"to {p.layer:.0f} m"
            return
        if p.task == "standby" and p.pad and p.armed:               # waiting to land
            if a and a.pad_clear:
                p.task, p.detail = "return", "recalled"
            return
        if p.task == "return":
            if p.goto(p.home, dt, p.layer):
                p.h = max(0.0, p.h - CLIMB * dt)
                if p.h == 0.0:
                    p.armed, p.pad, p.task, p.detail = False, False, "done", "landed"
            return
        if not p.armed:
            if a and a.area and cmd not in (COMMAND_ABORT, COMMAND_RECALL):
                poly = np.array(a.area)
                c = poly.mean(axis=0)
                p.route = [c + (v - c) * s for s in (0.75, 0.35) for v in poly]   # two shrinking laps
                p.lines_total, p.pad, p.task, p.detail = len(p.route), True, "standby", "waiting for the GCS to clear the launch pad"
            return
        if p.task == "takeoff":
            if p.goto(p.xy, dt, p.layer):
                p.pad, p.task = False, "search"
            return
        if p.task == "search":
            p.detail = f"line {p.lines_done + 1}/{p.lines_total}"
            for i, q in enumerate(self.people):
                if i not in self.seen and np.linalg.norm(q - p.xy) < SEE_M:
                    self.seen[i] = p.name
                    self.co.on_target(p.name, i, q + np.random.normal(0, 0.2, 2), 1.7, 6, self.t)
            if p.goto(p.route[p.lines_done], dt, p.layer):
                p.lines_done += 1
                if p.lines_done >= p.lines_total:
                    p.search_done, p.task, p.detail = True, "standby", "no deliveries; waiting for the GCS"
            return
        todo = [g for g, _, _ in a.deliveries] if a else []
        if p.task == "standby" and todo and p.kits > 0:
            p.target, p.task = todo[0], "deliver"
        if p.task == "deliver":
            q = self.co.book.get(p.target).xy
            p.detail = f"target {p.target} at ({q[0]:.1f}, {q[1]:.1f})"
            if p.goto(q, dt, p.layer):
                p.task, p.wait = "descend", 0.0
        elif p.task == "descend":
            if p.goto(self.co.book.get(p.target).xy, dt, DROP_H):
                p.wait += dt
                if p.wait > 3:
                    p.kits -= 1
                    p.served += 1
                    self.co.on_delivery(p.name, p.target, True, self.t)
                    p.task = "climb"
        elif p.task == "climb":
            if p.goto(p.xy, dt, p.layer):
                p.target, p.task, p.detail = None, "standby", "no deliveries; waiting for the GCS"

    def render_frames(self):
        with self.lock:
            for p in self.fleet.values():
                img = np.full((360, 640, 3), (86, 120, 96), np.uint8)
                rng = np.random.default_rng(int(p.xy[0] * 3 + p.xy[1] * 7) & 0xffff)
                for _ in range(14):
                    c = tuple(int(v) for v in rng.integers(70, 130, 3))
                    cv2.circle(img, tuple(int(v) for v in rng.integers(0, 640, 2) % [640, 360]), int(rng.integers(20, 70)), c, -1)
                img = cv2.GaussianBlur(img, (31, 31), 0)
                for i, q in enumerate(self.people):
                    d = (q - p.xy) * (8.0 if p.h > 1 else 0) / max(p.h, 1) * 10
                    if abs(d[0]) < 320 and abs(d[1]) < 180 and p.h > 1:
                        cv2.circle(img, (int(320 + d[0]), int(180 - d[1])), 6, (40, 40, 200), -1)
                cv2.putText(img, f"DEMO  {p.name}  {p.h:.0f} m", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
                ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                self.jpg[p.name] = (self.jpg[p.name][0] + 1, buf.tobytes())


def demo_kml():
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rs_detector"))
    from rs_detector.geotag import enu_to_geo
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    o = (float(mission["origin"]["lat_deg"]), float(mission["origin"]["lon_deg"]))
    pts = [enu_to_geo(x, y, *o) for x, y in [(0, 0), (316, 0), (316, 316), (0, 316), (0, 0)]]
    coords = " ".join(f"{lon:.8f},{lat:.8f},0" for lat, lon in pts)
    return (f'<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Placemark><Polygon><outerBoundaryIs>'
            f'<LinearRing><coordinates>{coords}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></kml>')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--drones", type=int, default=2)
    ap.add_argument("--port", type=int, default=8781)
    ap.add_argument("--speed", type=float, default=4.0, help="pretend seconds per real second")
    ap.add_argument("--auto", action="store_true", help="load the demo area and press START")
    ap.add_argument("--screenshot", help="save a screenshot of the page (headless Chrome) and exit")
    ap.add_argument("--at", type=float, default=90.0, help="pretend time of the screenshot, s")
    ap.add_argument("--size", default="1600,950")
    a = ap.parse_args()
    demo = Demo(a.drones, a.speed)
    server = WebServer(demo, port=a.port).start()
    url = f"http://127.0.0.1:{server.port}/"
    print(f"GCS demo with {a.drones} pretend drones: {url}  (Ctrl-C to stop)")
    if a.auto or a.screenshot:
        demo.set_area_kml(demo_kml())
        with demo.lock:
            demo.co.on_operator("start", demo.t)
    stop = threading.Event()

    def frames():                     # the video keeps coming even while the screenshot is taken
        while not stop.is_set():
            demo.render_frames()
            time.sleep(0.4)
    threading.Thread(target=frames, daemon=True).start()
    dt = 0.1
    try:
        while True:
            demo.step(dt * a.speed if not a.screenshot else 0.5)
            if a.screenshot and demo.t >= a.at:
                time.sleep(1.0)
                subprocess.run(["google-chrome", "--headless=new", "--no-sandbox", "--disable-gpu", "--hide-scrollbars",
                                f"--screenshot={a.screenshot}", f"--window-size={a.size}", "--virtual-time-budget=5000", url],
                               capture_output=True, timeout=90)
                print("saved", a.screenshot)
                break
            if not a.screenshot:
                time.sleep(dt)
    except KeyboardInterrupt:
        pass
    stop.set()
    server.stop()


if __name__ == "__main__":
    main()
