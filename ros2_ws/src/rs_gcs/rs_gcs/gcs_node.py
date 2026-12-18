"""The GCS coordinator as a ROS node: a thin wrapper around coordinator.Coordinator,
plus the operator's web page (web.py).

    ros2 run rs_gcs gcs --ros-args -p use_sim_time:=true -p web_port:=8780 -p out_dir:=<run folder>
    then open http://127.0.0.1:8780/ , load the map (KML) and press START.

    ros2 run rs_gcs gcs --ros-args -p area_file:=<area.kml>   # no page: area given up front
    ros2 run rs_gcs operator start        # then: abort | recall  (same commands as the page's buttons)

It listens to each drone's <ns>/status, <ns>/targets, <ns>/deliveries and to
/gcs/operator_cmd, and publishes /gcs/assignments. It converts between latitude /
longitude (what goes over the radio) and local metres (what the coordinator uses),
around the reference point config/mission.yaml `origin`. All decisions are in
coordinator.py, which has unit tests.

Radio versus video. Everything the coordinator uses is radio-sized (positions, short
lists). The camera pictures only go to the web page, as the HM30 video link would in
flight; no decision depends on them. The detections drawn over the picture are the
drone's own small detection messages. Nothing here reads Gazebo.

Sim-only fault hook (off unless -p sim_faults:=true): a std_msgs/String "drone1 30" on
/sim/faults/gcs_link cuts the radio link to drone1 for 30 s (sim time) both ways: its
status, targets and deliveries are dropped and nothing is sent to it. tools/safety_check.py
uses it to test the GCS-lost behaviour (docs/SAFETY.md). Never enable it on the real GCS.
"""
import json
import math
import os
import sys
import threading
import time
from collections import deque
from functools import partial
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rs_detector.geotag import enu_to_geo, geo_to_enu
from rs_gcs import split
from rs_gcs.coordinator import Coordinator
from rs_gcs.kml import check_area, parse_kml, read_kml_polygon
from rs_gcs.web import WebServer
from rs_interfaces.msg import (Assignment, DeliveryReport, DeliveryTarget, DetectionArray, DroneStatus,
                               OperatorCmd, TargetReport)

CMD_NAMES = {OperatorCmd.CMD_START: "start", OperatorCmd.CMD_ABORT: "abort", OperatorCmd.CMD_RECALL: "recall"}
OPERATOR_REPEAT_S = 5.0
TRAIL_POINTS = 800
TRAIL_STEP_M = 3.0


def finite(v):
    return float(v) if v is not None and math.isfinite(v) else None


class GcsNode(Node):
    def __init__(self):
        super().__init__("gcs")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        area_file = self.declare_parameter("area_file", "").value
        out = self.declare_parameter("out_dir", "").value
        web_port = int(self.declare_parameter("web_port", 0).value)       # 0 = no web page
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        drones = list(self.declare_parameter("drones", list(sim["drones"])).value)
        mission = yaml.safe_load(open(root / "config/mission.yaml"))
        dcfg = yaml.safe_load(open(root / "config/drone.yaml"))
        self.out = Path(out) if out else None
        self.o = (float(mission["origin"]["lat_deg"]), float(mission["origin"]["lon_deg"]))
        co = mission["coordination"]
        self.limits_ha = co["area_limits_ha"]
        self.timeout_s = float(co["status_timeout_s"])
        self.low_v = float(dcfg["battery"]["low_voltage_v"])
        area = None
        if area_file:
            area = [geo_to_enu(lat, lon, *self.o) for lat, lon in read_kml_polygon(area_file)]
        self.lock = threading.RLock()          # the coordinator and the page's data, ROS thread vs web threads
        self.co = Coordinator(mission, dcfg, drones, area)
        self.drones = drones
        self.tel = {n: {"heading": None, "battery_v": None, "battery_pct": None, "trail": deque(maxlen=TRAIL_POINTS),
                        "height": None, "mode": "", "armed": False, "detail": ""} for n in drones}
        self.jpg = {n: (0, None) for n in drones}
        self.last_det = {n: None for n in drones}
        self.pub = self.create_publisher(Assignment, "/gcs/assignments", 10)
        self.create_subscription(OperatorCmd, "/gcs/operator_cmd", self.on_operator, 10)
        web = sim.get("gcs_web", {})
        self.video_period = 1.0 / float(web.get("video_fps", 5))
        self.video_w = int(web.get("video_width_px", 640))
        self.jpeg_q = int(web.get("jpeg_quality", 70))
        self.last_frame_t = {n: 0.0 for n in drones}
        for n in drones:
            ns = sim["drones"][n]["ros_namespace"].rstrip("/")
            self.create_subscription(DroneStatus, f"{ns}/status", self.on_status, 10)
            self.create_subscription(TargetReport, f"{ns}/targets", self.on_target, 10)
            self.create_subscription(DeliveryReport, f"{ns}/deliveries", self.on_delivery, 10)
            if web_port:
                self.create_subscription(DetectionArray, f"{ns}/detections", partial(self.on_detections, n), 10)
                self.create_subscription(Image, f"{ns}/camera/image_raw", partial(self.on_image, n),
                                         qos_profile_sensor_data, raw=True)
        self.last_cmd = None                   # (command, time) of the last /gcs/operator_cmd message
        self.muted = {}                        # sim-only fault hook: drone -> link down until (sim time)
        if bool(self.declare_parameter("sim_faults", False).value):
            self.create_subscription(String, "/sim/faults/gcs_link", self.on_link_fault, 10)
            self.get_logger().warn("SIM-ONLY fault hook enabled: /sim/faults/gcs_link can cut a drone's link")
        self.create_timer(1.0, self.tick)
        self.shown = 0
        self.server = None
        if web_port:
            host = web.get("host", "127.0.0.1")
            try:
                self.server = WebServer(self, host=host, port=web_port).start()
                self.get_logger().info(f"GCS page: http://{host}:{self.server.port}/")
            except OSError as e:
                raise ValueError(f"cannot listen on {host}:{web_port}: {e} (is another GCS running?)")
        self.get_logger().info(f"GCS up for {', '.join(drones)}; "
                               + ("area loaded" if area else "no area yet (load a KML on the page)")
                               + "; waiting for the operator's START")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- sim-only fault hook ------------------------------------------------------
    def on_link_fault(self, m):
        try:
            name, secs = m.data.split()
            secs = float(secs)
        except ValueError:
            self.get_logger().warn(f"fault hook: expected '<drone> <seconds>', got {m.data!r}")
            return
        if name in self.drones:
            self.muted[name] = self.now() + secs
            with self.lock:
                self.co.log(f"SIM FAULT: radio link to {name} cut for {secs:.0f} s")

    def link_up(self, drone):
        until = self.muted.get(drone)
        return until is None or self.now() >= until

    # --- radio: what the drones send -------------------------------------------
    def on_status(self, m):
        if not self.link_up(m.drone):
            return
        ok = math.isfinite(m.lat) and math.isfinite(m.lon)
        xy = geo_to_enu(m.lat, m.lon, *self.o) if ok else None
        with self.lock:
            self.co.on_status(m.drone, xy, m.task, m.kits_left, m.search_done, m.current_target, m.armed, self.now(),
                              height=finite(m.height_agl_m), pad_request=m.pad_request, mode=m.mode)
            t = self.tel[m.drone]
            t.update(heading=finite(m.heading_deg), battery_v=finite(m.battery_v),
                     battery_pct=m.battery_pct if m.battery_pct >= 0 else None, height=finite(m.height_agl_m),
                     mode=m.mode, armed=m.armed, detail=m.detail, lines_done=m.lines_done,
                     lines_total=m.lines_total, served=m.targets_served)
            if xy is not None and (not t["trail"] or math.dist(t["trail"][-1], xy) >= TRAIL_STEP_M):
                t["trail"].append(tuple(xy))

    def on_target(self, m):
        if not self.link_up(m.drone):
            return
        with self.lock:
            self.co.on_target(m.drone, m.id, geo_to_enu(m.lat, m.lon, *self.o), m.size_m, m.frames, self.now())

    def on_delivery(self, m):
        if not self.link_up(m.drone):
            return
        with self.lock:
            self.co.on_delivery(m.drone, m.target_id, m.state == DeliveryReport.STATE_SERVED, self.now())

    def on_operator(self, m):
        name = CMD_NAMES.get(m.cmd)
        # operator_cli sends each command 3 times, 0.5 s apart (one message can be lost while
        # the connection is being set up): a repeat this soon is the same command.
        now = self.now()
        if name and self.last_cmd is not None and self.last_cmd[0] == name and now - self.last_cmd[1] <= OPERATOR_REPEAT_S:
            return
        if name:
            self.last_cmd = (name, now)
            with self.lock:
                self.co.on_operator(name, self.now())

    def tick(self):
        with self.lock:
            outs = self.co.step(self.now())
            events = self.co.events[self.shown:]
            self.shown = len(self.co.events)
        for a in outs:
            if not self.link_up(a.drone):
                continue
            m = Assignment()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drone, m.seq, m.command, m.search_alt_m = a.drone, a.seq, a.command, float(a.alt_m)
            m.pad_clear = bool(a.pad_clear)
            ll = [enu_to_geo(x, y, *self.o) for x, y in a.area]
            m.area_lat, m.area_lon = [p[0] for p in ll], [p[1] for p in ll]
            for gid, (x, y), size in a.deliveries:
                d = DeliveryTarget()
                d.id, d.size_m = int(gid), float(size)
                d.lat, d.lon = enu_to_geo(x, y, *self.o)
                m.deliveries.append(d)
            self.pub.publish(m)
        for t, text in events:
            self.get_logger().info(text)

    # --- video (the HM30 link in flight): only the web page uses it ------------------
    def on_detections(self, drone, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.last_det[drone] = (t, [(d.u, d.v) for d in m.detections])

    def on_image(self, drone, raw):
        now = time.monotonic()
        if now - self.last_frame_t[drone] < self.video_period:
            return
        self.last_frame_t[drone] = now
        try:
            import cv2
            m = deserialize_message(raw, Image)
            ch = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(m.encoding)
            if ch is None:
                return
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
            img = img.reshape(m.height, m.width, ch) if ch > 1 else img
            s = self.video_w / m.width
            small = cv2.resize(img, (self.video_w, int(m.height * s)), interpolation=cv2.INTER_AREA)
            small = cv2.cvtColor(small, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else (
                cv2.cvtColor(small, cv2.COLOR_GRAY2BGR) if ch == 1 else small)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            det = self.last_det[drone]
            if det is not None and abs(det[0] - t) < 1.0:
                for u, v in det[1]:
                    cv2.circle(small, (int(u * s), int(v * s)), 14, (0, 140, 255), 2, cv2.LINE_AA)
            ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_q])
            if ok:
                self.jpg[drone] = (self.jpg[drone][0] + 1, buf.tobytes())
        except Exception as e:      # a bad frame must never stop the GCS
            self.get_logger().warn(f"{drone}: camera frame skipped: {e}", throttle_duration_sec=30)

    # --- the web page's provider interface (web.py) ----------------------------------
    def frame(self, drone):
        return self.jpg.get(drone, (0, None))

    def set_area_kml(self, text):
        xy = [geo_to_enu(lat, lon, *self.o) for lat, lon in parse_kml(text)]
        ha = check_area(xy, self.limits_ha)
        with self.lock:
            self.co.set_area(xy)
        return {"ok": True, "area_ha": ha}

    def command(self, name):
        with self.lock:
            if name == "start" and self.co.area is None:
                raise ValueError("load the map (KML) first")
            if not self.co.on_operator(name, self.now()):
                raise ValueError(f"{name} is not possible now (the mission is {self.co.phase})")
        return {"ok": True, "phase": self.co.phase}

    def state(self):
        with self.lock:
            now, co = self.now(), self.co
            drones = {}
            for n in self.drones:
                i, t = co.info[n], self.tel[n]
                age = None if i.last_seen is None else max(now - i.last_seen, 0.0)
                cur = co.book.targets.get(i.current_target) if i.current_target >= 0 else None
                drones[n] = {
                    "online": age is not None and age < self.timeout_s, "age_s": finite(age),
                    "xy": None if i.xy is None else [round(float(v), 2) for v in i.xy],
                    "home": None if i.home_xy is None else [round(float(v), 2) for v in i.home_xy],
                    "heading_deg": t["heading"], "height_m": t["height"], "mode": t["mode"], "armed": t["armed"],
                    "task": i.task, "detail": t["detail"], "kits_left": i.kits_left, "search_done": i.search_done,
                    "battery_v": t["battery_v"], "battery_pct": t["battery_pct"],
                    "lines_done": t.get("lines_done", 0), "lines_total": t.get("lines_total", 0),
                    "served": t.get("served", 0), "layer_m": co.alt[n], "pad_request": i.pad_request,
                    "current_target": i.current_target if i.current_target >= 0 else None,
                    "target_xy": None if cur is None else [round(float(v), 2) for v in cur.xy],
                    "trail": [[round(x, 1), round(y, 1)] for x, y in t["trail"]],
                }
            people = [{"id": g, "xy": [round(float(v), 2) for v in co.book.get(g).xy],
                       "size_m": round(co.book.get(g).size_m, 2), "status": ts["status"],
                       "served_by": ts["served_by"], "attempts": ts["attempts"]}
                      for g, ts in sorted(co.tstate.items())]
            pad, pair = co.pad_xy(), co.closest_pair()
            return {"time": now, "phase": co.phase, "low_voltage_v": self.low_v, "order": list(self.drones),
                    "link_timeout_s": self.timeout_s,
                    "area": None if co.area is None else co.area.round(2).tolist(),
                    "area_ha": None if co.area is None else split.area(co.area) / 10000,
                    "areas": None if not co.areas else {n: p.round(2).tolist() for n, p in co.areas.items()},
                    "drones": drones, "people": people, "events": co.events[-80:],
                    "separation": {"now_m": None if pair is None else round(pair[0], 2),
                                   "pair": None if pair is None else [pair[1], pair[2]],
                                   "limit_m": co.min_sep, "pad": co.pad_grant,
                                   "pad_xy": None if pad is None else [round(float(v), 2) for v in pad],
                                   "pad_radius_m": co.pad_r,
                                   "min_m": None if co.sep_min is None else co.sep_min[0],
                                   "min_at_s": None if co.sep_min is None else co.sep_min[1]}}

    def write_summary(self):
        if self.out:
            with self.lock:
                (self.out / "gcs_summary.json").write_text(json.dumps(self.co.summary(), indent=1))


def main():
    rclpy.init()
    try:
        node = GcsNode()
    except ValueError as e:
        print(f"gcs: {e}", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(2)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.write_summary()
    if node.server:
        node.server.stop()
    node.destroy_node()
    rclpy.try_shutdown()
