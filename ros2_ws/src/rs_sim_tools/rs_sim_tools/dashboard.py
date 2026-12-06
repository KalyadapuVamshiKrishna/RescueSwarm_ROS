"""Live web dashboard for one simulated drone (SIM ONLY, read-only).

    ros2 run rs_sim_tools dashboard --ros-args -p use_sim_time:=true \\
        -p drone:=drone1 -p truth_file:=<run>/truth.json
    then open http://127.0.0.1:<dashboard.port in config/sim.yaml>/

Shows a top-down map (search area, planned lines, launch grid, drone and its
flown path, the drone's confirmed targets, the true people, landed kits coloured
by the judge's verdict), the drone's status, altitude and speed charts, an
event log, the judge summary, the mission parameters in effect and the latest
camera frame (downscaled, detections circled).

It only subscribes: it never publishes to the drone or calls a service. It may
show Gazebo truth, which is why it lives in rs_sim_tools. The web server
listens on 127.0.0.1 only (shared lab PC): other machines cannot reach it.

Pages: /  (the dashboard), /state.json (everything shown, polled ~1 Hz by the
page), /camera.jpg (latest frame).
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import HomePosition, State
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import BatteryState, Image
from std_msgs.msg import String

from rs_detector.geotag import geo_to_enu
from rs_interfaces.msg import DetectionArray, DroneStatus
from rs_sim_tools.dashboard_state import DashboardState, param_rows
from rs_sim_tools.kit_manager import EVENT_QOS

PAGE = Path(__file__).with_name("dashboard.html")


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        self.drone = self.declare_parameter("drone", "drone1").value
        truth_file = self.declare_parameter("truth_file", "").value
        kml_file = self.declare_parameter("kml_file", "").value
        scenario_file = self.declare_parameter("scenario_file", "").value
        self.port = int(self.declare_parameter("port", 0).value)
        self.camera_on = bool(self.declare_parameter("camera", True).value)
        self.camera_period = 1.0 / float(self.declare_parameter("camera_hz", 1.0).value)
        self.camera_width = int(self.declare_parameter("camera_width", 480).value)

        texts = {"mission": (root / "config/mission.yaml").read_text(),
                 "drone": (root / "config/drone.yaml").read_text()}
        cfgs = {k: yaml.safe_load(v) for k, v in texts.items()}
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        if not self.port:
            self.port = int(sim["dashboard"]["port"])
        self.ns = sim["drones"][self.drone]["ros_namespace"].rstrip("/")
        origin = cfgs["mission"]["origin"]
        # In sim the EKF origin is the world origin (SITL home); replaced by the
        # autopilot's own GPS_GLOBAL_ORIGIN when MAVROS publishes it.
        self.origin = (float(origin["lat_deg"]), float(origin["lon_deg"]))

        params = param_rows(cfgs, texts)
        scenario = ""
        if scenario_file:
            sc = yaml.safe_load(open(scenario_file)) or {}
            scenario = Path(scenario_file).stem
            for k, v in (sc.get("detector") or {}).items():   # scenario overrides (SIM_SPEC Section 6)
                for row in params:
                    if row["key"] == f"mission.yaml detector.{k}":
                        row.update(value=v, status="scenario override")

        polygon, launch, people = None, [], []
        if truth_file:
            truth = json.load(open(truth_file))
            scenario = scenario or truth.get("scenario", "")
            launch = truth.get("launch", {}).get("corners", [])
            people = truth.get("people", [])
            polygon = truth.get("area", {}).get("polygon")
            if not kml_file and (Path(truth_file).parent / "area.kml").exists():
                kml_file = str(Path(truth_file).parent / "area.kml")
        if kml_file:
            # The polygon as the drone sees it: the KML it was given, in local metres.
            from rs_drone.mission import read_kml_polygon
            polygon = [geo_to_enu(lat, lon, *self.origin) for lat, lon in read_kml_polygon(kml_file)]

        self.lock = threading.Lock()
        self.st = DashboardState(self.drone, cfgs["mission"], cfgs["drone"], polygon=polygon, launch=launch,
                                 people=people, scenario=scenario, params=params)
        self.jpeg = None
        self.last_cam = 0.0
        self.last_det = None       # (stamp, [(u, v)])
        self.img_scale = None

        ns, q = self.ns, qos_profile_sensor_data
        sub = self.create_subscription
        sub(DroneStatus, f"{ns}/status", self.on_status, 10)
        sub(State, f"{ns}/mavros/state", self.on_state, q)
        sub(PoseStamped, f"{ns}/mavros/local_position/pose", self.on_pose, q)
        sub(TwistStamped, f"{ns}/mavros/local_position/velocity_local", self.on_vel, q)
        sub(BatteryState, f"{ns}/mavros/battery", self.on_battery, q)
        sub(HomePosition, f"{ns}/mavros/home_position/home", self.on_home, q)
        sub(GeoPointStamped, f"{ns}/mavros/global_position/gp_origin", self.on_origin, q)
        sub(DetectionArray, f"{ns}/detections", self.on_detections, 50)
        # Gazebo odometry comes at the physics rate: decode only a few per second.
        self.last_truth = 0.0
        sub(Odometry, f"/sim{ns}/odometry", self.on_truth, q, raw=True)
        sub(String, "/sim/kit_events", self.on_kit_event, EVENT_QOS)
        sub(String, "/sim/judge", self.on_judge, EVENT_QOS)
        if self.camera_on:
            # raw=True: frames arrive as bytes and only the ~1 per second we show is
            # turned into a message (converting all 30 full-HD frames/s costs a CPU core).
            sub(Image, f"{ns}/camera/image_raw", self.on_image, q, raw=True)
        self.create_timer(1.0, self.tick)

    # --- ROS inputs (each just updates the shared state) -----------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _set(self, fn, *a):
        with self.lock:
            self.st.set_time(self.now())
            fn(*a)

    def on_status(self, m):
        self._set(self.st.on_status, {k: getattr(m, k) for k in (
            "task", "detail", "mode", "armed", "battery_pct", "kits_left", "lines_done", "lines_total",
            "targets_confirmed", "targets_served")})

    def on_state(self, m):
        self._set(self.st.on_state, m.mode, m.armed, m.connected)

    def on_pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        self._set(self.st.on_pose, p.x, p.y, p.z, o.x, o.y, o.z, o.w)

    def on_vel(self, m):
        v = m.twist.linear
        self._set(self.st.on_velocity, v.x, v.y, v.z)

    def on_battery(self, m):
        self._set(self.st.on_battery, m.percentage * 100 if m.percentage == m.percentage else None)

    def on_home(self, m):
        self._set(self.st.on_home, m.position.z)

    def on_origin(self, m):
        self.origin = (m.position.latitude, m.position.longitude)

    def on_truth(self, raw):
        now = time.monotonic()
        if now - self.last_truth < 0.25:
            return
        self.last_truth = now
        p = deserialize_message(raw, Odometry).pose.pose.position
        self._set(self.st.on_truth, p.x, p.y, p.z)

    def on_detections(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        xys = [geo_to_enu(d.lat, d.lon, *self.origin) for d in m.detections]
        self.last_det = (t, [(d.u, d.v) for d in m.detections])
        self._set(self.st.on_detections, t, xys)

    def on_kit_event(self, m):
        self._set(self.st.on_kit_event, json.loads(m.data))

    def on_judge(self, m):
        self._set(self.st.on_judge, json.loads(m.data))

    def on_image(self, raw):
        now = time.monotonic()
        if now - self.last_cam < self.camera_period:
            return
        self.last_cam = now
        try:
            import cv2
            m = deserialize_message(raw, Image)
            ch = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(m.encoding)
            if ch is None:
                return
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
            img = img.reshape(m.height, m.width, ch) if ch > 1 else img
            s = self.camera_width / m.width
            small = cv2.resize(img, (self.camera_width, int(m.height * s)), interpolation=cv2.INTER_AREA)
            if m.encoding == "rgb8":
                small = cv2.cvtColor(small, cv2.COLOR_RGB2BGR)
            elif ch == 1:
                small = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            det = self.last_det
            if det is not None and abs(det[0] - t) < 1.0:
                for u, v in det[1]:
                    cv2.circle(small, (int(u * s), int(v * s)), 14, (0, 140, 255), 2, cv2.LINE_AA)
            ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                self.jpeg = buf.tobytes()
                with self.lock:
                    self.st.camera_t = t
        except Exception as e:  # never let a bad frame stop the dashboard
            self.get_logger().warn(f"camera frame skipped: {e}", throttle_duration_sec=30)

    def tick(self):
        with self.lock:
            self.st.set_time(self.now())
            self.st.tick()

    def snapshot_json(self):
        with self.lock:
            return json.dumps(self.st.snapshot()).encode()


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path in ("/", "/index.html"):
                    self.send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif path == "/state.json":
                    self.send(200, node.snapshot_json(), "application/json")
                elif path == "/camera.jpg":
                    if node.jpeg is None:
                        self.send(404, b"no camera frame yet", "text/plain")
                    else:
                        self.send(200, node.jpeg, "image/jpeg")
                else:
                    self.send(404, b"not found", "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *a):  # keep the ROS log clean
            pass

    return Handler


def main():
    rclpy.init()
    node = Dashboard()
    try:
        server = ThreadingHTTPServer(("127.0.0.1", node.port), make_handler(node))
    except OSError as e:
        node.get_logger().error(f"cannot listen on 127.0.0.1:{node.port}: {e} (another dashboard running?)")
        node.destroy_node()
        rclpy.try_shutdown()
        return
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"dashboard for {node.drone}: http://127.0.0.1:{node.port}/")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
