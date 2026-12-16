"""rs_detector: finds people in one drone's camera and geotags them.

    ros2 run rs_detector detector --ros-args -p drone:=drone1 -p mode:=oracle \
        -p truth_file:=<run>/truth.json -p use_sim_time:=true

Publishes <ns>/detections (rs_interfaces/DetectionArray) for every frame it
processes. Geotagging uses only what the real drone has:
  * camera intrinsics K  <- <ns>/camera/camera_info
  * body pose (EKF)      <- <ns>/mavros/local_position/pose (ENU, base_link FLU)
  * EKF origin lat/lon   <- <ns>/mavros/global_position/gp_origin
  * ground height        <- <ns>/mavros/home_position/home minus the body height
                            on its landing gear (drone.yaml), flat ground
  * camera mount         <- drone.yaml camera
Modes: oracle (sim only, see oracle.py) and yolo (not built yet: deferred to after Phase 9;
weights path in mission.yaml detector.yolo_weights).
"""
import json
import math
import os
import signal
from collections import deque
from pathlib import Path

import rclpy
import yaml
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import HomePosition
from mavros_msgs.srv import CommandLong, StreamRate
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo

from rs_interfaces.msg import Detection, DetectionArray

from .geotag import Camera, PoseBuffer, enu_to_geo

MAV_CMD_REQUEST_MESSAGE = 512
MSG_ID_GPS_GLOBAL_ORIGIN = 49
MSG_ID_HOME_POSITION = 242


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Detector(Node):
    def __init__(self):
        super().__init__("rs_detector")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        self.drone = self.declare_parameter("drone", "drone1").value
        self.mode = self.declare_parameter("mode", "").value
        truth_file = self.declare_parameter("truth_file", "").value
        scenario_file = self.declare_parameter("scenario_file", "").value
        # Wait this long for poses after a frame's time before giving up on it.
        self.max_wait_s = self.declare_parameter("max_pose_wait_s", 1.0).value

        dcfg = yaml.safe_load(open(root / "config/drone.yaml"))
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        det = dict(yaml.safe_load(open(root / "config/mission.yaml"))["detector"])
        if scenario_file:
            det.update(yaml.safe_load(open(scenario_file)).get("detector", {}) or {})
        self.mode = self.mode or det["mode"]
        # Interpolating the pose across a longer gap than this (missing MAVROS
        # samples) is not trusted: the frame is not geotagged.
        self.max_gap = float(det["geotag_max_pose_gap_periods"]) / float(sim["mavros"]["stream_rate_hz"])
        self.max_tilt = float(det["geotag_max_tilt_deg"])
        self.min_height = float(det["geotag_min_height_m"])
        c = dcfg["camera"]
        self.mount = c["mount_position_m"]
        self.pitch_down = math.radians(float(c["mount_pitch_down_deg"]))
        # Body origin height above the ground when standing on the landing gear:
        # landing gear + half the rest box (same as tools/gen_model.spawn_height).
        self.body_height_landed = float(dcfg["airframe"]["landing_gear_height_m"]) + float(dcfg["mass"]["rest_box_height_m"]) / 2
        ns = sim["drones"][self.drone]["ros_namespace"].rstrip("/")
        self.ns = ns

        self.cam = None
        self.width = self.height = 0
        self.ekf = PoseBuffer()
        self.origin = None
        self.ground_z = None
        self.pending = deque()

        qos = qos_profile_sensor_data
        self.create_subscription(CameraInfo, f"{ns}/camera/camera_info", self.on_frame, qos)
        self.create_subscription(PoseStamped, f"{ns}/mavros/local_position/pose", self.on_pose, qos)
        self.create_subscription(GeoPointStamped, f"{ns}/mavros/global_position/gp_origin", self.on_origin, qos)
        self.create_subscription(HomePosition, f"{ns}/mavros/home_position/home", self.on_home, qos)
        self.pub = self.create_publisher(DetectionArray, f"{ns}/detections", 10)
        self.cmd = self.create_client(CommandLong, f"{ns}/mavros/cmd/command")
        # ArduPilot streams telemetry only when a companion asks (sim.yaml rate).
        self.stream_hz = int(sim["mavros"]["stream_rate_hz"])
        self.stream = self.create_client(StreamRate, f"{ns}/mavros/set_stream_rate")
        self.last_pose_wall = None
        self.create_timer(2.0, self.request_missing)

        if self.mode == "oracle":
            from .oracle import Oracle  # sim only: reads ground truth
            if not truth_file:
                raise RuntimeError("oracle mode needs truth_file (the run's truth.json)")
            truth = json.load(open(truth_file))
            self.oracle = Oracle(truth, det, list(sim["drones"]).index(self.drone))
            self.truth_pose = PoseBuffer()
            self.create_subscription(Odometry, f"/sim{ns}/odometry", self.on_truth, qos)
            self.get_logger().info(f"oracle mode: {self.oracle.n_people} people, "
                                   f"{len(self.oracle.points) - self.oracle.n_people} phantoms, settings {det}")
        elif self.mode == "yolo":
            raise NotImplementedError("YOLO mode is not built yet (deferred to after Phase 9)")
        else:
            raise ValueError(f"unknown detector mode {self.mode!r}")
        self.stats = {"frames": 0, "published": 0, "dropped_no_pose": 0, "not_geotagged_tilt_or_height": 0,
                      "not_geotagged_pose_gap": 0, "max_pose_gap_s": 0.0}

    # --- inputs -----------------------------------------------------------
    def on_pose(self, m):
        self.last_pose_wall = self.get_clock().now()
        p, q = m.pose.position, m.pose.orientation
        self.ekf.add(stamp_s(m.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.process_pending()

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.truth_pose.add(stamp_s(m.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    def on_origin(self, m):
        if self.origin is None:
            self.get_logger().info(f"EKF origin {m.position.latitude:.7f}, {m.position.longitude:.7f}")
        self.origin = (m.position.latitude, m.position.longitude)

    def on_home(self, m):
        self.ground_z = m.position.z - self.body_height_landed

    def request_missing(self):
        """ArduPilot streams nothing until asked, and sends the EKF origin and
        home only now and then: ask for what is missing."""
        stale = self.last_pose_wall is None or (self.get_clock().now() - self.last_pose_wall).nanoseconds > 3e9
        if stale and self.stream.service_is_ready():
            self.stream.call_async(StreamRate.Request(stream_id=0, message_rate=self.stream_hz, on_off=True))
        for msg_id, have in ((MSG_ID_GPS_GLOBAL_ORIGIN, self.origin), (MSG_ID_HOME_POSITION, self.ground_z)):
            if have is None and self.cmd.service_is_ready():
                self.cmd.call_async(CommandLong.Request(command=MAV_CMD_REQUEST_MESSAGE, param1=float(msg_id)))

    def on_frame(self, info):
        if self.cam is None:
            self.cam = Camera(info.k, self.mount, self.pitch_down)
            self.width, self.height = info.width, info.height
            self.get_logger().info(f"camera {info.width}x{info.height}, fx {info.k[0]:.1f}, cx {info.k[2]:.1f}, cy {info.k[5]:.1f}")
        self.pending.append(info.header)
        self.process_pending()

    # --- per frame ----------------------------------------------------------
    def process_pending(self):
        while self.pending:
            h = self.pending[0]
            t = stamp_s(h.stamp)
            newest = self.ekf.newest()
            if newest is None or newest < t:
                # EKF pose for this frame not here yet; wait (bounded).
                if self.pending[-1] is not h and stamp_s(self.pending[-1].stamp) - t > self.max_wait_s:
                    self.pending.popleft()
                    self.stats["dropped_no_pose"] += 1
                    continue
                return
            self.pending.popleft()
            self.process_frame(h, t)

    def process_frame(self, header, t):
        self.stats["frames"] += 1
        est = self.ekf.at(t)
        if est is None or self.origin is None or self.ground_z is None:
            self.stats["dropped_no_pose"] += 1
            return
        gap = self.ekf.gap_at(t)
        self.stats["max_pose_gap_s"] = max(self.stats["max_pose_gap_s"], round(gap, 3))
        if self.mode == "oracle":
            true = self.truth_pose.at(t)
            if true is None:
                self.stats["dropped_no_pose"] += 1
                return
            C_true, R_true = self.cam.pose(*true)
            pixels = self.oracle.detect(self.cam, C_true, R_true, self.width, self.height)
        C, R = self.cam.pose(*est)
        out = DetectionArray(header=header, drone=self.drone,
                             height_agl_m=float(C[2] - self.ground_z), tilt_deg=float(Camera.tilt_deg(R)))
        if gap > self.max_gap:
            self.stats["not_geotagged_pose_gap"] += 1
            pixels = []
        elif out.tilt_deg > self.max_tilt or out.height_agl_m < self.min_height:
            # Flat-ground geotagging is unreliable here (on the ground, steep
            # turn): publish the frame as "looked, nothing usable".
            self.stats["not_geotagged_tilt_or_height"] += 1
            pixels = []
        gsd = max(out.height_agl_m, 0.0) / self.cam.fx      # metres of ground per pixel, straight down
        for u, v, conf, bw, bh in pixels:
            g = self.cam.to_ground(u, v, C, R, self.ground_z)
            if g is None:
                continue
            lat, lon = enu_to_geo(g[0], g[1], *self.origin)
            out.detections.append(Detection(lat=lat, lon=lon, confidence=float(conf), u=float(u), v=float(v),
                                            box_w=float(bw), box_h=float(bh), size_m=float(max(bw, bh) * gsd)))
        self.pub.publish(out)
        self.stats["published"] += 1


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C must not cut the cleanup short
        node.get_logger().info(f"stats {node.stats}")
        node.destroy_node()
        rclpy.try_shutdown()
