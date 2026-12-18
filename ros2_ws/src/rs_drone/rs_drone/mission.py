"""One drone's whole mission (Phase 5): search, find people, deliver kits, reload.

    ros2 run rs_drone mission --ros-args -r __ns:=/drone1 \\
        -p drone:=drone1 -p kml_file:=<area.kml> -p out_dir:=<run folder>

Sim/real boundary: uses only what the real drone has: MAVROS (the autopilot),
the drone's own detections (<ns>/detections from rs_detector), the area KML and
the config files. Never Gazebo or truth.

Steps (each is a plain function below, run one after the other):
 1. connect: MAVROS up, telemetry streaming, EKF origin and home known.
 2. plan: KML polygon -> local metres (EKF origin) -> lawnmower lines (coverage.py).
 3. take off to the search altitude (GUIDED).
 4. search: fly the lines with the nose along them; every detection goes into
    the target list (targets.py), which merges repeat sightings.
 5. deliver, nearest target first: fly above it, descend to the drop height,
    centre on the person seen by the camera (visual lock), open the kit's
    latch (MAV_CMD_DO_SET_SERVO), climb back.
 6. out of kits with targets left: fly home, land, wait the reload time, take off.
 7. nothing left: fly home and land.

Two ways to get its work:
 - standalone (Phase 5): `kml_file` = the whole area; it searches it and serves every
   person it confirms itself.
 - under the GCS (Phase 6): `-p gcs:=true`. It waits for a message on /gcs/assignments
   (search polygon, altitude, people to serve), does exactly that, reports what it
   confirmed (<ns>/targets) and what it delivered (<ns>/deliveries), and obeys
   ABORT (hold position, release nothing) and RECALL (go home and land) at any moment.

Safety (docs/SAFETY.md):
 - hands off: once flying, if the autopilot leaves GUIDED without rs_drone asking (battery
   failsafe RTL, the pilot's RC switch, EKF failsafe LAND), rs_drone stops sending setpoints
   and only reports ("override") until the drone has landed. It never fights the autopilot.
 - RTL height: before take-off it sets ArduPilot RTL_ALT_M to its own layer, so any RTL
   flies home on that layer (gen_params already writes the same value into the params).
 - GCS lost (gcs mode): after coordination.gcs_lost_s without any message from the GCS it
   stops what it is doing, climbs straight up to its layer and holds there; when the link
   is back it carries on where it was. It never takes off or lands without the GCS.
 - mission failure: it first tries to fly home on its layer and land through the GCS's
   launch pad; only if that fails too does it hand over to ArduPilot RTL.

Numbers come from config/mission.yaml (search, delivery, kit, reload),
config/drone.yaml (camera, payload, landing gear) and config/sim.yaml (stream rate).
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import HomePosition, State
from mavros_msgs.srv import CommandBool, CommandLong, CommandTOL, ParamSetV2, SetMode, StreamRate
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from rs_detector.geotag import enu_to_geo, geo_to_enu
from rs_drone import coverage
from rs_drone.targets import TargetList
from rs_interfaces.msg import Assignment, DeliveryReport, DetectionArray, DroneStatus, TargetReport

MAV_CMD_DO_SET_SERVO = 183
MAV_CMD_REQUEST_MESSAGE = 512
MSG_ID_GPS_GLOBAL_ORIGIN = 49
MSG_ID_HOME_POSITION = 242


class MissionFailed(Exception):
    pass


class Interrupted(Exception):
    """The GCS sent ABORT or RECALL while the drone was busy (Phase 6)."""

    def __init__(self, command):
        super().__init__(f"GCS command {command}")
        self.command = command


class GcsLost(Exception):
    """Nothing heard from the GCS for coordination.gcs_lost_s while flying (gcs mode)."""


class TakenOver(Exception):
    """The autopilot left GUIDED without rs_drone asking: failsafe or pilot. Hands off."""

    def __init__(self, mode):
        super().__init__(f"autopilot switched to {mode}")
        self.mode = mode


# Exceptions after which the drone must not carry on with the step it was in (no climb back).
STOPS = (Interrupted, GcsLost, TakenOver)


class AssignedTarget:
    """A person the GCS asked this drone to serve. Same fields deliver() reads from a Target."""
    __slots__ = ("id", "xy", "size_m", "served", "failed", "frames")

    def __init__(self, tid, xy, size_m):
        self.id, self.xy, self.size_m = tid, np.asarray(xy, float), float(size_m)
        self.served = self.failed = False
        self.frames = ()


def read_kml_polygon(path):
    """First <coordinates> ring in a KML file -> [(lat, lon)], without the closing point."""
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    for el in root.iter():
        if el.tag.endswith("coordinates") and el.text and el.text.strip():
            pts = []
            for tok in el.text.split():
                lon, lat = (float(v) for v in tok.split(",")[:2])
                pts.append((lat, lon))
            if len(pts) > 1 and pts[0] == pts[-1]:
                pts = pts[:-1]
            if len(pts) < 3:
                raise ValueError(f"{path}: polygon has fewer than 3 points")
            return pts
    raise ValueError(f"{path}: no <coordinates> found")


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))  # x, y, z, w (ENU, about z)


class Mission(Node):
    def use_altitude(self, alt):
        """Search altitude and the camera patch usable for detection there: width across
        the line, length along it (ground size = pixels / fx x altitude)."""
        if alt < self.min_alt:
            raise ValueError(f"search altitude {alt} m is below rules.min_search_alt_m {self.min_alt}")
        self.alt = float(alt)
        self.swath_w = (self.img_w - 2 * self.edge_px) / self.fx * self.alt
        self.swath_l = (self.img_h - 2 * self.edge_px) / self.fx * self.alt
        self.spacing = self.swath_w * (1 - self.overlap)

    def __init__(self):
        super().__init__("mission")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        self.drone = self.declare_parameter("drone", "drone1").value
        self.kml = self.declare_parameter("kml_file", "").value
        self.gcs = bool(self.declare_parameter("gcs", False).value)   # True: work comes from /gcs/assignments
        out = self.declare_parameter("out_dir", "").value
        # Development switch: "search" = search, then return and land (no deliveries).
        self.stop_after = self.declare_parameter("stop_after", "").value
        if not self.kml and not self.gcs:
            raise ValueError("kml_file is required (the search area), or gcs:=true to get it from the GCS")
        self.out = Path(out) if out else None

        dcfg = yaml.safe_load(open(root / "config/drone.yaml"))
        m = yaml.safe_load(open(root / "config/mission.yaml"))
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        self.ns = sim["drones"][self.drone]["ros_namespace"].rstrip("/")
        self.stream_hz = int(sim["mavros"]["stream_rate_hz"])
        s, dl, kit, rl = m["search"], m["delivery"], m["kit"], m["reload"]
        self.search_cfg_alt = float(s["altitude_m"])
        self.min_alt = float(m["rules"]["min_search_alt_m"])
        self.search_arrive = float(s["arrive_radius_m"])
        self.overlap = float(s["line_overlap"])
        self.targets = TargetList(float(s["dedupe_radius_m"]), int(s["min_frames_per_target"]))
        self.drop_h = dl["drop_height_m"]                 # may be null (TO CONFIRM): checked when needed
        self.deliver_arrive = float(dl["arrive_radius_m"])
        self.aim_offset = float(dl["aim_offset_m"])
        self.lying_size = float(dl["lying_min_size_m"])
        self.align_tol = float(dl["align_tolerance_m"])
        self.align_settle = float(dl["align_settle_s"])
        self.align_timeout = float(dl["align_timeout_s"])
        self.dedupe_radius = float(s["dedupe_radius_m"])
        self.gcs_lost_s = float(m["coordination"]["gcs_lost_s"])
        self.kits_total = int(kit["count_per_drone"])
        self.reload_s = rl["time_s"]                      # may be null (TO CONFIRM)
        pl = dcfg["payload"]
        self.first_servo, self.closed_pwm, self.release_pwm = (int(pl["first_servo"]), int(pl["closed_pwm"]),
                                                               int(pl["release_pwm"]))
        # Camera numbers behind the search swath (same ones the oracle/YOLO use).
        cam = dcfg["camera"]
        if cam.get("hfov_deg") is not None:
            hfov = math.radians(float(cam["hfov_deg"]))
        else:
            hfov = 2 * math.atan(cam["sensor_px"][0] * cam["pixel_size_um"] * 1e-6 / (2 * cam["focal_length_mm"] * 1e-3))
        self.img_w, self.img_h = (int(v) for v in cam["image_px"])
        self.fx = self.img_w / (2 * math.tan(hfov / 2))
        self.edge_px = float(m["detector"]["edge_margin_px"])
        self.use_altitude(self.search_cfg_alt)
        # Body height above the ground when landed (same as the detector's ground estimate).
        self.body_h = float(dcfg["airframe"]["landing_gear_height_m"]) + float(dcfg["mass"]["rest_box_height_m"]) / 2

        # --- state from MAVROS ------------------------------------------------
        self.state = State()
        self.pos = None          # local ENU (x east, y north, z up), metres from the EKF origin
        self.origin = None
        self.home = None
        self.battery = -1.0
        self.battery_v = float("nan")
        self.heading_deg = float("nan")
        self.kits_left = self.kits_total
        self.next_kit = 0
        self.task, self.detail = "waiting", ""
        self.lines, self.lines_done = [], 0
        self.yaw = 0.0               # nose direction for setpoints (the search lines set it)
        self.flown_m = 0.0
        self.log_rows = []
        self.t0 = None
        self.target_setpoint = None
        self.last_lock_t = None
        # Under the GCS (Phase 6)
        self.assignment = None       # latest Assignment for this drone
        self.command = 0             # latest Assignment.command
        self.cmd_seen = 0            # the command already acted on
        self.assigned = {}           # GCS id -> AssignedTarget
        self.served_ids = set()
        self.pad_request = False     # asking the GCS for the launch pad (two-drone mode)
        self.current_gid = None      # GCS id of the delivery in progress (whole delivery, not only the hover)
        self.t_search_done = None
        self.search_done = False
        # Safety (docs/SAFETY.md)
        self.flying_guided = False   # rs_drone is flying the drone in GUIDED (after take-off, until it lands it)
        self.last_gcs_t = None       # sim time of the last message from the GCS (any assignment for us)
        self.holding_for_gcs = False

        q = qos_profile_sensor_data
        self.create_subscription(State, f"{self.ns}/mavros/state", self.on_state, q)
        self.create_subscription(PoseStamped, f"{self.ns}/mavros/local_position/pose", self.on_pose, q)
        self.create_subscription(GeoPointStamped, f"{self.ns}/mavros/global_position/gp_origin", self.on_origin, q)
        self.create_subscription(HomePosition, f"{self.ns}/mavros/home_position/home", self.on_home, q)
        self.create_subscription(BatteryState, f"{self.ns}/mavros/battery", self.on_battery, q)
        self.create_subscription(DetectionArray, f"{self.ns}/detections", self.on_detections, 50)
        self.sp_pub = self.create_publisher(PoseStamped, f"{self.ns}/mavros/setpoint_position/local", 10)
        if self.gcs:
            self.create_subscription(Assignment, "/gcs/assignments", self.on_assignment, 10)
            self.target_pub = self.create_publisher(TargetReport, f"{self.ns}/targets", 10)
            self.delivery_pub = self.create_publisher(DeliveryReport, f"{self.ns}/deliveries", 10)
            self.create_timer(2.0, self.publish_targets)
        self.status_pub = self.create_publisher(DroneStatus, f"{self.ns}/status", 10)
        self.mode_cli = self.create_client(SetMode, f"{self.ns}/mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, f"{self.ns}/mavros/cmd/arming")
        self.tol_cli = self.create_client(CommandTOL, f"{self.ns}/mavros/cmd/takeoff")
        self.cmd_cli = self.create_client(CommandLong, f"{self.ns}/mavros/cmd/command")
        self.stream_cli = self.create_client(StreamRate, f"{self.ns}/mavros/set_stream_rate")
        self.param_cli = self.create_client(ParamSetV2, f"{self.ns}/mavros/param/set")
        self.create_timer(1.0, self.publish_status)
        self.create_timer(0.5, self.resend_setpoint)
        self.recent = []          # (t, xy) detections near the current delivery target

    # --- inputs -------------------------------------------------------------
    def on_state(self, m):
        if m.mode != self.state.mode:
            self.note(f"mode {self.state.mode or '-'} -> {m.mode}")
        self.state = m

    def on_pose(self, m):
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        q = m.pose.orientation          # ENU yaw (0 = east) -> compass heading (0 = north)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.heading_deg = (90.0 - math.degrees(yaw)) % 360.0
        if self.pos is not None and self.state.armed:
            self.flown_m += float(np.linalg.norm(p - self.pos))
        self.pos = p

    def on_origin(self, m):
        self.origin = (m.position.latitude, m.position.longitude)

    def on_home(self, m):
        self.home = np.array([m.position.x, m.position.y, m.position.z])

    def on_battery(self, m):
        self.battery = float(m.percentage * 100) if m.percentage == m.percentage and m.percentage >= 0 else -1.0
        self.battery_v = float(m.voltage) if m.voltage == m.voltage else float("nan")

    def on_assignment(self, m):
        if m.drone != self.drone:
            return
        self.last_gcs_t = self.now()      # repeats count too: they show the link is alive
        if self.assignment is not None and m.seq <= self.assignment.seq:
            return
        self.assignment, self.command = m, int(m.command)
        for d in m.deliveries:
            tg = self.assigned.get(d.id)
            if tg is None:
                if self.origin is None:
                    continue          # cannot place it yet; the GCS repeats the assignment
                self.assigned[d.id] = AssignedTarget(d.id, geo_to_enu(d.lat, d.lon, *self.origin), d.size_m)
            elif not (tg.served or tg.failed) and self.origin is not None:
                tg.xy = np.asarray(geo_to_enu(d.lat, d.lon, *self.origin), float)
        # The GCS moves work between drones: a pending person that is no longer in the
        # list belongs to the other drone now (never the one being served right now).
        listed = {d.id for d in m.deliveries}
        for tid in [t.id for t in self.pending_deliveries()]:
            if tid not in listed and not (self.target_setpoint is not None and self.target_setpoint.id == tid):
                del self.assigned[tid]
        self.note(f"assignment {m.seq}: command {m.command}, area {len(m.area_lat)} points, "
                  f"{len(m.deliveries)} deliveries, altitude {m.search_alt_m:.0f} m")

    def on_detections(self, m):
        if self.origin is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for d in m.detections:
            xy = geo_to_enu(d.lat, d.lon, *self.origin)
            tg = self.targets.add(xy, t, d.size_m)
            # a sighting of the person being served = within the dedupe radius of its position
            if self.target_setpoint is not None and \
                    float(np.linalg.norm(np.asarray(xy) - self.target_setpoint.xy)) <= self.dedupe_radius:
                self.recent.append((t, np.array(xy)))
                self.last_lock_t = self.now()

    # --- helpers --------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def note(self, msg, level="info"):
        t = self.now()
        self.log_rows.append({"t": round(t, 2), "task": self.task, "msg": msg})
        # One call line per severity: rclpy (Humble) remembers the severity of each calling line
        # and raises "Logger severity cannot be changed between calls" if it changes (crash found
        # by the batch runner 2026-12-18, the first time a warning was logged).
        log = self.get_logger()
        if level == "error":
            log.error(msg)
        elif level in ("warn", "warning"):
            log.warning(msg)
        else:
            log.info(msg)

    def set_task(self, task, detail=""):
        self.task, self.detail = task, detail
        self.note(f"[{task}] {detail}")

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, cond, timeout, what):
        """Wait in sim time (the sim may run slower than real time)."""
        end = self.now() + timeout
        while self.now() < end:
            if cond():
                return
            self.check_command()
            rclpy.spin_once(self, timeout_sec=0.05)
        raise MissionFailed(f"timed out after {timeout:.0f} s waiting for {what}")

    def check_command(self):
        """Checked in every wait: the autopilot taking over, a lost GCS link, and (under the
        GCS) a new ABORT or RECALL each stop whatever the drone is doing."""
        if self.flying_guided and self.state.connected and self.state.armed and self.state.mode \
                and self.state.mode != "GUIDED":
            raise TakenOver(self.state.mode)
        if self.gcs_lost():
            raise GcsLost(f"no message from the GCS for {self.now() - self.last_gcs_t:.0f} s")
        if self.gcs and self.command != Assignment.COMMAND_NONE and self.command != self.cmd_seen:
            raise Interrupted(self.command)

    def gcs_lost(self):
        """Flying under the GCS and nothing heard from it for gcs_lost_s (not while already holding for it)."""
        return (self.gcs and self.flying_guided and not self.holding_for_gcs and self.last_gcs_t is not None
                and self.now() - self.last_gcs_t > self.gcs_lost_s)

    def call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise MissionFailed(f"service {cli.srv_name} not available")
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def set_mode(self, mode):
        for _ in range(5):
            r = self.call(self.mode_cli, SetMode.Request(custom_mode=mode))
            if r and r.mode_sent:
                try:
                    self.wait_until(lambda: self.state.mode == mode, 5.0, f"mode {mode}")
                    return
                except MissionFailed:
                    pass
            self.spin_for(1.0)
        raise MissionFailed(f"autopilot refused mode {mode}")

    def set_param_float(self, name, value):
        """Set one ArduPilot parameter through MAVROS; True if the autopilot acknowledged it."""
        v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        r = self.call(self.param_cli, ParamSetV2.Request(force_set=True, param_id=name, value=v))
        return bool(r and r.success)

    def set_rtl_height(self):
        """ArduPilot RTL_ALT_M = this drone's layer, so an RTL (failsafe, or our own fallback)
        flies home on its own layer. gen_params writes the same value; this covers a GCS that
        gives a different layer. A refusal is logged, not fatal: the params file has it."""
        ok, why = False, "refused"
        for attempt in range(3):          # MAVROS' param service can be slow to come up under load
            try:
                ok = self.set_param_float("RTL_ALT_M", self.alt)
            except MissionFailed as e:
                why = str(e)
            if ok:
                break
            self.spin_for(2.0)
        if ok:
            self.note(f"RTL height set to {self.alt:.0f} m (own layer)")
        else:
            self.note(f"could not set RTL_ALT_M to {self.alt:.0f} m ({why}); keeping the params file value", "warn")

    def command_long(self, cmd, *params):
        p = list(params) + [0.0] * (7 - len(params))
        r = self.call(self.cmd_cli, CommandLong.Request(command=cmd, param1=float(p[0]), param2=float(p[1]),
                                                        param3=float(p[2]), param4=float(p[3]), param5=float(p[4]),
                                                        param6=float(p[5]), param7=float(p[6])))
        return bool(r and r.success)

    def ground_z(self):
        return self.home[2] - self.body_h

    def setpoint(self, xy, z, yaw=None):
        self.sp = (np.array(xy, float), float(z), self.yaw if yaw is None else yaw)
        self.resend_setpoint()

    def resend_setpoint(self):
        if getattr(self, "sp", None) is None or not self.state.armed or self.state.mode != "GUIDED":
            return
        (x, y), z, yaw = self.sp
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), z
        qx, qy, qz, qw = yaw_quat(yaw)
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
        self.sp_pub.publish(m)

    def fly_to(self, xy, z, radius, timeout, what):
        self.setpoint(xy, z)
        self.wait_until(lambda: self.pos is not None and np.linalg.norm(self.pos[:2] - xy) <= radius
                        and abs(self.pos[2] - z) <= max(radius, 1.0), timeout, what)

    def leg_timeout(self, xy, z):
        """Generous time for a leg: distance at 1 m/s + 60 s (ArduPilot flies WPNAV_SPD)."""
        d = float(np.linalg.norm(np.r_[self.pos[:2] - xy, self.pos[2] - z]))
        return d + 60.0

    def publish_status(self):
        m = DroneStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drone, m.task, m.detail = self.drone, self.task, self.detail[:120]
        m.mode, m.armed, m.battery_pct = self.state.mode, self.state.armed, float(self.battery)
        m.kits_left = self.kits_left
        m.lines_done, m.lines_total = self.lines_done, len(self.lines)
        m.targets_confirmed = len(self.targets.confirmed())
        m.targets_served = len(self.served_ids) if self.gcs else sum(t.served for t in self.targets.targets)
        if self.pos is not None and self.origin is not None:
            m.lat, m.lon = enu_to_geo(float(self.pos[0]), float(self.pos[1]), *self.origin)
            m.height_agl_m = float(self.pos[2] - self.ground_z()) if self.home is not None else float("nan")
        else:
            m.lat = m.lon = float("nan")
            m.height_agl_m = float("nan")
        m.search_done = self.search_done
        m.heading_deg, m.battery_v = float(self.heading_deg), float(self.battery_v)
        m.pad_request = bool(self.gcs and self.pad_request)
        m.current_target = int(self.current_gid) if (self.gcs and self.current_gid is not None) else -1
        self.status_pub.publish(m)

    def publish_targets(self):
        """Every confirmed target, every 2 s (a lost message costs nothing)."""
        if self.origin is None:
            return
        for t in self.targets.confirmed():
            m = TargetReport()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drone, m.id, m.size_m, m.frames = self.drone, int(t.id), float(t.size_m), min(len(t.frames), 65535)
            m.lat, m.lon = enu_to_geo(float(t.xy[0]), float(t.xy[1]), *self.origin)
            self.target_pub.publish(m)

    def report_delivery(self, tg, state, err):
        m = DeliveryReport()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drone, m.target_id, m.state, m.kits_left = self.drone, int(tg.id), int(state), self.kits_left
        m.image_error_m = float(err) if err == err and err != float("inf") else -1.0
        self.delivery_pub.publish(m)

    # --- mission steps --------------------------------------------------------
    def connect(self):
        self.set_task("waiting", "MAVROS, telemetry, EKF origin, home")
        self.wait_until(lambda: self.state.connected, 120, "MAVROS connected")
        self.call(self.stream_cli, StreamRate.Request(stream_id=0, message_rate=self.stream_hz, on_off=True))
        end = self.now() + 120
        while self.now() < end and (self.pos is None or self.origin is None or self.home is None):
            for mid, have in ((MSG_ID_GPS_GLOBAL_ORIGIN, self.origin), (MSG_ID_HOME_POSITION, self.home)):
                if have is None:
                    self.command_long(MAV_CMD_REQUEST_MESSAGE, mid)
            self.spin_for(2.0)
        if self.pos is None or self.origin is None or self.home is None:
            raise MissionFailed("no local position / EKF origin / home after 120 s")
        self.note(f"EKF origin {self.origin[0]:.7f}, {self.origin[1]:.7f}; home {np.round(self.home, 2).tolist()}")

    def plan(self, latlon=None):
        if latlon is None:
            latlon = read_kml_polygon(self.kml)
        self.poly = np.array([geo_to_enu(lat, lon, *self.origin) for lat, lon in latlon])
        self.lines = coverage.plan_lines(self.poly, self.swath_w, self.spacing, start=self.pos[:2])
        d = self.lines[0][1] - self.lines[0][0]
        self.yaw = math.atan2(d[1], d[0])          # nose along the lines, the whole search
        self.path_m = coverage.path_length(self.lines, start=self.pos[:2], end=self.home[:2])
        self.note(f"plan: {len(self.lines)} lines, spacing {self.spacing:.1f} m, swath {self.swath_w:.1f} x "
                  f"{self.swath_l:.1f} m, search path {self.path_m:.0f} m incl. transit")

    def wait_pad(self, why):
        """Two-drone mode: ask the GCS for the shared launch pad and wait (holding position
        if airborne) until it clears this drone. ABORT / RECALL still interrupt."""
        if not self.gcs:
            return
        self.pad_request = True
        if self.state.armed:
            self.setpoint(self.pos[:2], self.pos[2])
        if not (self.assignment is not None and self.assignment.pad_clear):
            self.set_task("standby", why)
            self.wait_until(lambda: self.assignment is not None and self.assignment.pad_clear, 3600, why)

    def takeoff(self):
        self.wait_pad("waiting for the GCS to clear the launch pad")
        self.set_task("takeoff", f"to {self.alt:.0f} m")
        end = self.now() + 120
        while not self.state.armed:
            if self.now() > end:
                raise MissionFailed("could not arm in 120 s")
            if self.state.mode != "GUIDED":
                self.set_mode("GUIDED")
            r = self.call(self.arm_cli, CommandBool.Request(value=True))
            if r and r.success:
                self.wait_until(lambda: self.state.armed, 5.0, "armed")
            else:
                self.spin_for(2.0)
        self.flying_guided = True
        if self.t0 is None:
            self.t0 = self.now()
        r = self.call(self.tol_cli, CommandTOL.Request(altitude=float(self.alt)))
        if not (r and r.success):
            raise MissionFailed("takeoff refused")
        z = self.ground_z() + self.alt
        self.wait_until(lambda: self.pos[2] >= z - 1.0, 120, f"search altitude {self.alt:.0f} m")
        self.pad_request = False
        self.sp = None

    def search(self):
        z = self.ground_z() + self.alt
        for i in range(self.lines_done, len(self.lines)):    # resumes after a GCS-link hold
            a, b = self.lines[i]
            self.set_task("search", f"line {i + 1}/{len(self.lines)}")
            self.fly_to(a, z, self.search_arrive, self.leg_timeout(a, z), f"line {i + 1} start")
            self.fly_to(b, z, self.search_arrive, self.leg_timeout(b, z), f"line {i + 1} end")
            self.lines_done = i + 1
        self.t_search_done = self.now()
        self.search_done = True
        c = self.targets.confirmed()
        self.note(f"search done: {len(c)} confirmed targets ({len(self.targets.targets)} candidates)")

    def deliver_all(self):
        while True:
            todo = self.targets.unserved()
            todo = [t for t in todo if not getattr(t, "failed", False)]
            if not todo:
                return
            if self.kits_left == 0:
                self.go_home_and_land("out of kits")
                self.reload()
                self.takeoff()
                continue
            here = self.pos[:2]
            tg = min(todo, key=lambda t: np.linalg.norm(t.xy - here))
            self.deliver(tg)

    def deliver(self, tg):
        if self.drop_h is None:
            raise MissionFailed("delivery.drop_height_m is not set (TO CONFIRM in config/mission.yaml)")
        gz = self.ground_z()
        za, zd = gz + self.alt, gz + float(self.drop_h)
        label = f"target {tg.id} at ({tg.xy[0]:.1f}, {tg.xy[1]:.1f}), {len(tg.frames)} frames"
        self.current_gid = tg.id       # the GCS must not hand this person to anyone else from now on
        self.set_task("deliver", label)
        # Lying person (long on the ground): aim at the torso. Anyone else: drop
        # beside them, on the side we come from (no extra flying). Vamshi 2026-12-06.
        come_from = self.pos[:2] - tg.xy
        n = float(np.linalg.norm(come_from))
        self.aim_dir = come_from / n if n > 1e-3 else np.array([1.0, 0.0])
        self.cur_offset = 0.0 if tg.size_m >= self.lying_size else self.aim_offset
        aim = tg.xy + self.cur_offset * self.aim_dir
        label += f", size {tg.size_m:.2f} m -> {'torso' if self.cur_offset == 0 else f'{self.cur_offset} m beside'}"
        self.fly_to(aim, za, self.deliver_arrive, self.leg_timeout(aim, za), f"above {label}")
        self.target_setpoint, self.recent, self.last_lock_t = tg, [], None
        try:
            self.set_task("descend", label)
            self.fly_to(aim, zd, self.deliver_arrive, self.leg_timeout(aim, zd), f"drop height beside {label}")
            self.set_task("align", label)
            ok, err = self.align(tg, zd)
            if not ok:
                tg.failed = True
                self.note(f"no release over {label}: {err}", "warn")
                if self.gcs:
                    self.report_delivery(tg, DeliveryReport.STATE_FAILED, float("inf"))
                return
            self.release(tg, err)
            if self.gcs:
                self.served_ids.add(tg.id)
                self.report_delivery(tg, DeliveryReport.STATE_SERVED, err)
        finally:
            self.target_setpoint = None
            self.current_gid = None
            # After an ABORT or RECALL the drone must not climb back to search altitude:
            # the handler in run() decides what happens next.
            if not issubclass(sys.exc_info()[0] or type(None), STOPS):
                self.setpoint(self.pos[:2], za)
                self.set_task("climb", f"to {self.alt:.0f} m")
                self.wait_until(lambda: self.pos[2] >= za - 1.0, 60, "climb back")

    def align(self, tg, zd):
        """Line up on the person the camera sees now (visual lock), not only the
        stored target position. Person estimate = mean of the last ~0.5 s of
        detections of this target; aim point = estimate + aim_offset_m beside it;
        aligned = drone within align_tolerance_m of the aim point for
        align_settle_s with a fresh lock. Never release blind."""
        start = self.now()
        settled_since = None
        err = float("inf")
        while self.now() - start < self.align_timeout:
            self.check_command()
            rclpy.spin_once(self, timeout_sec=0.05)
            t = self.now()
            fresh = self.last_lock_t is not None and t - self.last_lock_t < 0.5
            if not fresh:
                settled_since = None
                continue
            pts = [xy for ts, xy in self.recent[-15:]]
            est = np.mean(pts, axis=0)
            aim = est + self.cur_offset * self.aim_dir
            self.setpoint(aim, zd)
            err = float(np.linalg.norm(self.pos[:2] - aim))
            if err <= self.align_tol:
                settled_since = settled_since or t
                if t - settled_since >= self.align_settle:
                    return True, err
            else:
                settled_since = None
        return False, ("no visual lock" if self.last_lock_t is None else f"not aligned (last error {err:.2f} m)")

    def release(self, tg, err):
        k = self.next_kit
        servo = self.first_servo + k
        if not self.command_long(MAV_CMD_DO_SET_SERVO, servo, self.release_pwm):
            raise MissionFailed(f"DO_SET_SERVO {servo} refused")
        self.spin_for(1.0)
        self.command_long(MAV_CMD_DO_SET_SERVO, servo, self.closed_pwm)
        tg.served = True
        self.next_kit += 1
        self.kits_left -= 1
        self.note(f"released kit {k} (SERVO{servo}) over target {tg.id}, image error {err:.2f} m, "
                  f"{self.kits_left} kits left")

    # --- under the GCS (Phase 6) ---------------------------------------------
    def wait_for_assignment(self, what, cond, timeout=3600.0):
        """Wait (in sim time) for an assignment that satisfies cond; ABORT / RECALL still interrupt."""
        self.set_task("standby", what)
        self.wait_until(lambda: self.assignment is not None and cond(self.assignment), timeout, what)

    def pending_deliveries(self):
        return [t for t in self.assigned.values() if not (t.served or t.failed)]

    def serve_assigned(self):
        """Deliver what the GCS assigns, nearest first, until a command stops it. Out of kits
        with deliveries left: home, reload, relaunch (as in Phase 5). Nothing to do: stand by
        (in the air) for a new assignment."""
        while True:
            todo = self.pending_deliveries()
            if not todo:
                self.wait_for_assignment("no deliveries; waiting for the GCS", lambda a: bool(self.pending_deliveries()))
                continue
            if self.kits_left == 0:
                self.go_home_and_land("out of kits")
                self.reload()
                self.takeoff()
                continue
            here = self.pos[:2]
            self.deliver(min(todo, key=lambda t: np.linalg.norm(t.xy - here)))

    def run_gcs(self):
        self.connect()
        self.wait_for_assignment("waiting for the GCS to assign an area",
                                 lambda a: len(a.area_lat) >= 3 or a.deliveries)
        a = self.assignment
        alt = float(a.search_alt_m) if a.search_alt_m > 0 else self.search_cfg_alt
        try:
            self.use_altitude(alt)
        except ValueError as e:
            raise MissionFailed(str(e))
        if len(a.area_lat) >= 3:
            self.plan(list(zip(a.area_lat, a.area_lon)))
        else:
            self.yaw = 0.0
            self.path_m = 0.0
            self.search_done = True        # nothing to search
        self.set_rtl_height()
        while True:
            try:
                if not self.state.armed:
                    self.takeoff()
                if self.lines and not self.search_done:
                    self.search()
                self.serve_assigned()          # returns only through an exception
            except GcsLost:
                self.hold_for_gcs()

    def hold_for_gcs(self):
        """GCS link lost while flying: stop, climb straight up to our layer (never down) and
        hold there until a message from the GCS arrives. No take-off or landing without it:
        the launch pad needs the GCS. The autopilot's failsafes (battery RTL) still act."""
        lost_at = self.last_gcs_t
        self.holding_for_gcs = True
        self.pad_request = False
        try:
            za = max(self.ground_z() + self.alt, float(self.pos[2]))
            self.setpoint(self.pos[:2], za)
            self.set_task("gcs lost", f"nothing from the GCS for {self.now() - lost_at:.0f} s: holding at "
                          f"{za - self.ground_z():.0f} m until the link is back")
            self.wait_until(lambda: self.last_gcs_t is not None and self.last_gcs_t > lost_at, 7200, "the GCS link")
        finally:
            self.holding_for_gcs = False
        self.note(f"GCS link back after {self.now() - lost_at:.0f} s; carrying on")

    def handle_command(self, cmd):
        """ABORT: hold where we are, release nothing, wait for a RECALL. RECALL: home and land."""
        self.cmd_seen = cmd
        if cmd == Assignment.COMMAND_ABORT:
            if self.state.armed:
                self.set_task("aborted", "holding position; waiting for a recall")
                self.setpoint(self.pos[:2], self.pos[2])
                self.wait_until(lambda: self.command == Assignment.COMMAND_RECALL, 7200, "a recall after the abort")
                self.cmd_seen = Assignment.COMMAND_RECALL
            else:
                self.set_task("aborted", "on the ground")
                return
        if self.state.armed:
            self.go_home_and_land("recalled")

    def go_home_and_land(self, why):
        self.wait_pad("waiting for the launch pad to be clear")
        self.set_task("return", why)
        za = self.ground_z() + self.alt
        if self.pos[2] < za - 1.0:         # low (delivering): straight up to our layer first, so we
            self.fly_to(self.pos[:2].copy(), za, self.search_arrive, 90, "own layer")   # never cross another one sideways
        self.fly_to(self.home[:2], za, self.search_arrive, self.leg_timeout(self.home[:2], za), "above home")
        self.flying_guided = False         # from here the autopilot lands it (LAND), by our request
        self.set_mode("LAND")
        self.wait_until(lambda: not self.state.armed, 180, "landing and disarm")
        self.pad_request = False
        self.sp = None
        self.note("landed")

    def reload(self):
        if self.reload_s is None:
            raise MissionFailed("reload.time_s is not set (TO CONFIRM in config/mission.yaml)")
        self.set_task("reload", f"waiting {self.reload_s} s for the kits to be loaded")
        t = self.now()
        self.wait_until(lambda: self.now() - t >= float(self.reload_s), float(self.reload_s) + 5, "reload time")
        self.kits_left, self.next_kit = self.kits_total, 0
        self.note("reload done")

    def run(self):
        result = {"drone": self.drone, "ok": False}
        try:
            if self.gcs:
                try:
                    self.run_gcs()
                except Interrupted as e:
                    self.handle_command(e.command)
                self.set_task("done", "stopped by the GCS")
            else:
                self.connect()
                self.plan()
                self.set_rtl_height()
                self.takeoff()
                self.search()
                if self.stop_after != "search":
                    self.deliver_all()
                self.go_home_and_land("mission done" if self.stop_after != "search" else "search only (stop_after)")
                self.set_task("done")
            result["ok"] = True
        except TakenOver as e:
            result["error"] = str(e)
            self.hands_off(e.mode)
        except (Interrupted, GcsLost) as e:      # a second command or a link loss while handling a command
            self.set_task("failed", f"{type(e).__name__}: {e}")
            result["error"] = str(e)
            self.safe_return(str(e))
        except MissionFailed as e:
            self.set_task("failed", str(e))
            result["error"] = str(e)
            self.safe_return(str(e))
        result.update(self.summary())
        if self.out:
            (self.out / f"mission_{self.drone}.json").write_text(json.dumps(result, indent=1))
        self.publish_status()
        return result

    def hands_off(self, mode):
        """The autopilot (failsafe) or the pilot has the drone: send nothing, report, wait for
        it to land. Never switch back to GUIDED."""
        self.flying_guided = False
        self.sp = None
        self.pad_request = False
        self.set_task("override", f"autopilot in {mode} (failsafe or pilot): hands off until landed")
        while self.state.armed:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.note("landed under autopilot control")

    def safe_return(self, why):
        """After a failure: fly home on our own layer and land through the launch pad (the
        GCS keeps the drones apart there); if that fails as well, ArduPilot RTL, which also
        returns on our layer (RTL_ALT_M) but lands without asking for the pad."""
        if not self.state.armed:
            return
        link_ok = not self.gcs or (self.last_gcs_t is not None and self.now() - self.last_gcs_t <= self.gcs_lost_s)
        try:
            # Under the GCS the pad needs a live link; without one, straight to RTL.
            if self.flying_guided and self.state.mode == "GUIDED" and self.home is not None and link_ok:
                self.cmd_seen = self.command          # a pending command must not stop the return
                self.go_home_and_land(f"after failure: {why}"[:100])
                return
        except TakenOver as e:
            self.hands_off(e.mode)
            return
        except Exception as e:                        # MissionFailed, the link lost on the way, a new command
            self.note(f"own return failed ({type(e).__name__}: {e}); handing over to ArduPilot RTL", "warn")
        try:
            self.flying_guided = False
            self.set_mode("RTL")
            self.hands_off("RTL")
        except MissionFailed:
            pass

    def summary(self):
        return {
            "lines": [[a.round(2).tolist(), b.round(2).tolist()] for a, b in self.lines],
            "lines_done": self.lines_done,
            "spacing_m": round(self.spacing, 2), "swath_m": [round(self.swath_w, 2), round(self.swath_l, 2)],
            "planned_search_path_m": round(getattr(self, "path_m", 0.0), 1),
            "flown_m": round(self.flown_m, 1),
            "t_takeoff": self.t0, "t_search_done": getattr(self, "t_search_done", None), "t_end": self.now(),
            "targets": [{"id": t.id, "xy": t.xy.round(3).tolist(), "frames": len(t.frames),
                         "confirmed": len(t.frames) >= self.targets.min_frames, "served": t.served,
                         "failed": getattr(t, "failed", False), "first_t": t.first_t,
                         "size_m": round(t.size_m, 2)} for t in self.targets.targets],
            "kits_left": self.kits_left,
            "log": self.log_rows,
        }


def main():
    rclpy.init()
    try:
        node = Mission()
    except ValueError as e:
        print(f"mission: {e}", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(2)
    try:
        res = node.run()
    except KeyboardInterrupt:
        res = {"ok": False}
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if res.get("ok") else 1)
