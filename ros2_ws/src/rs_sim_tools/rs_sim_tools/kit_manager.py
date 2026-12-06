"""Kit release and reload in Gazebo, for one drone (SIM ONLY).

Stands in for the real latch and the people reloading the pod:

* Release. rs_drone opens a latch the way the real drone would: MAV_CMD_DO_SET_SERVO
  on the kit's servo output (drone.yaml payload). This node watches the autopilot's
  servo outputs (<ns>/mavros/rc/out); when kit k's output rises past the middle of
  closed_pwm..release_pwm it detaches kit k's joint in Gazebo, and the kit falls.
* Landing. Once a released kit has stopped moving (speed < REST_SPEED for REST_S)
  its true position is published as a "landed" event, for the judge.
* Reload. When the drone stands disarmed and still on the launch grid, kits that
  have landed are put back in their slots (teleported) and re-attached. The reload
  *time* is rs_drone's job (it waits reload.time_s before taking off again).

Events go to /sim/kit_events (std_msgs/String, one JSON object each) and to
<out_dir>/kit_events_<drone>.jsonl.

Reads Gazebo ground truth (kit and drone poses). Drone code must never use it.
"""
import json
import os
import subprocess
import threading
from pathlib import Path

import numpy as np
import rclpy
import yaml
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode
from mavros_msgs.msg import RCOut, State
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from std_msgs.msg import String

# Sim bookkeeping thresholds (not physical or mission numbers):
REST_SPEED = 0.05      # m/s: a kit slower than this is "at rest"
REST_S = 1.0           # s it must stay at rest before its position counts
REST_TIMEOUT_S = 30.0  # s after release: report the position even if still moving
DRONE_STILL = 0.05     # m/s: drone counts as standing still for a reload

EVENT_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def q_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_rot(q, v):
    return q_mul(q_mul(q, np.r_[0.0, v]), q_conj(q))[1:]


def point_in_polygon(p, poly):
    x, y = p
    inside = False
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x1 + (y - y1) * (x2 - x1) / (y2 - y1) > x:
            inside = not inside
    return inside


class Truth:
    """Latest pose/speed from a Gazebo Odometry topic (thread-safe)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.p = None
        self.q = None
        self.speed = None

    def cb(self, msg: Odometry):
        with self.lock:
            pp, oo, vv = msg.pose.position, msg.pose.orientation, msg.twist.linear
            self.p = np.array([pp.x, pp.y, pp.z])
            self.q = np.array([oo.w, oo.x, oo.y, oo.z])
            self.speed = float(np.linalg.norm([vv.x, vv.y, vv.z]))

    def get(self):
        with self.lock:
            return (None if self.p is None else self.p.copy(), None if self.q is None else self.q.copy(), self.speed)


class KitManager(Node):
    def __init__(self):
        super().__init__("kit_manager")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        self.drone = self.declare_parameter("drone", "drone1").value
        truth_file = self.declare_parameter("truth_file", "").value
        out_dir = self.declare_parameter("out_dir", "").value
        if not truth_file:
            raise ValueError("truth_file is required (the run's truth.json)")
        truth = json.load(open(truth_file))
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        pl = yaml.safe_load(open(root / "config/drone.yaml"))["payload"]
        self.n = int(yaml.safe_load(open(root / "config/mission.yaml"))["kit"]["count_per_drone"])
        self.ns = sim["drones"][self.drone]["ros_namespace"].rstrip("/")
        self.first_servo = int(pl["first_servo"])
        self.mid_pwm = (int(pl["closed_pwm"]) + int(pl["release_pwm"])) / 2
        self.grid = truth["launch"]["corners"]
        self.world = truth["scenario"]
        model = f"rs_quad_{self.drone}"
        self.log_file = open(Path(out_dir) / f"kit_events_{self.drone}.jsonl", "a") if out_dir else None

        self.gz = GzNode()
        self.drone_truth = Truth()
        self.gz.subscribe(Odometry, f"/sim{self.ns}/odometry", self.drone_truth.cb)
        self.kits = []
        for k in range(self.n):
            t = Truth()
            name = f"{model}_kit_{k}"
            self.gz.subscribe(Odometry, f"/model/{name}/odometry", t.cb)
            kit = {"k": k, "name": name, "truth": t, "state": "attached", "rel": None,
                   "released_t": None, "rest_since": None, "landed": None,
                   "detach": self.gz.advertise(f"/sim{self.ns}/kit_{k}/detach", Empty),
                   "attach": self.gz.advertise(f"/sim{self.ns}/kit_{k}/attach", Empty),
                   "gz_state": None}
            self.gz.subscribe(StringMsg, f"/sim{self.ns}/kit_{k}/state",
                              lambda m, kit=kit: kit.__setitem__("gz_state", m.data))
            self.kits.append(kit)
        self.prev_pwm = {}
        self.armed = None
        self.pub = self.create_publisher(String, "/sim/kit_events", EVENT_QOS)
        self.create_subscription(RCOut, f"{self.ns}/mavros/rc/out", self.on_rc, qos_profile_sensor_data)
        self.create_subscription(State, f"{self.ns}/mavros/state", self.on_state, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"{self.drone}: {self.n} kits, servos {self.first_servo}..{self.first_servo + self.n - 1}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, **kw):
        kw.update(drone=self.drone, t=round(self.now(), 3))
        s = json.dumps(kw)
        self.pub.publish(String(data=s))
        if self.log_file:
            self.log_file.write(s + "\n")
            self.log_file.flush()
        self.get_logger().info(s)

    def set_pose(self, name, p, q):
        """Teleport a model. Uses the gz CLI: a blocking gz-transport request from
        Python while our gz subscriber callbacks hold the interpreter deadlocks
        until timeout (seen 2026-12-06)."""
        req = (f'name: "{name}", position: {{x: {p[0]:.4f}, y: {p[1]:.4f}, z: {p[2]:.4f}}}, '
               f'orientation: {{w: {q[0]:.6f}, x: {q[1]:.6f}, y: {q[2]:.6f}, z: {q[3]:.6f}}}')
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose",
                            "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                           capture_output=True, text=True, timeout=10)
        return "data: true" in r.stdout

    def on_state(self, msg: State):
        self.armed = msg.armed

    def on_rc(self, msg: RCOut):
        for kit in self.kits:
            ch = self.first_servo + kit["k"] - 1
            if ch >= len(msg.channels):
                continue
            pwm = msg.channels[ch]
            prev = self.prev_pwm.get(ch, 0)
            self.prev_pwm[ch] = pwm
            if pwm >= self.mid_pwm > prev:
                if kit["state"] != "attached":
                    self.event(type="release_ignored", kit=kit["k"], reason=f"kit is {kit['state']}")
                    continue
                p, _, _ = self.drone_truth.get()
                kit["detach"].publish(Empty())
                kit.update(state="falling", released_t=self.now(), rest_since=None, landed=None)
                self.event(type="release", kit=kit["k"], servo=ch + 1, pwm=int(pwm),
                           drone_xyz=None if p is None else [round(float(v), 3) for v in p])

    def tick(self):
        dp, dq, dspeed = self.drone_truth.get()
        # Learn each kit's slot (pose relative to the drone) while it is attached at start.
        for kit in self.kits:
            if kit["rel"] is None and kit["state"] == "attached" and dp is not None:
                kp, kq, _ = kit["truth"].get()
                if kp is not None:
                    kit["rel"] = (q_rot(q_conj(dq), kp - dp), q_mul(q_conj(dq), kq))
        now = self.now()
        for kit in self.kits:
            if kit["state"] != "falling":
                continue
            kp, _, ks = kit["truth"].get()
            if kp is None or ks is None:
                continue
            if ks < REST_SPEED:
                kit["rest_since"] = kit["rest_since"] or now
            else:
                kit["rest_since"] = None
            rested = kit["rest_since"] is not None and now - kit["rest_since"] >= REST_S
            if rested or now - kit["released_t"] >= REST_TIMEOUT_S:
                kit["state"] = "landed"
                kit["landed"] = kp
                self.event(type="landed", kit=kit["k"], xyz=[round(float(v), 3) for v in kp],
                           at_rest=bool(rested), fall_s=round(now - kit["released_t"], 2))
        # Reload: disarmed, still, on the grid.
        if (self.armed is False and dp is not None and dspeed is not None and dspeed < DRONE_STILL
                and point_in_polygon(dp[:2], self.grid)):
            done = []
            for kit in self.kits:
                if kit["state"] == "landed" and kit["rel"] is not None:
                    rp, rq = kit["rel"]
                    p = dp + q_rot(dq, rp)
                    q = q_mul(dq, rq)
                    if self.set_pose(kit["name"], p, q):
                        kit["attach"].publish(Empty())
                        kit.update(state="attached", released_t=None, landed=None)
                        done.append(kit["k"])
                    else:
                        self.get_logger().warn(f"set_pose for {kit['name']} failed")
            if done:
                self.event(type="reload", kits=done, attached=sum(k["state"] == "attached" for k in self.kits))


def main():
    rclpy.init()
    node = KitManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        # Skip interpreter teardown: destroying the gz-transport node with live
        # Python subscriptions segfaults (exit -11) on this gz-transport13 build.
        os._exit(0)
