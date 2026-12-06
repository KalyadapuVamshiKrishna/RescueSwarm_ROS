"""Delivery judge (SIM ONLY): where did each kit land, relative to the people?

Listens to /sim/kit_events (from kit_manager) and each drone's MAVROS state.
For every "landed" kit: the horizontal distance from the kit's centre to the
nearest person (truth.json position). A kit within `rules.delivery_accuracy_m`
serves that person; the first kit to do so counts, later ones are "extra".
A kit farther than that from everyone is "wasted".

Mission time = SIM_SPEC metrics "start to last landing": from the first arming
of any drone to the last disarm after which every drone stays disarmed.

Writes <out_dir>/judge.json after every change, and publishes the same JSON on
/sim/judge (latched).
"""
import json
import os
from pathlib import Path

import numpy as np
import rclpy
import yaml
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from rs_sim_tools.kit_manager import EVENT_QOS


def score(people, kits, accuracy):
    """people: [{id, x, y}], kits: [{drone, kit, xyz, t}] in landing order.
    Returns (per-person results, per-kit results)."""
    served = {}
    kit_rows = []
    for kt in kits:
        x, y = kt["xyz"][:2]
        dists = [(float(np.hypot(p["x"] - x, p["y"] - y)), p["id"]) for p in people]
        d, pid = min(dists) if dists else (float("inf"), None)
        if d <= accuracy and pid not in served:
            verdict = "served"
            served[pid] = {"error_m": round(d, 3), "drone": kt["drone"], "kit": kt["kit"], "t": kt["t"]}
        elif d <= accuracy:
            verdict = "extra"
        else:
            verdict = "wasted"
        kit_rows.append({**kt, "nearest": pid, "dist_m": round(d, 3), "verdict": verdict})
    per_person = [{"id": p["id"], "pose": p.get("pose"), **served.get(p["id"], {"error_m": None})} for p in people]
    return per_person, kit_rows


class Judge(Node):
    def __init__(self):
        super().__init__("judge")
        root = Path(self.declare_parameter("project_root", os.environ.get("RS_PROJECT_ROOT", "")).value)
        truth_file = self.declare_parameter("truth_file", "").value
        drones = list(self.declare_parameter("drones", ["drone1"]).value)
        out_dir = self.declare_parameter("out_dir", "").value
        if not truth_file:
            raise ValueError("truth_file is required")
        truth = json.load(open(truth_file))
        mission = yaml.safe_load(open(root / "config/mission.yaml"))
        sim = yaml.safe_load(open(root / "config/sim.yaml"))
        self.accuracy = float(mission["rules"]["delivery_accuracy_m"])
        self.cap = float(mission["rules"]["time_cap_s"])
        self.target = float(mission["rules"]["time_target_s"])
        self.people = truth["people"]
        self.out = Path(out_dir) / "judge.json" if out_dir else None
        self.kits = []
        self.events = []
        self.armed = {d: False for d in drones}
        self.t_start = None
        self.t_last_disarm = None
        self.pub = self.create_publisher(String, "/sim/judge", EVENT_QOS)
        self.create_subscription(String, "/sim/kit_events", self.on_event, EVENT_QOS)
        for d in drones:
            ns = sim["drones"][d]["ros_namespace"].rstrip("/")
            self.create_subscription(State, f"{ns}/mavros/state", lambda m, d=d: self.on_state(d, m),
                                     qos_profile_sensor_data)
        self.write()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, drone, msg):
        was = self.armed[drone]
        self.armed[drone] = msg.armed
        if msg.armed and not was:
            if self.t_start is None:
                self.t_start = self.now()
            self.write()
        elif was and not msg.armed:
            self.t_last_disarm = self.now()
            self.write()

    def on_event(self, msg):
        ev = json.loads(msg.data)
        self.events.append(ev)
        if ev["type"] == "landed":
            self.kits.append({"drone": ev["drone"], "kit": ev["kit"], "xyz": ev["xyz"], "t": ev["t"],
                              "at_rest": ev.get("at_rest")})
        self.write()

    def write(self):
        per_person, kit_rows = score(self.people, self.kits, self.accuracy)
        errs = [p["error_m"] for p in per_person if p["error_m"] is not None]
        all_landed = not any(self.armed.values())
        mission_time = (self.t_last_disarm - self.t_start
                        if self.t_start is not None and self.t_last_disarm is not None and all_landed else None)
        res = {
            "people_total": len(self.people),
            "people_served": len(errs),
            "delivery_error_m": {"max": max(errs) if errs else None,
                                 "mean": round(float(np.mean(errs)), 3) if errs else None},
            "kits_landed": len(kit_rows),
            "kits_wasted": sum(k["verdict"] == "wasted" for k in kit_rows),
            "kits_extra": sum(k["verdict"] == "extra" for k in kit_rows),
            # A reload counts when a kit is released after it (refilling after the
            # final landing is not a mission reload).
            "reloads": sum(e["type"] == "reload" and any(f["type"] == "release" and f["t"] > e["t"]
                                                          for f in self.events) for e in self.events),
            "mission_start_t": self.t_start,
            "mission_end_t": self.t_last_disarm if all_landed else None,
            "mission_time_s": round(mission_time, 2) if mission_time is not None else None,
            "time_cap_s": self.cap,
            "time_target_s": self.target,
            "accuracy_m": self.accuracy,
            "people": per_person,
            "kits": kit_rows,
        }
        s = json.dumps(res, indent=1)
        self.pub.publish(String(data=s))
        if self.out:
            tmp = self.out.with_suffix(".tmp")
            tmp.write_text(s)
            tmp.replace(self.out)


def main():
    rclpy.init()
    node = Judge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.write()
        node.destroy_node()
        rclpy.try_shutdown()
