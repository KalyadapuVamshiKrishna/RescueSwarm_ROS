"""What the live dashboard shows, kept as plain Python (no ROS, no HTTP), so it
can be unit-tested. dashboard.py feeds it from ROS topics and serves
snapshot() as JSON to the browser page.

SIM ONLY: the snapshot also carries truth (true people, kit verdicts from the
judge). Read-only: nothing here talks to the drone.
"""
import math
import re
from collections import deque

import numpy as np

from rs_drone import coverage
from rs_drone.targets import TargetList

STATUS_WORDS = ("TO CONFIRM", "confirmed", "given", "provisional", "proposed", "derived", "default", "datasheet")

# Parameters shown on the dashboard: (file key, dotted path, label).
PARAMS = [
    ("mission", "search.altitude_m", "Search altitude (m)"),
    ("mission", "search.line_overlap", "Line side overlap"),
    ("mission", "search.arrive_radius_m", "Search waypoint radius (m)"),
    ("mission", "search.dedupe_radius_m", "Same-person radius (m)"),
    ("mission", "search.min_frames_per_target", "Frames to confirm a target"),
    ("mission", "delivery.drop_height_m", "Drop height (m)"),
    ("mission", "delivery.aim_offset_m", "Aim beside person (m)"),
    ("mission", "delivery.arrive_radius_m", "Delivery arrive radius (m)"),
    ("mission", "delivery.align_tolerance_m", "Align tolerance (m)"),
    ("mission", "delivery.align_settle_s", "Align settle (s)"),
    ("mission", "delivery.align_timeout_s", "Align timeout (s)"),
    ("mission", "kit.count_per_drone", "Kits per drone"),
    ("mission", "kit.mass_kg", "Kit mass (kg)"),
    ("mission", "reload.time_s", "Reload time (s)"),
    ("mission", "rules.delivery_accuracy_m", "Delivery accuracy rule (m)"),
    ("mission", "rules.time_cap_s", "Time cap (s)"),
    ("mission", "rules.time_target_s", "Time target (s)"),
    ("mission", "detector.mode", "Detector mode"),
    ("mission", "detector.miss_rate", "Detector miss rate"),
    ("mission", "detector.geo_noise_m", "Detector geotag noise (m)"),
    ("mission", "geofence.margin_m", "Geofence margin (m)"),
    ("drone", "flight_limits.wp_speed_ms", "Waypoint speed (m/s)"),
    ("drone", "flight_limits.climb_speed_ms", "Climb speed (m/s)"),
    ("drone", "flight_limits.descent_speed_ms", "Descent speed (m/s)"),
]


def dig(cfg, dotted):
    cur = cfg
    for k in dotted.split("."):
        if not isinstance(cur, dict) or k not in cur:
            raise KeyError(dotted)
        cur = cur[k]
    return cur


def status_word(yaml_text, dotted):
    """The status word (proposed, provisional, confirmed ...) written for a key in
    our config files: on the key's own line, else in the comment block just above
    it. '' when none is written."""
    lines = yaml_text.splitlines()
    found, depth, i = None, 0, 0
    # Walk down the nesting: find each part at a deeper indentation than its parent.
    for idx, part in enumerate(dotted.split(".")):
        pat = re.compile(rf"^(\s*){re.escape(part)}\s*:")
        while i < len(lines):
            m = pat.match(lines[i])
            i += 1
            if m and (len(m.group(1)) == 0 if idx == 0 else len(m.group(1)) >= depth):
                depth, found = len(m.group(1)) + 1, i - 1
                break
        else:
            return ""
    indent = depth - 1

    def word(text):
        low = text.lower()
        for w in STATUS_WORDS:
            if w.lower() in low:
                return w
        return ""

    # The key's own comment, then upwards through the comments above it and above
    # earlier keys of the same block (a comment often covers a group of keys).
    j = found
    while j >= 0:
        line = lines[j]
        stripped = line.strip()
        ind = len(line) - len(line.lstrip())
        if j != found and stripped and not stripped.startswith("#") and ind < indent:
            break                                   # reached the parent key
        if j == found or stripped.startswith("#") or ind == indent:
            w = word(line.split("#", 1)[1]) if "#" in line else ""
            if w:
                return w
        j -= 1
    return ""


def param_rows(configs, texts):
    """configs/texts: {"mission": dict/str, "drone": dict/str} -> [{label, key, value, status}]."""
    rows = []
    for f, key, label in PARAMS:
        try:
            value = dig(configs[f], key)
        except KeyError:
            continue
        rows.append({"label": label, "key": f"{f}.yaml {key}", "value": value,
                     "status": status_word(texts[f], key)})
    return rows


def search_geometry(mission_cfg, drone_cfg):
    """Camera swath and line spacing at the search altitude: the same formula as
    rs_drone mission.py (Mission.__init__), from the same config values.
    Returns (swath_w, swath_l, spacing) in metres."""
    alt = float(mission_cfg["search"]["altitude_m"])
    cam = drone_cfg["camera"]
    if cam.get("hfov_deg") is not None:
        hfov = math.radians(float(cam["hfov_deg"]))
    else:
        hfov = 2 * math.atan(cam["sensor_px"][0] * cam["pixel_size_um"] * 1e-6 / (2 * cam["focal_length_mm"] * 1e-3))
    W, H = (int(v) for v in cam["image_px"])
    fx = W / (2 * math.tan(hfov / 2))
    edge = float(mission_cfg["detector"]["edge_margin_px"])
    swath_w = (W - 2 * edge) / fx * alt
    swath_l = (H - 2 * edge) / fx * alt
    return swath_w, swath_l, swath_w * (1 - float(mission_cfg["search"]["line_overlap"]))


def yaw_from_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def r(v, n=2):
    return None if v is None else round(float(v), n)


class DashboardState:
    """Aggregates the live run. All times are sim seconds."""

    def __init__(self, drone, mission_cfg, drone_cfg, polygon=None, launch=None, people=None,
                 scenario="", params=None, history_s=300.0, max_events=300):
        self.drone = drone
        self.scenario = scenario
        self.polygon = None if polygon is None else np.asarray(polygon, float)
        self.launch = launch or []
        self.people = people or []
        self.params = params or []
        self.rules = mission_cfg["rules"]
        self.swath_w, self.swath_l, self.spacing = search_geometry(mission_cfg, drone_cfg)
        self.body_h = float(drone_cfg["airframe"]["landing_gear_height_m"]) + \
            float(drone_cfg["mass"]["rest_box_height_m"]) / 2
        self.targets = TargetList(float(mission_cfg["search"]["dedupe_radius_m"]),
                                  int(mission_cfg["search"]["min_frames_per_target"]))
        self.lines = []
        self.history_s = history_s
        self.t = 0.0
        self.status = None
        self.status_t = None
        self.mode, self.armed, self.connected = "", False, False
        self.battery = None
        self.pos = None            # local ENU (EKF), metres
        self.yaw = None
        self.vel = None
        self.home_z = None
        self.ground_z_guess = None  # pose z while still disarmed on the grid, minus body height
        self.truth = None
        self.path = []
        self.series = deque()       # (t, agl, speed_h)
        self.events = deque(maxlen=max_events)
        self.kit_events = []
        self.judge = None
        self.t_first_arm = None
        self.last_task = None
        self.last_confirmed = 0
        self.camera_t = None

    # --- inputs ----------------------------------------------------------------
    def event(self, kind, msg, t=None):
        self.events.append({"t": r(self.t if t is None else t, 1), "kind": kind, "msg": msg})

    def set_time(self, t):
        self.t = float(t)

    def on_status(self, s):
        """s: dict with the DroneStatus fields."""
        self.status, self.status_t = dict(s), self.t
        key = (s.get("task"), s.get("detail"))
        if key != self.last_task:
            self.last_task = key
            self.event("task", f"{s.get('task')}" + (f": {s.get('detail')}" if s.get("detail") else ""))
        bp = s.get("battery_pct")
        if bp is not None and bp >= 0:
            self.battery = float(bp)

    def on_state(self, mode, armed, connected=True):
        if mode != self.mode:
            self.event("mode", f"flight mode {self.mode} -> {mode}" if self.mode else f"flight mode {mode}")
        if armed != self.armed:
            self.event("armed", "armed" if armed else "disarmed")
            if armed and self.t_first_arm is None:
                self.t_first_arm = self.t
        self.mode, self.armed, self.connected = mode, bool(armed), bool(connected)

    def on_battery(self, pct):
        if pct is not None and pct == pct and pct >= 0:
            self.battery = float(pct)

    def on_home(self, z):
        self.home_z = float(z)

    def on_pose(self, x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
        p = np.array([x, y, z], float)
        if not self.armed and self.t_first_arm is None:
            self.ground_z_guess = float(z) - self.body_h
        self.yaw = yaw_from_quat(qx, qy, qz, qw)
        if not self.lines and self.polygon is not None and len(self.polygon) >= 3:
            # The drone plans from where it stands at take-off: the launch grid. Using
            # the grid centre keeps the line order right if the dashboard starts mid-flight.
            self.plan(np.mean(self.launch, axis=0) if len(self.launch) else p[:2])
        if not self.path or math.hypot(x - self.path[-1][0], y - self.path[-1][1]) >= 1.0:
            self.path.append([round(float(x), 2), round(float(y), 2)])
            if len(self.path) > 8000:
                self.path = self.path[::2]
        self.pos = p

    def on_velocity(self, vx, vy, vz):
        self.vel = (float(vx), float(vy), float(vz))

    def on_truth(self, x, y, z):
        self.truth = (float(x), float(y), float(z))

    def on_detections(self, t, xys):
        """One detector frame: t = image stamp, xys = [(x, y)] local metres."""
        for xy in xys:
            self.targets.add(xy, t)
        n = len(self.targets.confirmed())
        if n > self.last_confirmed:
            self.last_confirmed = n
            self.event("target", f"{n} target(s) confirmed (dashboard's copy of the drone's dedupe)")

    def on_kit_event(self, ev):
        self.kit_events.append(ev)
        typ = ev.get("type")
        t = ev.get("t")
        if typ == "release":
            self.event("kit", f"kit {ev.get('kit')} released", t)
        elif typ == "landed":
            xyz = ev.get("xyz") or [0, 0, 0]
            self.event("kit", f"kit {ev.get('kit')} landed at ({xyz[0]:.1f}, {xyz[1]:.1f})", t)
        elif typ == "reload":
            self.event("kit", f"reload: kits {ev.get('kits')} back on the drone ({ev.get('attached')} attached)", t)
        else:
            self.event("kit", f"{typ}: {ev}", t)

    def on_judge(self, j):
        old = self.judge or {}
        self.judge = j
        if (j.get("people_served"), j.get("kits_landed"), j.get("mission_time_s")) != \
                (old.get("people_served"), old.get("kits_landed"), old.get("mission_time_s")):
            msg = f"judge: {j.get('people_served')}/{j.get('people_total')} served, " \
                  f"{j.get('kits_landed')} kits landed, {j.get('kits_wasted')} wasted"
            if j.get("mission_time_s") is not None:
                msg += f", mission time {j['mission_time_s']:.0f} s"
            self.event("judge", msg)

    def plan(self, start):
        try:
            self.lines = coverage.plan_lines(self.polygon, self.swath_w, self.spacing, start=start)
        except ValueError as e:
            self.lines = []
            self.event("info", f"could not compute the search lines: {e}")

    def tick(self):
        """Record one chart sample (call ~1 Hz)."""
        agl, sp = self.agl(), self.speed_h()
        if agl is not None or sp is not None:
            self.series.append((self.t, agl, sp))
        while self.series and self.series[0][0] < self.t - self.history_s:
            self.series.popleft()

    # --- derived -----------------------------------------------------------------
    def agl(self):
        """Height of the body above the launch ground, from the drone's own data:
        local z - (home z - body height above ground when landed), as mission.py.
        If the dashboard started mid-flight (no home, never saw the drone landed),
        falls back to the true height (sim, flat ground at z = 0)."""
        g = self.home_z - self.body_h if self.home_z is not None else self.ground_z_guess
        if self.pos is not None and g is not None:
            return float(self.pos[2] - g)
        return self.truth[2] if self.truth is not None else None

    def speed_h(self):
        if self.vel is None:
            return None
        return math.hypot(self.vel[0], self.vel[1])

    def mission_times(self):
        j = self.judge or {}
        start = j.get("mission_start_t") or self.t_first_arm
        # The judge also reports a time while the drone stands disarmed for a reload;
        # the mission is only over once the drone says done / failed.
        over = (self.status or {}).get("task") in ("done", "failed")
        end = j.get("mission_end_t") if over and j.get("mission_time_s") is not None else None
        elapsed = None
        if start is not None:
            elapsed = (end if end is not None else self.t) - start
        return {"start_t": r(start, 1), "end_t": r(end, 1), "elapsed_s": r(elapsed, 1),
                "cap_s": self.rules.get("time_cap_s"), "target_s": self.rules.get("time_target_s")}

    def snapshot(self):
        st = self.status or {}
        j = self.judge or {}
        kits = [{"kit": k.get("kit"), "x": r(k["xyz"][0]), "y": r(k["xyz"][1]), "verdict": k.get("verdict"),
                 "dist_m": k.get("dist_m"), "nearest": k.get("nearest")} for k in j.get("kits", [])]
        if not kits:  # no judge (yet): landed kits without a verdict
            kits = [{"kit": e.get("kit"), "x": r(e["xyz"][0]), "y": r(e["xyz"][1]), "verdict": None}
                    for e in self.kit_events if e.get("type") == "landed"]
        vz = self.vel[2] if self.vel else None
        return {
            "drone": self.drone,
            "scenario": self.scenario,
            "sim_time": r(self.t, 1),
            "map": {
                "polygon": None if self.polygon is None else self.polygon.round(2).tolist(),
                "launch": self.launch,
                "people": [{"id": p["id"], "pose": p.get("pose"), "x": r(p["x"]), "y": r(p["y"])} for p in self.people],
                "lines": [[np.round(a, 2).tolist(), np.round(b, 2).tolist()] for a, b in self.lines],
                "lines_done": st.get("lines_done", 0),
                "spacing_m": r(self.spacing), "swath_m": [r(self.swath_w), r(self.swath_l)],
                "path": self.path,
                "drone": None if self.pos is None else {"x": r(self.pos[0]), "y": r(self.pos[1]),
                                                        "yaw_deg": r(math.degrees(self.yaw or 0.0), 1)},
                "truth": None if self.truth is None else {"x": r(self.truth[0]), "y": r(self.truth[1])},
                "targets": [{"id": t.id, "x": r(t.xy[0]), "y": r(t.xy[1]), "frames": len(t.frames),
                             "confirmed": len(t.frames) >= self.targets.min_frames} for t in self.targets.targets],
                "kits": kits,
            },
            "status": {
                "task": st.get("task"), "detail": st.get("detail"),
                "age_s": r(self.t - self.status_t, 1) if self.status_t is not None else None,
                "mode": self.mode or st.get("mode"), "armed": self.armed, "connected": self.connected,
                "battery_pct": r(self.battery, 1),
                "kits_left": st.get("kits_left"),
                "lines_done": st.get("lines_done"), "lines_total": st.get("lines_total"),
                "targets_confirmed": st.get("targets_confirmed"), "targets_served": st.get("targets_served"),
                "agl_m": r(self.agl()), "speed_h_ms": r(self.speed_h()), "speed_v_ms": r(vz),
                "true_z_m": r(self.truth[2]) if self.truth else None,
            },
            "mission": self.mission_times(),
            "series": {"t": [r(s[0], 1) for s in self.series], "agl": [r(s[1]) for s in self.series],
                       "speed": [r(s[2]) for s in self.series], "window_s": self.history_s},
            # Kit events carry their own (earlier) time when replayed to a late dashboard.
            "events": sorted(self.events, key=lambda e: e["t"] or 0)[-120:],
            "judge": None if self.judge is None else {k: v for k, v in j.items() if k not in ("people", "kits")},
            "params": self.params,
            "camera_t": r(self.camera_t, 1),
        }
