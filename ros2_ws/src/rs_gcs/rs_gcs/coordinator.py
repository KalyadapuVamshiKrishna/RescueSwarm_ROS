"""The GCS brain (pure Python, no ROS): who searches what, who delivers to whom.

Inputs come from the ROS node (gcs_node.py) already in local metres:
    on_status(...)      a drone's DroneStatus (position, task, kits, search_done, ...)
    on_target(...)      a drone's TargetReport (a person it confirmed)
    on_delivery(...)    a drone's DeliveryReport (served / failed)
    on_operator(cmd)    "start", "abort" or "recall"
and `step(now)` returns the Assignments to send.

Life of a mission:
    idle     waiting for START (it also learns each drone's launch spot from its status)
    running  START: the area is split into equal halves (split.py), one per drone, and the
             drones search at staggered altitudes. As people are confirmed they are merged
             into one list (merge.py). A drone that has finished its search gets deliveries
             (allocate.py), including people the other drone found; the lists are recomputed
             every step, so work moves to whichever drone can do it soonest.
    recalled the mission is over (everyone served or given up, or the operator said RECALL):
             both drones fly home and land.
    aborted  ABORT: both drones hold position and release nothing until a RECALL.

A failed delivery (no visual lock) is tried again, preferably by the other drone, up to
coordination.delivery_max_attempts times.

Sim/real boundary: only what fits on the radio goes out (polygon, short lists) and only
what a drone reports comes in. No ground truth.
"""
from dataclasses import dataclass, field

import numpy as np

from rs_gcs import split
from rs_gcs.allocate import Costs, DroneView, allocate
from rs_gcs.merge import TargetBook

COMMAND_NONE, COMMAND_ABORT, COMMAND_RECALL = 0, 1, 2
# Seconds the whole picture must be quiet (searches done, nothing open, nobody busy) before
# the mission is declared complete: longer than the drones' 2 s target-report period, so a
# person confirmed in a drone's last seconds is not missed.
QUIET_S = 3.0
ACTIVE_TASKS_OFF = ("failed", "done", "aborted")


@dataclass
class DroneInfo:
    xy: np.ndarray = None
    home_xy: np.ndarray = None
    task: str = ""
    kits_left: int = 0
    search_done: bool = False
    current_target: int = -1
    armed: bool = False
    last_seen: float = None


@dataclass
class Assignment:
    """What to send one drone (the node turns it into an rs_interfaces/Assignment)."""
    drone: str
    seq: int
    command: int
    area: list                  # [(x, y)], empty = no search
    alt_m: float
    deliveries: list            # [(gid, (x, y), size_m)]

    def signature(self):
        return (self.command, tuple((round(x, 1), round(y, 1)) for x, y in self.area), round(self.alt_m, 1),
                tuple((g, round(p[0], 1), round(p[1], 1), round(s, 2)) for g, p, s in self.deliveries))


class Coordinator:
    def __init__(self, mission, drone_cfg, drones, area_xy):
        self.m = mission
        co = mission["coordination"]
        self.stagger = float(co["search_altitude_stagger_m"])
        self.resend_s = float(co["resend_s"])
        self.max_attempts = int(co["delivery_max_attempts"])
        self.base_alt = float(mission["search"]["altitude_m"])
        self.drones = list(drones)
        if len(self.drones) not in (1, 2):
            raise ValueError("the coordinator is defined for 1 or 2 drones")
        self.area = np.asarray(area_xy, float) if area_xy is not None else None
        self.info = {n: DroneInfo() for n in self.drones}
        self.book = TargetBook(float(mission["search"]["dedupe_radius_m"]))
        self.tstate = {}            # gid -> {"status", "attempts", "failed_by", "served_by"}
        self.alt = {n: self.base_alt + i * self.stagger for i, n in enumerate(self.drones)}
        self.areas = None           # {drone: polygon} once planned
        self.phase = "idle"
        self.alloc = {n: [] for n in self.drones}
        self.seq = {n: 0 for n in self.drones}
        self.sent = {}              # drone -> (signature, time sent)
        self.quiet_since = None
        self.events = []            # (time, text)
        self._now = 0.0
        self.costs = {n: Costs.from_config(mission, drone_cfg, self.alt[n]) for n in self.drones}

    # --- inputs ---------------------------------------------------------------
    def set_area(self, area_xy):
        """The operator loads the search area (before START only)."""
        if self.phase != "idle":
            raise ValueError(f"the area can only be changed before START (phase: {self.phase})")
        a = np.asarray(area_xy, float)
        if a.ndim != 2 or a.shape[1] != 2 or len(a) < 3:
            raise ValueError("the area needs at least 3 points")
        self.area = a
        self.areas = None
        self.log(f"area loaded: {len(a)} points, {split.area(a) / 10000:.2f} ha")

    # --- inputs: reports ------------------------------------------------------
    def log(self, text):
        self.events.append((round(self._now, 1), text))

    def on_status(self, name, xy, task, kits_left, search_done, current_target, armed, now):
        self._now = now
        d = self.info[name]
        if xy is not None:
            d.xy = np.asarray(xy, float)
            if d.home_xy is None and not armed:
                d.home_xy = d.xy.copy()          # where it stood before takeoff = its launch spot
        d.task, d.kits_left, d.search_done = task, int(kits_left), bool(search_done)
        d.current_target, d.armed, d.last_seen = int(current_target), bool(armed), now

    def on_target(self, name, rid, xy, size_m, frames, now):
        self._now = now
        gid, merges = self.book.update(name, rid, xy, size_m, frames)
        for dropped, survivor in merges:
            self._merge_state(dropped, survivor)
        if gid not in self.tstate:
            self.tstate[gid] = {"status": "open", "attempts": 0, "failed_by": set(), "served_by": None}
            self.log(f"new person {gid} at ({xy[0]:.1f}, {xy[1]:.1f}) from {name}")

    def _merge_state(self, dropped, survivor):
        a, b = self.tstate.pop(dropped, None), self.tstate.get(survivor)
        self.log(f"person {dropped} is person {survivor} (seen by both drones)")
        if a is None or b is None:
            if a is not None:
                self.tstate[survivor] = a
            return
        if a["status"] == "served" or b["status"] == "served":
            b["status"], b["served_by"] = "served", a["served_by"] or b["served_by"]
        b["attempts"] = max(a["attempts"], b["attempts"])
        b["failed_by"] |= a["failed_by"]

    def on_delivery(self, name, gid, served, now):
        self._now = now
        ts = self.tstate.get(gid)
        if ts is None:
            return
        if served:
            ts["status"], ts["served_by"] = "served", name
            self.log(f"person {gid} served by {name}")
        else:
            ts["attempts"] += 1
            ts["failed_by"].add(name)
            ts["status"] = "abandoned" if ts["attempts"] >= self.max_attempts else "open"
            self.log(f"delivery to person {gid} by {name} failed (attempt {ts['attempts']}): "
                     f"{'given up' if ts['status'] == 'abandoned' else 'will be retried'}")

    def on_operator(self, cmd, now):
        self._now = now
        if cmd == "start" and self.phase == "idle":
            self.phase = "running"
            self.log("operator: START")
            return True
        elif cmd == "abort" and self.phase in ("idle", "running"):
            self.phase = "aborted"
            self.log("operator: ABORT (drones hold, nothing is released)")
            return True
        elif cmd == "recall" and self.phase in ("idle", "running", "aborted"):
            self.phase = "recalled"
            self.log("operator: RECALL (drones fly home and land)")
            return True
        self.log(f"operator: {cmd} ignored in phase {self.phase}")
        return False

    # --- planning -------------------------------------------------------------
    def _plan_areas(self):
        if len(self.drones) == 1:
            self.areas = {self.drones[0]: self.area}
            return
        pa, pb, info = split.split_two(self.area)
        spots = [self.info[n].home_xy if self.info[n].home_xy is not None else self.info[n].xy for n in self.drones]
        mine = split.assign_pieces([pa, pb], spots)
        self.areas = dict(zip(self.drones, mine))
        self.log(f"area split at {info['cut_angle_deg']} deg: "
                 + ", ".join(f"{n} {split.area(p) / 10000:.3f} ha at {self.alt[n]:.0f} m" for n, p in self.areas.items()))

    def _ready(self, name):
        d = self.info[name]
        return d.search_done and d.xy is not None and d.task not in ACTIVE_TASKS_OFF

    def _plan_deliveries(self):
        open_ids = [g for g, t in self.tstate.items() if t["status"] == "open"]
        ready = [DroneView(n, self.info[n].xy,
                           self.info[n].home_xy if self.info[n].home_xy is not None else self.info[n].xy,
                           self.info[n].kits_left,
                           self.info[n].current_target if self.info[n].current_target in open_ids else None)
                 for n in self.drones if self._ready(n)]
        targets = {g: self.book.get(g).xy for g in open_ids}
        forbidden = {g: self.tstate[g]["failed_by"] for g in open_ids if self.tstate[g]["failed_by"]}
        costs = self.costs[self.drones[0]]
        alloc = allocate(ready, targets, costs, forbidden)
        self.alloc = {n: alloc.get(n, []) for n in self.drones}

    def _check_complete(self, now):
        quiet = (all(self.info[n].search_done for n in self.drones)
                 and not any(t["status"] == "open" for t in self.tstate.values())
                 and all(self.info[n].current_target < 0 for n in self.drones))
        if not quiet:
            self.quiet_since = None
            return
        self.quiet_since = self.quiet_since if self.quiet_since is not None else now
        if now - self.quiet_since >= QUIET_S:
            served = sum(t["status"] == "served" for t in self.tstate.values())
            self.phase = "recalled"
            self.log(f"mission complete: {served} of {len(self.tstate)} people served; recalling both drones")

    # --- outputs --------------------------------------------------------------
    def _assignment(self, name):
        if self.phase == "aborted":
            return Assignment(name, 0, COMMAND_ABORT, [], self.alt[name], [])
        if self.phase == "recalled":
            return Assignment(name, 0, COMMAND_RECALL, [], self.alt[name], [])
        area = [tuple(p) for p in self.areas[name]] if self.areas else []
        deliv = [(g, tuple(self.book.get(g).xy), self.book.get(g).size_m) for g in self.alloc[name]]
        return Assignment(name, 0, COMMAND_NONE, area, self.alt[name], deliv)

    def step(self, now):
        """Recompute and return the Assignments to publish now (new or changed ones at once,
        unchanged ones every resend_s)."""
        self._now = now
        if self.phase == "idle":
            return []
        if self.phase == "running" and self.area is None:
            self.phase = "idle"
            self.log("START ignored: no search area loaded")
            return []
        if self.phase == "running":
            if self.areas is None:
                if any(self.info[n].xy is None for n in self.drones):
                    return []                           # no position from a drone yet
                self._plan_areas()
            self._plan_deliveries()
            self._check_complete(now)
        out = []
        for n in self.drones:
            a = self._assignment(n)
            sig = a.signature()
            last = self.sent.get(n)
            if last is None or last[0] != sig:
                self.seq[n] += 1
                a.seq = self.seq[n]
                self.sent[n] = (sig, now)
                out.append(a)
            elif now - last[1] >= self.resend_s:
                a.seq = self.seq[n]
                self.sent[n] = (sig, now)
                out.append(a)
        return out

    def summary(self):
        return {"phase": self.phase,
                "areas": {n: p.round(2).tolist() for n, p in (self.areas or {}).items()},
                "areas_ha": {n: round(split.area(p) / 10000, 3) for n, p in (self.areas or {}).items()},
                "alt_m": self.alt,
                "people": {g: {"xy": self.book.get(g).xy.round(2).tolist(), "size_m": round(self.book.get(g).size_m, 2),
                               **{k: (sorted(v) if isinstance(v, set) else v) for k, v in t.items()}}
                           for g, t in self.tstate.items()},
                "alloc": self.alloc, "events": self.events}
