"""Share the deliveries between the drones that are ready (pure maths, no ROS).

Goal (SIM_SPEC Phase 6): a drone that finishes its search starts delivering at once,
and the deliveries are balanced, so both drones finish at about the same time.

Method (proposed): greedy on estimated finish time. Every ready drone has a clock
(starts at 0, or at the end of the delivery it is busy with) and a position. Repeatedly
pick the (drone, person) pair that would FINISH earliest, give that person to that
drone, advance the drone's clock and position, and continue until everybody is
assigned. A drone with no kits left pays for the trip home, the reload and the
relaunch before its next person.

Time estimate for one delivery (all from config, formulas in `Costs`):
  travel   = distance / wp_speed
  handling = (search_alt - drop_height) / descent_speed        descend
           + (search_alt - drop_height) / climb_speed          climb back
           + align_settle + release time
The estimates only have to rank the choices, not predict seconds.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Costs:
    speed_ms: float            # flight_limits.wp_speed_ms
    handling_s: float          # per delivery, see module doc
    reload_s: float            # reload.time_s
    takeoff_s: float           # search_alt / climb_speed
    kits_total: int

    @classmethod
    def from_config(cls, mission, drone_cfg, search_alt_m):
        fl, dl = drone_cfg["flight_limits"], mission["delivery"]
        dz = max(float(search_alt_m) - float(dl["drop_height_m"]), 0.0)
        handling = dz / fl["descent_speed_ms"] + dz / fl["climb_speed_ms"] + float(dl["align_settle_s"]) + 1.0
        return cls(float(fl["wp_speed_ms"]), handling, float(mission["reload"]["time_s"]),
                   float(search_alt_m) / fl["climb_speed_ms"], int(mission["kit"]["count_per_drone"]))


@dataclass
class DroneView:
    name: str
    xy: np.ndarray              # where it is now
    home_xy: np.ndarray         # its launch spot (reload happens there)
    kits_left: int
    pinned: int = None          # GCS id of the delivery it is doing right now (stays with it)


def allocate(drones, targets, costs, forbidden=None):
    """drones: ready DroneViews. targets: {gid: xy} still to serve (including pinned ones).
    forbidden: {gid: {drone names}} that should not get that person (a failed attempt there)
    unless nobody else can. Returns {drone name: [gid, ...]} in service order."""
    forbidden = forbidden or {}
    out = {d.name: [] for d in drones}
    if not drones:
        return out
    clock, pos, kits = {}, {}, {}
    free = dict(targets)
    for d in drones:
        clock[d.name], pos[d.name], kits[d.name] = 0.0, np.asarray(d.xy, float), d.kits_left
        if d.pinned is not None and d.pinned in free:
            out[d.name].append(d.pinned)
            clock[d.name] = costs.handling_s
            pos[d.name] = np.asarray(free.pop(d.pinned), float)
            kits[d.name] = max(kits[d.name] - 1, 0)
    homes = {d.name: np.asarray(d.home_xy, float) for d in drones}

    def finish(name, xy):
        xy = np.asarray(xy, float)
        if kits[name] > 0:
            t = np.linalg.norm(pos[name] - xy) / costs.speed_ms
        else:   # home, reload, relaunch, out again
            t = ((np.linalg.norm(pos[name] - homes[name]) + np.linalg.norm(homes[name] - xy)) / costs.speed_ms
                 + costs.reload_s + costs.takeoff_s)
        return clock[name] + t + costs.handling_s

    while free:
        best = None
        for gid, xy in free.items():
            banned = forbidden.get(gid, set())
            names = [d.name for d in drones if d.name not in banned] or [d.name for d in drones]
            for name in names:
                f = finish(name, xy)
                if best is None or f < best[0]:
                    best = (f, name, gid)
        f, name, gid = best
        if kits[name] == 0:
            kits[name] = costs.kits_total
        kits[name] -= 1
        clock[name], pos[name] = f, np.asarray(free.pop(gid), float)
        out[name].append(gid)
    return out
