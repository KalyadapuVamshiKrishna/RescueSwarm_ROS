"""Merge both drones' confirmed people into one list (pure maths, no ROS).

Each drone sends a TargetReport for every person it confirmed, again every 2 s, with
its own id for that person. So a report is identified by (drone, drone's id) and a
repeat REPLACES the earlier one (it is never counted twice).

The GCS list has its own ids. Rules:
- a new report within `radius` of an existing GCS target joins it (same person, e.g.
  seen by both drones); otherwise it starts a new GCS target;
- a GCS target's position is the mean of its reports, weighted by the frames each
  report was built from; its size is the weighted mean of the known sizes;
- a drone's refined position never changes which GCS target it belongs to, except
  that two GCS targets that end up within `radius` of each other are merged (the
  lower id survives, `merges` tells the caller so it can move its own state).
`radius` is mission.yaml search.dedupe_radius_m (the drones use the same value).
"""
import numpy as np


class GlobalTarget:
    __slots__ = ("id", "keys", "xy", "size_m", "frames")

    def __init__(self, gid):
        self.id = gid
        self.keys = set()
        self.xy = np.zeros(2)
        self.size_m = 0.0
        self.frames = 0


class TargetBook:
    def __init__(self, radius):
        self.radius = float(radius)
        self.reports = {}        # (drone, id) -> (xy, size_m, frames)
        self.owner = {}          # (drone, id) -> GCS id
        self.targets = {}        # GCS id -> GlobalTarget
        self._next = 0

    def update(self, drone, rid, xy, size_m, frames):
        """Record one report. Returns (gid, merges): the GCS id of that person now, and
        [(dropped_gid, surviving_gid), ...] for targets that merged because of it."""
        key = (drone, int(rid))
        xy = np.asarray(xy, float)
        self.reports[key] = (xy, float(size_m), max(int(frames), 1))
        gid = self.owner.get(key)
        if gid is None:
            near = [t for t in self.targets.values() if np.linalg.norm(t.xy - xy) <= self.radius]
            if near:
                gid = min(near, key=lambda t: np.linalg.norm(t.xy - xy)).id
            else:
                gid = self._next
                self._next += 1
                self.targets[gid] = GlobalTarget(gid)
            self.owner[key] = gid
            self.targets[gid].keys.add(key)
        self._refresh(gid)
        merges = self._merge_close()
        for dropped, survivor in merges:
            if gid == dropped:
                gid = survivor
        return gid, merges

    def _refresh(self, gid):
        t = self.targets[gid]
        w = np.array([self.reports[k][2] for k in t.keys], float)
        pts = np.array([self.reports[k][0] for k in t.keys])
        t.xy = (pts * w[:, None]).sum(axis=0) / w.sum()
        sizes = np.array([self.reports[k][1] for k in t.keys])
        known = sizes > 0
        t.size_m = float((sizes[known] * w[known]).sum() / w[known].sum()) if known.any() else 0.0
        t.frames = int(w.sum())

    def _merge_close(self):
        merges = []
        while True:
            ids = sorted(self.targets)
            pair = next(((a, b) for i, a in enumerate(ids) for b in ids[i + 1:]
                         if np.linalg.norm(self.targets[a].xy - self.targets[b].xy) <= self.radius), None)
            if pair is None:
                return merges
            keep, drop = pair
            for key in self.targets[drop].keys:
                self.owner[key] = keep
            self.targets[keep].keys |= self.targets[drop].keys
            del self.targets[drop]
            self._refresh(keep)
            merges.append((drop, keep))

    def get(self, gid):
        return self.targets[gid]
