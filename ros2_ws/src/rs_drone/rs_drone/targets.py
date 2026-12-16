"""Turn many geotagged detections into one target per person (pure maths, no ROS).

One person is seen in ~50 camera frames per pass, and again from the next line
(20 % overlap). Each frame's geotag lands a few cm apart. Rule:
- a detection within `radius` of an existing target's centre joins it (the
  nearest one); otherwise it starts a new target;
- a target's position is the mean of its detections (more frames = better);
- two targets whose centres drift within `radius` of each other are merged;
- a target is *confirmed* (worth a kit) once it was seen in `min_frames` frames.
  One frame with two detections counts once;
- its ground size is the mean of the reported sizes (0 = unknown, not averaged).
"""
import numpy as np


class Target:
    __slots__ = ("id", "sum", "n", "frames", "first_t", "last_t", "served", "size_sum", "size_n", "failed")

    def __init__(self, tid, xy, t):
        self.id = tid
        self.sum = np.array(xy, float)
        self.n = 1
        self.frames = {t}
        self.first_t = self.last_t = t
        self.served = False
        self.failed = False
        self.size_sum, self.size_n = 0.0, 0

    @property
    def size_m(self):
        return self.size_sum / self.size_n if self.size_n else 0.0

    def add_size(self, size):
        if size and size > 0:
            self.size_sum += float(size)
            self.size_n += 1

    @property
    def xy(self):
        return self.sum / self.n

    def add(self, xy, t):
        self.sum += xy
        self.n += 1
        self.frames.add(t)
        self.last_t = max(self.last_t, t)

    def absorb(self, other):
        self.sum += other.sum
        self.n += other.n
        self.frames |= other.frames
        self.first_t = min(self.first_t, other.first_t)
        self.last_t = max(self.last_t, other.last_t)
        self.served = self.served or other.served
        self.size_sum += other.size_sum
        self.size_n += other.size_n


class TargetList:
    def __init__(self, radius, min_frames):
        if radius <= 0 or min_frames < 1:
            raise ValueError("radius must be > 0 and min_frames >= 1")
        self.radius = radius
        self.min_frames = min_frames
        self.targets = []
        self._next = 0

    def add(self, xy, t, size=0.0):
        """Add one detection (local metres) seen in the frame stamped t, with its ground
        size in metres (0 = unknown). Returns its target."""
        xy = np.asarray(xy, float)
        best, best_d = None, self.radius
        for tg in self.targets:
            d = np.linalg.norm(tg.xy - xy)
            if d <= best_d:
                best, best_d = tg, d
        if best is None:
            best = Target(self._next, xy, t)
            self._next += 1
            self.targets.append(best)
        else:
            best.add(xy, t)
        best.add_size(size)
        self._merge_near(best)
        return best

    def _merge_near(self, tg):
        for other in list(self.targets):
            if other is not tg and np.linalg.norm(other.xy - tg.xy) <= self.radius:
                tg.absorb(other)
                self.targets.remove(other)

    def confirmed(self):
        return [t for t in self.targets if len(t.frames) >= self.min_frames]

    def unserved(self):
        return [t for t in self.confirmed() if not t.served]
