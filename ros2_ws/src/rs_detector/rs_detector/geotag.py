"""Pixel <-> flat-ground geometry for a downward camera (SIM_SPEC Phase 4).

Frames (all right-handed):
  world  local ENU metres: x east, y north, z up (MAVROS local frame; in the
         sim also Gazebo's world frame)
  body   FLU: x forward (nose), y left, z up (MAVROS base_link, Gazebo model)
  cam    Gazebo camera link: x along the view direction, y left, z up.
         Mounted at `mount` (body metres), pitched `pitch_down` about body y
         (90 deg = straight down, top of the image towards the nose).
  opt    optical frame used by the pinhole model: x right in the image,
         y down in the image, z along the view direction.

Pinhole model (K from camera_info):  u = fx * X/Z + cx,  v = fy * Y/Z + cy
Pixel to ground: the ray  C + t d  hits the flat ground z = z_g at
  t = (z_g - C_z) / d_z.
Formulas and a worked example: docs/learning/phase-4.md.
"""
import math

import numpy as np

# Columns are the optical axes written in the camera-link frame:
# x_opt = -y_cam (right), y_opt = -z_cam (down), z_opt = x_cam (forward).
R_CAM_OPT = np.array([[0.0, 0.0, 1.0],
                      [-1.0, 0.0, 0.0],
                      [0.0, -1.0, 0.0]])

# ArduPilot's lat/lon <-> metres formula (AP_Common/Location.cpp): sphere of
# radius 6 378 100 m, longitude scaled by cos(mean latitude). Same as
# tools/geo.py; ArduPilot uses it itself, so geotags agree with its positions.
AP_RADIUS_OF_EARTH = 6378100.0


def quat_to_rot(q):
    """(x, y, z, w) unit quaternion -> 3x3 rotation matrix."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class Camera:
    """Camera pose in the world from the body pose, plus the pinhole model."""

    def __init__(self, K, mount, pitch_down):
        K = np.asarray(K, float).reshape(3, 3)
        self.fx, self.fy, self.cx, self.cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        self.mount = np.asarray(mount, float)
        self.R_body_opt = rot_y(pitch_down) @ R_CAM_OPT

    def pose(self, body_pos, body_quat):
        """Camera centre C (world) and rotation R_world_opt."""
        R_wb = quat_to_rot(body_quat)
        return np.asarray(body_pos, float) + R_wb @ self.mount, R_wb @ self.R_body_opt

    def project(self, P, C, R_wo):
        """World point -> (u, v) pixel, or None if behind the camera."""
        p = R_wo.T @ (np.asarray(P, float) - C)
        if p[2] <= 1e-6:
            return None
        return self.fx * p[0] / p[2] + self.cx, self.fy * p[1] / p[2] + self.cy

    def to_ground(self, u, v, C, R_wo, ground_z):
        """Pixel -> world point on the plane z = ground_z, or None if the ray
        does not go down to it."""
        d = R_wo @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        if d[2] >= -1e-9:
            return None
        t = (ground_z - C[2]) / d[2]
        return C + t * d

    @staticmethod
    def tilt_deg(R_wo):
        """Angle between the optical axis and straight down."""
        return math.degrees(math.acos(max(-1.0, min(1.0, -R_wo[2, 2]))))


def enu_to_geo(x, y, lat0_deg, lon0_deg):
    """Local east/north metres from the origin -> (lat, lon) degrees (ArduPilot formula)."""
    lat0 = math.radians(lat0_deg)
    lat = lat0 + y / AP_RADIUS_OF_EARTH
    lon = math.radians(lon0_deg) + x / (AP_RADIUS_OF_EARTH * math.cos((lat0 + lat) / 2))
    return math.degrees(lat), math.degrees(lon)


def geo_to_enu(lat_deg, lon_deg, lat0_deg, lon0_deg):
    """Exact inverse of enu_to_geo: (lat, lon) degrees -> local east/north metres."""
    lat0, lat = math.radians(lat0_deg), math.radians(lat_deg)
    y = (lat - lat0) * AP_RADIUS_OF_EARTH
    x = (math.radians(lon_deg) - math.radians(lon0_deg)) * AP_RADIUS_OF_EARTH * math.cos((lat0 + lat) / 2)
    return x, y


class PoseBuffer:
    """Timed poses; pose at any time inside the buffer by interpolation
    (position linear, attitude normalised-linear between neighbours)."""

    def __init__(self, keep_s=5.0):
        self.keep_s = keep_s
        self.t, self.p, self.q = [], [], []

    def add(self, t, pos, quat):
        if self.t and t <= self.t[-1]:
            return
        self.t.append(t)
        self.p.append(np.asarray(pos, float))
        self.q.append(np.asarray(quat, float))
        while self.t and self.t[0] < t - self.keep_s:
            self.t.pop(0), self.p.pop(0), self.q.pop(0)

    def newest(self):
        return self.t[-1] if self.t else None

    def gap_at(self, t):
        """Time between the two samples around t (0 if t is exactly a sample)."""
        import bisect
        i = bisect.bisect_left(self.t, t)
        if i >= len(self.t) or self.t[i] == t or i == 0:
            return 0.0
        return self.t[i] - self.t[i - 1]

    def at(self, t):
        """(pos, quat) at time t, or None if t is outside the buffer."""
        import bisect
        if not self.t or t < self.t[0] or t > self.t[-1]:
            return None
        i = bisect.bisect_left(self.t, t)
        if self.t[i] == t or i == 0:
            return self.p[i], self.q[i]
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0)
        q0, q1 = self.q[i - 1], self.q[i]
        if np.dot(q0, q1) < 0:
            q1 = -q1
        q = (1 - a) * q0 + a * q1
        return (1 - a) * self.p[i - 1] + a * self.p[i], q / np.linalg.norm(q)
