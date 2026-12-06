"""Geometry self-checks: python3 -m pytest ros2_ws/src/rs_detector/test (no ROS needed)."""
import math

import numpy as np

from rs_detector.geotag import Camera, PoseBuffer, enu_to_geo, quat_to_rot

K = [1832.4, 0, 960, 0, 1832.4, 540, 0, 0, 1]


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def test_straight_down_centre_pixel_hits_below():
    cam = Camera(K, (0, 0, -0.05), math.pi / 2)
    C, R = cam.pose((10, 20, 30), yaw_quat(0.3))
    g = cam.to_ground(960, 540, C, R, 0.0)
    assert np.allclose(g, (10, 20, 0), atol=1e-9)
    assert abs(Camera.tilt_deg(R)) < 1e-6


def test_top_of_image_is_towards_the_nose():
    cam = Camera(K, (0, 0, 0), math.pi / 2)
    C, R = cam.pose((0, 0, 30), yaw_quat(math.pi / 2))  # nose north
    g = cam.to_ground(960, 0, C, R, 0.0)                 # top edge, centre
    assert g[1] > 5 and abs(g[0]) < 1e-9                  # north of the drone
    g = cam.to_ground(1919, 540, C, R, 0.0)               # right edge
    assert g[0] > 5 and abs(g[1]) < 1e-9                  # east = right of a north-facing nose


def test_project_and_back_round_trip_tilted():
    cam = Camera(K, (0.1, -0.05, -0.05), math.pi / 2)
    q = np.array([0.05, -0.08, 0.3, 1.0]); q /= np.linalg.norm(q)
    C, R = cam.pose((3, -4, 31), q)
    for P in [(3, -4, 0), (8, 2, 0), (-2, -9, 0)]:
        uv = cam.project(P, C, R)
        assert uv is not None
        g = cam.to_ground(*uv, C, R, 0.0)
        assert np.allclose(g, P, atol=1e-9)


def test_footprint_matches_fov():
    cam = Camera(K, (0, 0, 0), math.pi / 2)
    C, R = cam.pose((0, 0, 30), yaw_quat(0))
    left, right = cam.to_ground(0, 540, C, R, 0), cam.to_ground(1920, 540, C, R, 0)
    width = np.linalg.norm(right - left)
    assert abs(width - 2 * 30 * 960 / 1832.4) < 1e-9


def test_quat_identity_and_buffer_interp():
    assert np.allclose(quat_to_rot((0, 0, 0, 1)), np.eye(3))
    b = PoseBuffer()
    b.add(0.0, (0, 0, 0), yaw_quat(0))
    b.add(1.0, (10, 0, 0), yaw_quat(0.2))
    p, q = b.at(0.25)
    assert np.allclose(p, (2.5, 0, 0))
    assert abs(2 * math.atan2(q[2], q[3]) - 0.05) < 1e-3
    assert b.at(1.5) is None


def test_enu_to_geo_ardupilot_scale():
    lat, lon = enu_to_geo(0, 1000, -35.0, 149.0)
    assert abs((lat + 35.0) - math.degrees(1000 / 6378100.0)) < 1e-12


def test_geo_to_enu_inverts_enu_to_geo():
    from rs_detector.geotag import enu_to_geo, geo_to_enu
    for x, y in [(0.0, 0.0), (150.0, -300.0), (-420.5, 77.25)]:
        lat, lon = enu_to_geo(x, y, -35.363262, 149.165237)
        bx, by = geo_to_enu(lat, lon, -35.363262, 149.165237)
        assert abs(bx - x) < 1e-6 and abs(by - y) < 1e-6
