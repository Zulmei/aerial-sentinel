# Run: python3 tests/test_kinect_geometry.py   (plain asserts, numpy only)
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kinect_geometry import T_world, anchor_for, heading, level_from_gravity, place, to_floor  # noqa: E402


def close(a, b, tol=1e-6):
    return np.allclose(np.asarray(a, float), np.asarray(b, float), atol=tol)


def rot_y(a):  # rotation about the optical y axis (camera down axis = floor's -up): yaw
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def test_level_camera_straight():
    R = level_from_gravity([0, 9.81, 0])
    assert close(to_floor(R, [0, 0, 2]), (2, 0, 0))
    assert close(to_floor(R, [0, 1, 0]), (0, 0, -1))
    assert close(to_floor(R, [1, 0, 0]), (0, -1, 0))


def test_level_tilted_down_30():
    a = math.radians(30)
    R = level_from_gravity([0, math.cos(a), math.sin(a)])
    assert close(to_floor(R, [0, 0, 2]), (2 * math.cos(a), 0, -2 * math.sin(a)))


def test_place_identity_and_translation():
    assert close(place(np.eye(4), [0.5, 0, 2]), [0.5, 0, 2])
    T = np.eye(4); T[:3, 3] = [0, 0, 1]
    assert close(place(T, [0.5, 0, 2]), [0.5, 0, 3])


def test_anchor_restart_continuity():
    W_last = np.eye(4); W_last[:3, :3] = rot_y(0.3); W_last[:3, 3] = [1, 2, 3]
    T_new = np.eye(4); T_new[:3, :3] = rot_y(-1.1); T_new[:3, 3] = [-4, 0, 7]
    assert close(T_world(anchor_for(W_last, T_new), T_new), W_last)


def test_heading():
    R = level_from_gravity([0, 9.81, 0])
    T = np.eye(4)
    assert abs(heading(R, T)) < 1e-6
    T[:3, :3] = rot_y(-math.pi / 2)   # forward (+z) turns to optical -x = camera's left = floor +y
    assert abs(heading(R, T) - math.pi / 2) < 1e-6


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
