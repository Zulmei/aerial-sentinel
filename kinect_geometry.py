# kinect_geometry.py -- geometry for the Kinect room map (numpy only, Python 3.6+).
# Frames: optical = x right, y down, z forward (camera and cuVSLAM rig). The tracker world is the first tracked
# camera's optical frame (anchored like vslam_node.py). The floor frame levels it: z up (against gravity),
# x = the first camera's forward direction projected onto the floor, y = left. The map is floor x/y.
import math

import numpy as np


def level_from_gravity(g_opt):
    """Rotation floor_from_optical0 from the gravity direction measured in the first camera's optical frame."""
    g = np.asarray(g_opt, float)
    up = -g / np.linalg.norm(g)
    f = np.array([0.0, 0.0, 1.0]) - up[2] * up          # camera forward, projected onto the floor
    if np.linalg.norm(f) < 1e-6:                          # looking straight down: use the image top as forward
        f = np.array([0.0, -1.0, 0.0]) - (-up[1]) * up
    f /= np.linalg.norm(f)
    left = np.cross(up, f)
    return np.vstack([f, left, up])


def anchor_for(start_T, T_track):
    """Anchor so that T_world(anchor, T_track) == start_T (first start: start_T = identity = map origin)."""
    return np.asarray(start_T, float) @ np.linalg.inv(T_track)


def T_world(anchor, T_track):
    return np.asarray(anchor, float) @ np.asarray(T_track, float)


def place(T_world_cam, xyz_opt):
    """A point seen by the camera (optical frame, metres) in the tracker world."""
    T = np.asarray(T_world_cam, float)
    return T[:3, :3] @ np.asarray(xyz_opt, float) + T[:3, 3]


def to_floor(R_level, p):
    x, y, z = np.asarray(R_level, float) @ np.asarray(p, float)
    return float(x), float(y), float(z)


def heading(R_level, T_world_cam):
    """Camera forward direction on the floor, radians (0 = floor +x, +pi/2 = floor +y / left)."""
    f = np.asarray(R_level, float) @ (np.asarray(T_world_cam, float)[:3, :3] @ np.array([0.0, 0.0, 1.0]))
    return math.atan2(f[1], f[0])
