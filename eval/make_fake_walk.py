# make_fake_walk.py -- builds a small walk folder in the recorder's format from the TUM RGB-D sequence
# rgbd_dataset_freiburg3_walking_xyz, so the eval scripts can be run end to end without a real Kinect walk.
#   python eval/make_fake_walk.py <TUM sequence folder> <output folder>
# 30 frames (every 3rd image, ~10 fps). What is real and what is made up:
#   images     real. Depth is converted from TUM's 1/5000 m to millimetres. A real walk's depth already holds the
#              Nano's 1.026 correction; TUM's needs none, so this depth counts as corrected and is stored as it is.
#   people     boxes labelled by hand for two people (every 6th image and the last, interpolated between);
#              dist_m and xyz_m computed from the depth the way the Nano does it
#   T_world    motion capture ground truth, not cuVSLAM
#   accel      gravity direction from the ground truth pose, refreshed once a second like on the Nano
#   state      frames 1-2 "waiting" and frame 15 "lost" are made up, to exercise the tracking-only filter
import argparse
import io
import json
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
from kinect_geometry import heading, level_from_gravity, to_floor   # noqa: E402
from mono_distance import person_distance                             # noqa: E402

K = [640, 480, 535.4, 539.2, 320.1, 247.6]      # TUM freiburg3, images already undistorted
TUM_DEPTH_PER_MM = 5.0
FIRST, STEP, COUNT = 23, 3, 30                   # rows of rgb.txt, all with a depth image at the same time
FIRST_N = 101                                    # the Nano's counter differs from the file number, as in real walks
WAITING, LOST = (1, 2), (15,)                    # file numbers

# image index -> box (x0, y0, x1, y1)
BOXES = [
    {24: (428, 0, 639, 479), 30: (403, 10, 639, 479), 36: (375, 36, 639, 479), 42: (352, 45, 635, 479),
     48: (348, 42, 602, 479), 54: (360, 32, 610, 479), 60: (347, 38, 590, 477), 66: (361, 33, 580, 475),
     72: (400, 50, 552, 479), 78: (423, 57, 532, 479), 84: (432, 68, 580, 478), 90: (468, 73, 623, 478),
     96: (483, 82, 639, 479), 102: (505, 82, 639, 479), 108: (545, 78, 639, 479), 111: (566, 72, 639, 479)},
    {24: (0, 108, 200, 479), 30: (0, 112, 165, 479), 36: (0, 130, 162, 479), 42: (0, 148, 140, 479),
     48: (0, 132, 125, 479), 54: (0, 66, 128, 479), 60: (0, 26, 98, 479), 66: (0, 0, 97, 479),
     72: (0, 0, 112, 479), 78: (0, 0, 130, 479), 84: (0, 0, 137, 479), 90: (0, 0, 148, 479),
     96: (0, 15, 122, 479), 102: (0, 22, 115, 479), 108: (0, 33, 172, 479), 111: (0, 40, 193, 479)}]


def read_list(path):
    with open(path) as f:
        rows = [s.split() for s in f if s.strip() and not s.startswith("#")]
    return np.array([float(r[0]) for r in rows]), [r[1:] for r in rows]


def nearest(times, t, max_gap_s, what):
    i = int(np.abs(times - t).argmin())
    if abs(times[i] - t) > max_gap_s:
        raise ValueError("no %s within %.0f ms of %.6f" % (what, max_gap_s * 1000, t))
    return i


def pose_matrix(tx, ty, tz, qx, qy, qz, qw):
    x, y, z, w = np.array([qx, qy, qz, qw]) / np.linalg.norm([qx, qy, qz, qw])
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [tx, ty, tz]
    return T


def boxes_at(index):
    return [[round(float(np.interp(index, sorted(b), [b[k][c] for k in sorted(b)])), 1) for c in range(4)]
            for b in BOXES]


def person_entry(depth_mm, box):
    p = {"box": box, "score": 0.9, "dist_m": None, "xyz_m": None}
    d, uv = person_distance(depth_mm, box)
    if d is not None:
        z = d / 1000.0                           # depth counts as corrected already (see the top of this file)
        p["dist_m"] = round(z, 3)
        p["xyz_m"] = [round((uv[0] - K[4]) * z / K[2], 3), round((uv[1] - K[5]) * z / K[3], 3), round(z, 3)]
    return p


def encode(array, fmt, **kw):
    buf = io.BytesIO()
    Image.fromarray(array).save(buf, fmt, **kw)
    return buf.getvalue()


def make_walk(tum, out):
    if os.path.exists(os.path.join(out, "frames.jsonl")):
        raise FileExistsError("%s already holds a walk" % out)
    rgb_t, rgb_f = read_list(os.path.join(tum, "rgb.txt"))
    dep_t, dep_f = read_list(os.path.join(tum, "depth.txt"))
    gt_t, gt = read_list(os.path.join(tum, "groundtruth.txt"))
    for d in ("rgb", "depth"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    origin, R, T_world, cam = None, None, None, {"x": 0.0, "y": 0.0, "heading": 0.0}
    accel, accel_t = None, None
    with open(os.path.join(out, "frames.jsonl"), "w") as f:
        for n in range(1, COUNT + 1):
            index = FIRST + (n - 1) * STEP
            t = rgb_t[index]
            with Image.open(os.path.join(tum, rgb_f[index][0])) as im:
                jpeg = encode(np.array(im.convert("RGB")), "JPEG", quality=90)
            with Image.open(os.path.join(tum, dep_f[nearest(dep_t, t, 0.01, "depth image")][0])) as im:
                depth = np.round(np.array(im) / TUM_DEPTH_PER_MM).astype(np.uint16)
            png = encode(depth, "PNG", compress_level=1)
            T = pose_matrix(*[float(v) for v in gt[nearest(gt_t, t, 0.01, "ground truth pose")]])
            gravity = T[:3, :3].T @ np.array([0.0, 0.0, -9.81])      # motion capture z is up
            if accel is None or t - accel_t >= 1.0:
                accel, accel_t = [round(float(v), 3) for v in gravity], t
            if n in WAITING:
                state = "waiting"
            elif n in LOST:
                state = "lost"
            else:
                state = "tracking"
                if origin is None:
                    origin, R = T, level_from_gravity(gravity)
                T_world = np.linalg.inv(origin) @ T
                x, y, _ = to_floor(R, T_world[:3, 3])
                cam = {"x": x, "y": y, "heading": heading(R, T_world)}
            header = {"n": FIRST_N + n - 1, "t_ns": int(round(t * 1e6)) * 1000, "K": K, "det_fps": 10.0, "accel": accel,
                      "people": [person_entry(depth, b) for b in boxes_at(index)],
                      "jpeg_len": len(jpeg), "png_len": len(png)}
            snap = {"state": state, "cam": cam, "level": "none" if R is None else "accel",
                    "T_world": None if T_world is None else T_world.tolist()}
            for name, data in (("rgb/%06d.jpg" % n, jpeg), ("depth/%06d.png" % n, png)):
                with open(os.path.join(out, name), "wb") as fh:
                    fh.write(data)
            f.write(json.dumps({"file": n, "header": header, "state": snap}) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tum", help="rgbd_dataset_freiburg3_walking_xyz folder")
    ap.add_argument("out")
    a = ap.parse_args()
    make_walk(a.tum, a.out)
    print("wrote %d frames to %s" % (COUNT, a.out))


if __name__ == "__main__":
    main()
