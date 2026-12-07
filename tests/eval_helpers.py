# Shared by the test_eval_* scripts: small hand-made walks, the TUM sequence's location, and a runner that reports skips.
import json
import os
import sys
import unittest

import numpy as np
from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path[:0] = [ROOT, os.path.join(ROOT, "eval")]

K = [640, 480, 525.0, 525.0, 319.5, 239.5]


def tum_sequence():
    """The TUM folder from $TUM_WALKING_XYZ, or data/tum/ two folders above the repo; skips the test without it."""
    path = os.environ.get("TUM_WALKING_XYZ") or os.path.join(ROOT, "..", "..", "data", "tum",
                                                             "rgbd_dataset_freiburg3_walking_xyz")
    if not os.path.exists(os.path.join(path, "rgb.txt")):
        raise unittest.SkipTest("TUM sequence not found (set TUM_WALKING_XYZ)")
    return path


def person(box, dist):
    return {"box": box, "score": 0.9, "dist_m": dist, "xyz_m": None if dist is None else [0.0, 0.0, dist]}


def record(n, state="tracking", people=(), nano_n=None, T=None):
    return {"file": n, "header": {"n": n if nano_n is None else nano_n, "t_ns": n * 100000000, "K": K,
                                  "accel": [0.0, 9.81, 0.0], "people": list(people)},
            "state": {"state": state, "cam": {"x": 0.0, "y": 0.0, "heading": 0.0}, "level": "accel",
                      "T_world": (np.eye(4) if T is None else T).tolist()}}


def write_walk(path, records, depth_mm=2000):
    for d in ("rgb", "depth"):
        os.makedirs(os.path.join(path, d))
    with open(os.path.join(path, "frames.jsonl"), "w") as f:
        for r in records:
            n = r.get("file", r["header"]["n"])
            Image.fromarray(np.full((480, 640, 3), 90, np.uint8)).save(os.path.join(path, "rgb", "%06d.jpg" % n))
            Image.fromarray(np.full((480, 640), depth_mm, np.uint16)).save(os.path.join(path, "depth", "%06d.png" % n))
            f.write(json.dumps(r) + "\n")


def run_tests(module_globals):
    for name, fn in sorted(module_globals.items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print("ok", name)
            except unittest.SkipTest as e:
                print("skip", name, "-", e)
