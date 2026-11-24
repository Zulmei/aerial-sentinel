# kinect_replay.py -- run the Kinect room map offline over a recorded walk (kinect_map_node.py's recordings), to
# tune SLAM / people placement and to get the report's numbers. cuVSLAM is not deterministic: use --runs 3.
#   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay.py /isaac-sim/kinect_walks/<walk> [--runs 3]
# Prints per run: frames tracked / lost / restarts, walked path length, end point vs start ("closure", for walks that
# return to where they started), and people dot clusters (centre, number of sightings, spread).
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kinect_map_node import CuvslamTracker   # noqa: E402
from kinect_map_state import MapState          # noqa: E402


def clusters(dots, radius=0.5, min_n=10):
    """Greedy clusters of (x, y) dots: [(cx, cy, n, spread_m)], biggest first."""
    pts = np.array([[d["x"], d["y"]] for d in dots]) if dots else np.zeros((0, 2))
    out, left = [], np.ones(len(pts), bool)
    while left.any():
        i = np.nonzero(left)[0][0]
        c = pts[i]
        for _ in range(5):                       # move to the mean of the neighbours a few times
            near = left & (np.linalg.norm(pts - c, axis=1) < radius)
            c = pts[near].mean(0)
        near = left & (np.linalg.norm(pts - c, axis=1) < radius)
        if near.sum() >= min_n:
            out.append((float(c[0]), float(c[1]), int(near.sum()),
                        float(np.linalg.norm(pts[near] - c, axis=1).mean())))
        left &= ~near
        left[i] = False
    return sorted(out, key=lambda c: -c[2])


def run(walk):
    m = MapState(CuvslamTracker)
    for line in open(os.path.join(walk, "frames.jsonl")):
        h = json.loads(line)["header"]
        rgb = cv2.imread(os.path.join(walk, "rgb", "%06d.jpg" % h["n"]))
        dep = cv2.imread(os.path.join(walk, "depth", "%06d.png" % h["n"]), cv2.IMREAD_UNCHANGED)
        if rgb is None or dep is None:
            continue
        m.on_frame(h, cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB), dep)
    s = m.snapshot()
    path = [p for p in m.path if p is not None]
    length = sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
    return s, length, (float(np.hypot(*path[-1])) if path else float("nan"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("walk")
    ap.add_argument("--runs", type=int, default=3)
    a = ap.parse_args()
    for r in range(a.runs):
        s, length, closure = run(a.walk)
        print("run %d: frames %d lost %d restarts %d lc %d level %s | path %.2f m, end %.2f m from start | dots %d "
              "unplaced %d" % (r + 1, s["frames"], s["lost"], s["restarts"], s["loop_closures"], s["level"], length,
                               closure, len(s["dots"]), s["unplaced"]), flush=True)
        for cx, cy, n, spread in clusters(s["dots"]):
            print("   person cluster at x %.2f y %.2f m  (%d sightings, spread %.2f m)" % (cx, cy, n, spread))


if __name__ == "__main__":
    main()
