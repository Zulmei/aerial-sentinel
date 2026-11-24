# kinect_replay.py -- run the Kinect room map offline over a recorded walk (kinect_map_node.py's recordings), to
# tune SLAM / people placement and to get the report's numbers. cuVSLAM is not deterministic: use --runs 3.
# Frames are paced at their recorded rate by default (closer to live; --fast feeds them as fast as possible). Note: the
# square walk of 2026-11-24 closed 0.12 m live but 1.2-4 m in replays (fast) and ~1.4 m (paced): in every replay
# cuVSLAM made one > 1 m jump that live did not, and the restart after it cannot close the loop. Not understood yet.
#   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay.py /isaac-sim/kinect_walks/<walk> [--runs 3]
# Prints per run: frames tracked / lost / restarts, walked path length, end point vs start ("closure", for walks that
# return to where they started), and people dot clusters (centre, number of sightings, spread).
import argparse
import json
import os
import sys
import time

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


def run(walk, fast=False):
    m = MapState(CuvslamTracker)
    t_first, wall_first = None, None
    for line in open(os.path.join(walk, "frames.jsonl")):
        rec = json.loads(line)
        h, n = rec["header"], rec.get("file", rec["header"]["n"])   # older recordings: files named by Nano frame no.
        if not fast:      # real-time pacing: cuVSLAM's background optimisation falls behind when fed faster
            if t_first is None:
                t_first, wall_first = h["t_ns"], time.time()
            wait = (h["t_ns"] - t_first) / 1e9 - (time.time() - wall_first)
            if wait > 0:
                time.sleep(wait)
        rgb = cv2.imread(os.path.join(walk, "rgb", "%06d.jpg" % n))
        dep = cv2.imread(os.path.join(walk, "depth", "%06d.png" % n), cv2.IMREAD_UNCHANGED)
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
    ap.add_argument("--fast", action="store_true", help="no real-time pacing (much worse SLAM, see run())")
    a = ap.parse_args()
    for r in range(a.runs):
        s, length, closure = run(a.walk, a.fast)
        print("run %d: frames %d lost %d restarts %d lc %d level %s | path %.2f m, end %.2f m from start | dots %d "
              "unplaced %d" % (r + 1, s["frames"], s["lost"], s["restarts"], s["loop_closures"], s["level"], length,
                               closure, len(s["dots"]), s["unplaced"]), flush=True)
        for cx, cy, n, spread in clusters(s["dots"]):
            print("   person cluster at x %.2f y %.2f m  (%d sightings, spread %.2f m)" % (cx, cy, n, spread))


if __name__ == "__main__":
    main()
