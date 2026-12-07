# kinect_map_tracks.py -- the Kinect room map with one numbered marker per person (P1, P2, ...) and a unique count.
# Same node, ports and recordings as kinect_map_node.py; only the map state (TrackedMapState) and the page differ.
#   Live:    bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_map_tracks.py
#            (files next to it: the ones kinect_map_node.py needs, kinect_people_tracker.py, kinect_map_tracks.html)
#   Replay:  python3 kinect_map_tracks.py --replay <walk folder> [--speed 4]
#            (the camera poses saved in the walk, not cuVSLAM: no GPU, and every run gives the same result)
# The tracker's parameters are options too (--gate-m 0.5 ...), see TRACKER.md.
import argparse
import functools
import inspect
import json
import os
import threading
import time

import cv2
import numpy as np

import kinect_map_node
from kinect_map_node import Node, log
from kinect_people_tracker import PeopleTracker, TrackedMapState

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kinect_map_tracks.html")
base_make_http = kinect_map_node.make_http


def make_http(node):
    """kinect_map_node's server with the tracks page at / (everything else unchanged)."""
    srv = base_make_http(node)

    class TracksHandler(srv.RequestHandlerClass):
        def do_GET(self):
            if self.path != "/":
                return super().do_GET()
            with open(PAGE, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv.RequestHandlerClass = TracksHandler
    return srv


class RecordedCamera:
    """tracker_factory for a replay: returns the pose saved with the current frame (None = SLAM was lost there)."""

    def __init__(self):
        self.pose = None

    def __call__(self, K):
        return self

    def track(self, t_ns, rgb, depth):
        return self.pose, 0


class ReplayNode(Node):
    def __init__(self):
        super().__init__()
        self.camera = RecordedCamera()
        self.map = kinect_map_node.MapState(self.camera)

    def reset(self):                 # "New map" on the page must not start a recording of the replay
        with self.lock:
            self.map.reset()

    def replay_frame(self, rec, jpeg, depth):
        state = rec["state"]
        with self.lock:
            self.camera.pose = np.array(state["T_world"], float) if state["state"] == "tracking" else None
            self.map.on_frame(rec["header"], None, depth)
        self.latest_jpeg, self.latest_header = jpeg, rec["header"]


def read_walk(walk):
    """(frames.jsonl entry, colour JPEG bytes, depth) for every frame whose images are there."""
    with open(os.path.join(walk, "frames.jsonl")) as f:
        for line in f:
            rec = json.loads(line)
            n = rec.get("file", rec["header"]["n"])     # older recordings: files named by Nano frame no.
            depth = cv2.imread(os.path.join(walk, "depth", "%06d.png" % n), cv2.IMREAD_UNCHANGED)
            try:
                with open(os.path.join(walk, "rgb", "%06d.jpg" % n), "rb") as img:
                    jpeg = img.read()
            except FileNotFoundError:
                continue
            if depth is not None:
                yield rec, jpeg, depth


def replay(node, frames, speed=1.0):
    """Feed recorded frames at speed x the recorded rate (0 = no waiting); logs every new person."""
    t_first, wall_first, count = None, time.time(), 0
    for rec, jpeg, depth in frames:
        t = rec["header"]["t_ns"]
        if t_first is None:
            t_first = t
        if speed > 0:
            time.sleep(max(0.0, (t - t_first) / 1e9 / speed - (time.time() - wall_first)))
        node.replay_frame(rec, jpeg, depth)
        with node.lock:
            people = node.map.people.snapshot(t)
            new_count = node.map.people.unique_count
        for p in people:
            if p["id"] > count:
                log("P%d first at x %.2f y %.2f m, %.1f s into the walk" % (p["id"], p["x"], p["y"], (t - t_first) / 1e9))
        count = new_count
    return count


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--replay", metavar="WALK", help="a recorded walk folder instead of the live Nano link")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (1 = as recorded, 0 = no waiting)")
    params = inspect.signature(PeopleTracker).parameters
    for name, p in params.items():
        ap.add_argument("--" + name.replace("_", "-"), type=type(p.default), default=p.default,
                        help="people tracker, default %s" % p.default)
    a = ap.parse_args()
    kinect_map_node.MapState = functools.partial(TrackedMapState, **{name: getattr(a, name) for name in params})
    kinect_map_node.make_http = make_http
    if not a.replay:
        return kinect_map_node.main()
    node = ReplayNode()
    threading.Thread(target=make_http(node).serve_forever, daemon=True).start()
    log("replaying %s, map page on http://127.0.0.1:%d/" % (a.replay, kinect_map_node.HTTP_PORT))
    count = replay(node, read_walk(a.replay), a.speed)
    log("end of the walk: %d unique people; the page stays up until Ctrl+C" % count)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
