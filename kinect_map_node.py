# kinect_map_node.py -- Brev side of the Kinect room map: receives the Nano's frames (nano_kinect_people.py --brev),
# tracks the camera with cuVSLAM (RGB-D, loop closure; same settings as vslam_node.py's default), places each person
# on a levelled floor map (kinect_map_state.MapState), records every walk, and serves the live map page.
#   Run inside the Isaac container:  bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_map_node.py
#   (no ROS, no simulation needed; files next to it: kinect_link.py, kinect_geometry.py, kinect_map_state.py,
#    kinect_map.html)
# In:   TCP 127.0.0.1:8232, one Nano at a time (relayed Nano -> Mac -> Brev by nano_tunnel.sh ... 8232)
# Out:  http://127.0.0.1:8233/ map page (Mac: ssh -F ~/.brev/ssh_config -N -L 8233:127.0.0.1:8233 <instance>)
#       recordings in /isaac-sim/kinect_walks/<date_time>/ (rgb/*.jpg, depth/*.png as received, frames.jsonl)
import datetime
import json
import os
import queue
import socket
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kinect_link import recv_msg, unpack_frame       # noqa: E402
from kinect_map_state import MapState                # noqa: E402

FRAME_PORT = int(os.environ.get("KMAP_FRAME_PORT", "8232"))
HTTP_PORT = int(os.environ.get("KMAP_HTTP_PORT", "8233"))
REC_ROOT = os.environ.get("KMAP_REC_ROOT", "/isaac-sim/kinect_walks")
DEPTH_SCALE = 1000.0      # depth arrives as uint16 millimetres (already corrected x1.026 on the Nano)


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, file=sys.stderr, flush=True)


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_to_T(p):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*[float(v) for v in p.rotation])
    T[:3, 3] = [float(v) for v in p.translation]
    return T


class CuvslamTracker:
    """tracker_factory(K) for MapState: cuVSLAM RGB-D with loop closure, background optimisation."""

    def __init__(self, K):
        import cuvslam as cv
        w, h, fx, fy, cx, cy = K
        cam = cv.Camera(size=(int(w), int(h)), principal=(cx, cy), focal=(fx, fy))
        odom = cv.Tracker.OdometryConfig(
            odometry_mode=cv.Tracker.OdometryMode.RGBD, async_sba=True,
            rgbd_settings=cv.Tracker.OdometryRGBDSettings(depth_scale_factor=DEPTH_SCALE, depth_camera_id=0))
        self.trk = cv.Tracker(cv.Rig(cameras=[cam]), odom, cv.Tracker.SlamConfig(sync_mode=False))
        self.n, self.lc = 0, 0

    def track(self, t_ns, rgb, depth_u16):
        odom, slam_pose = self.trk.track(int(t_ns), [np.ascontiguousarray(rgb)], depths=[np.ascontiguousarray(depth_u16)])
        self.n += 1
        if self.n % 30 == 0:
            try:
                self.lc = len(self.trk.slam.get_loop_closure_poses())
            except Exception:
                pass
        if odom.world_from_rig is None:
            return None, self.lc
        return pose_to_T(slam_pose if slam_pose is not None else odom.world_from_rig.pose), self.lc


class Recorder:
    """Writes the received bytes (no re-encode) + one JSON line per frame, from its own thread."""

    def __init__(self):
        self.q = queue.Queue(maxsize=200)
        self.dir, self.f, self.dropped = None, None, 0
        threading.Thread(target=self.run, daemon=True).start()

    def new_walk(self):
        self.q.put(("new", None))

    def put(self, header, jpeg, png, snap):
        try:
            self.q.put_nowait(("frame", (header, jpeg, png, snap)))
        except queue.Full:
            self.dropped += 1

    def run(self):
        while True:
            kind, item = self.q.get()
            if kind == "new" or self.dir is None:
                if self.f:
                    self.f.close()
                self.dir = os.path.join(REC_ROOT, datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S"))
                os.makedirs(os.path.join(self.dir, "rgb"), exist_ok=True)
                os.makedirs(os.path.join(self.dir, "depth"), exist_ok=True)
                self.f = open(os.path.join(self.dir, "frames.jsonl"), "a")
                log("recording to", self.dir)
                if kind == "new":
                    continue
            header, jpeg, png, snap = item
            n = header["n"]
            with open(os.path.join(self.dir, "rgb", "%06d.jpg" % n), "wb") as fh:
                fh.write(jpeg)
            with open(os.path.join(self.dir, "depth", "%06d.png" % n), "wb") as fh:
                fh.write(png)
            self.f.write(json.dumps({"header": header, "state": snap}) + "\n")
            self.f.flush()


class Node:
    def __init__(self):
        self.lock = threading.Lock()
        self.map = MapState(CuvslamTracker)
        self.rec = Recorder()
        self.latest_jpeg, self.latest_header = None, None
        self.link = {"connected": False, "mbps": 0.0, "frames": 0, "decode_errors": 0}

    def reset(self):
        with self.lock:
            self.map.reset()
        self.rec.new_walk()
        log("new map")

    def handle_frame(self, data):
        header, jpeg, png = unpack_frame(data)
        rgb = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        depth = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED)
        if rgb is None or depth is None or depth.dtype != np.uint16:
            self.link["decode_errors"] += 1
            return
        rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
        with self.lock:
            self.map.on_frame(header, rgb, depth)
            snap = {k: v for k, v in self.map.snapshot().items() if k in ("state", "cam", "level")}
            pose = self.map.last_W.tolist() if self.map.last_W is not None else None
        snap["T_world"] = pose
        self.latest_jpeg, self.latest_header = jpeg, header
        self.rec.put(header, jpeg, png, snap)

    def serve_frames(self):
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", FRAME_PORT))
        srv.listen(1)
        log("waiting for the Nano on 127.0.0.1:%d" % FRAME_PORT)
        while True:
            c, _ = srv.accept()
            c.settimeout(10)
            self.link["connected"] = True
            log("Nano connected")
            nbytes, t0 = 0, time.time()
            try:
                while True:
                    data = recv_msg(c)
                    nbytes += len(data) + 4
                    self.link["frames"] += 1
                    now = time.time()
                    if now - t0 >= 1.0:
                        self.link["mbps"], nbytes, t0 = round(nbytes / (now - t0) / 1e6, 2), 0, now
                    try:
                        self.handle_frame(data)
                    except (ValueError, KeyError) as e:
                        self.link["decode_errors"] += 1
                        log("bad frame:", e)
            except (ConnectionError, OSError) as e:
                log("Nano disconnected:", e)
            finally:
                self.link["connected"] = False
                c.close()


def main():
    node = Node()
    threading.Thread(target=node.serve_frames, daemon=True).start()
    while True:
        time.sleep(5)
        with node.lock:
            s = node.map.snapshot()
        log("link %s | %s frames %d lost %d restarts %d lc %d ms %.1f fps %.1f people dots %d unplaced %d" % (
            json.dumps(node.link), s["state"], s["frames"], s["lost"], s["restarts"], s["loop_closures"],
            s["slam_ms"], s["fps_in"], len(s["dots"]), s["unplaced"]))


if __name__ == "__main__":
    main()
