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
        self.T_odom = pose_to_T(odom.world_from_rig.pose)      # for MapState's jump guard
        return self.T_odom if slam_pose is None else pose_to_T(slam_pose), self.lc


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
                self.seq = 0
                log("recording to", self.dir)
                if kind == "new":
                    continue
            header, jpeg, png, snap = item
            self.seq += 1                  # Brev-side numbering: the Nano's frame number restarts with the Nano
            n = self.seq
            with open(os.path.join(self.dir, "rgb", "%06d.jpg" % n), "wb") as fh:
                fh.write(jpeg)
            with open(os.path.join(self.dir, "depth", "%06d.png" % n), "wb") as fh:
                fh.write(png)
            self.f.write(json.dumps({"file": n, "header": header, "state": snap}) + "\n")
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
                    except Exception as e:          # one bad frame / cuVSLAM error must not stop frame intake
                        self.link["decode_errors"] += 1
                        log("frame failed: %s: %s" % (type(e).__name__, e))
            except (ConnectionError, OSError) as e:
                log("Nano disconnected:", e)
            finally:
                self.link["connected"] = False
                c.close()


def annotate(jpeg, header):
    """The latest colour frame with the Nano's person boxes and distances drawn on it, as JPEG bytes."""
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    for p in header.get("people") or []:
        x0, y0, x1, y1 = [int(round(v)) for v in p["box"]]
        col = (0, 220, 0) if p.get("dist_m") is not None else (0, 165, 255)
        cv2.rectangle(img, (x0, y0), (x1, y1), col, 2)
        label = ("%.2f m" % p["dist_m"]) if p.get("dist_m") is not None else "no depth"
        cv2.putText(img, label, (x0 + 3, max(y0 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


def make_http(node):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    page = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kinect_map.html")

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            try:
                if self.path == "/":
                    body = open(page, "rb").read()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == "/events":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    while True:                        # ends when the browser goes away (write raises)
                        with node.lock:
                            s = node.map.snapshot()
                        s["link"] = dict(node.link, rec_dropped=node.rec.dropped,
                                         nano_fps=(node.latest_header or {}).get("det_fps"))
                        self.wfile.write(b"data: " + json.dumps(s).encode() + b"\n\n")
                        self.wfile.flush()
                        time.sleep(0.2)
                elif self.path == "/camera.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    last = None
                    while True:
                        jpeg, header = node.latest_jpeg, node.latest_header
                        if jpeg is None or jpeg is last:
                            time.sleep(0.05)
                            continue
                        last = jpeg
                        out = annotate(jpeg, header)
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(out))
                        self.wfile.write(out + b"\r\n")
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            if self.path == "/reset":
                node.reset()
                self.send_response(204)
                self.end_headers()
            else:
                self.send_error(404)

    srv = ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), H)
    srv.daemon_threads = True
    return srv


def main():
    node = Node()
    threading.Thread(target=node.serve_frames, daemon=True).start()
    threading.Thread(target=make_http(node).serve_forever, daemon=True).start()
    log("map page on http://127.0.0.1:%d/" % HTTP_PORT)
    while True:
        time.sleep(5)
        with node.lock:
            s = node.map.snapshot()
        log("link %s | %s frames %d lost %d restarts %d lc %d ms %.1f fps %.1f people dots %d unplaced %d" % (
            json.dumps(node.link), s["state"], s["frames"], s["lost"], s["restarts"], s["loop_closures"],
            s["slam_ms"], s["fps_in"], len(s["dots"]), s["unplaced"]))


if __name__ == "__main__":
    main()
