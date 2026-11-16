# dashboard_node.py -- ROS 2 node + small web server for the aerial-sentinel dashboard.
#   Start it with run_dashboard.sh (Isaac Sim's bundled ROS 2 + OpenCV), not plain python.
# In:  /drone/pose, /drone/camera_pose, /people/ground_truth   (drone_state_publisher.py, inside Isaac Sim)
#      /people/detections, /people/image_annotated               (people_detector_node.py)
#      /drone/autopilot                                          (drone_autopilot.py: mode, target, waypoints)
#      /isaac-sim/dashboard_floorplan.json                       (written by drone_state_publisher.py)
# Out: /people/world_positions  geometry_msgs/PoseArray, detected people on the floor (world frame), stamped like the detection
#      http://127.0.0.1:8230/            the dashboard page (dashboard.html next to this file)
#      http://127.0.0.1:8230/events      server-sent events, one JSON state about 5 times a second, including
#                                        ground truth per person (gt, gt_status), the run's detection accuracy,
#                                        the drone's flight trail and the coverage grid (floor the detector has seen)
#      http://127.0.0.1:8230/camera.mjpg annotated camera feed (MJPEG)
#      http://127.0.0.1:8230/floorplan.json
#      POST http://127.0.0.1:8230/cmd     JSON {"cmd": "takeoff" | "land" | "hold" | "goto" | "sweep" | "manual" | "nav", ...}
#                                        passed on to drone_autopilot.py as /drone/goal (std_msgs/String)
# Reach it from the Mac with an SSH tunnel for port 8230.
import base64, bisect, collections, json, math, os, threading, time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseArray, Pose
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String

PORT = 8230
HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "dashboard.html")
FLOORPLAN = "/isaac-sim/dashboard_floorplan.json"
MERGE_RADIUS = 0.35      # m: a detection this close to an already found person is the same person
HISTORY_SECONDS = 60.0   # sim seconds of nearest-distance history kept for the chart
PERSON_MID_HEIGHT = 0.42 # m: point on a (half-size, ~0.85 m) person used to decide whether they are in view
EVENT_PERIOD = 0.2       # s between /events updates
COMMANDS = ("takeoff", "land", "hold", "goto", "sweep", "manual", "nav")
MATCH_RADIUS = 0.4       # m: a detection this close (on the floor plan) to a true person counts as finding them
EDGE_MARGIN_PX = 20      # accuracy only counts people whose middle is at least this far inside the image edge
                         # (someone cut off by the edge is not a fair miss)
TRAIL_SECONDS = 90.0     # sim seconds of flight trail kept (the page fades it out with age)
TRAIL_STEP = 0.03        # m: a new trail point once the drone has moved this far
COVER_RES = 0.1          # m: coverage grid cell size
COVER_MAX_TILT = 15.0    # deg: images taken with the camera tilted more than this from straight down don't count as
                         # covering floor (a tilted view stretches across the room, far too far away to find people)


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# optical frame (x right, y down, z forward) -> USD camera frame (x right, y up, looks along -z)
OPT_TO_CAM = np.diag([1.0, -1.0, -1.0])


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        with open(FLOORPLAN) as f:
            self.plan = json.load(f)
        c = self.plan["camera"]
        self.K = (c["fx"], c["fy"], c["cx"], c["cy"], c["width"], c["height"])
        self.floor_z = self.plan.get("floor_z", 0.0)
        self.lock = threading.Lock()
        self.cam_hist = collections.deque(maxlen=900)      # (t, R, p) of the camera, oldest first
        self.drone = None; self.drone_t = None; self.gt = []
        self.detected = []; self.det_t = None; self.found = []; self.history = collections.deque()
        self.det_wall = collections.deque()                 # wall times of recent detection messages (for the fps tile)
        self.jpeg = None; self.jpeg_seq = 0; self.jpeg_cond = threading.Condition()
        self.reset_accuracy()
        x0, y0, x1, y1 = self.plan["bounds"]
        self.cw, self.ch = int(math.ceil((x1 - x0) / COVER_RES)), int(math.ceil((y1 - y0) / COVER_RES))
        cx = x0 + (np.arange(self.cw) + 0.5) * COVER_RES; cy = y0 + (np.arange(self.ch) + 0.5) * COVER_RES
        self.cell_x, self.cell_y = np.meshgrid(cx, cy)     # cell centres, row = y index
        self.floor_cells = np.ones((self.ch, self.cw), bool)
        for a, b, c, d in self.plan["walls"]:
            self.floor_cells &= ~((self.cell_x >= a) & (self.cell_x <= c) & (self.cell_y >= b) & (self.cell_y <= d))
        self.reset_trail_cover()
        self.create_subscription(PoseStamped, "/drone/pose", self.on_pose, 10)
        self.create_subscription(PoseStamped, "/drone/camera_pose", self.on_cam, 10)
        self.create_subscription(PoseArray, "/people/ground_truth", self.on_gt, 10)
        self.create_subscription(Detection2DArray, "/people/detections", self.on_det, 10)
        self.create_subscription(Image, "/people/image_annotated", self.on_img, qos_profile_sensor_data)
        self.pub_world = self.create_publisher(PoseArray, "/people/world_positions", 10)
        self.pub_goal = self.create_publisher(String, "/drone/goal", 10)
        self.autopilot = None; self.autopilot_wall = 0.0
        self.create_subscription(String, "/drone/autopilot", self.on_autopilot, 10)
        self.reset_vslam(); self.vslam_status = None; self.vslam_status_wall = 0.0
        self.create_subscription(PoseStamped, "/vslam/camera_pose", self.on_vslam, 10)
        self.create_subscription(String, "/vslam/status", self.on_vslam_status, 10)

    # ---- inputs -------------------------------------------------------------------------------------------------------
    def reset_if_rewound(self, t):
        """Stop + Play restarts simulation time: start a fresh run (history, found people)."""
        if self.cam_hist and t < self.cam_hist[-1][0] - 0.5:
            self.cam_hist.clear(); self.history.clear(); self.found = []; self.detected = []; self.det_t = None
            self.reset_accuracy(); self.reset_trail_cover(); self.reset_vslam()

    def reset_vslam(self):
        """Visual SLAM estimate vs the true camera position, for the current run."""
        self.vslam_trail = collections.deque()              # (t, x, y) of the estimated camera position
        self.vslam_err = []                                 # (t, error m) per estimate
        self.vslam_now = None                               # newest {"x", "y", "err"}

    def reset_trail_cover(self):
        self.trail = collections.deque()                    # (t, x, y, z) of the drone
        self.cover = np.zeros((self.ch, self.cw), np.uint8) # how many detector images saw each floor cell (max 255)

    def reset_accuracy(self):
        """Running comparison of the detections with the simulation's ground truth, for the current run."""
        self.acc = {"frames": 0, "in_view": 0, "hits": 0, "false": 0, "errors": [],
                    "seen": set(), "found": set()}          # indices into gt: ever fairly in view / ever detected
        self.gt_status = {}                                 # gt index -> "hit" | "miss" for the newest detection frame

    def on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = stamp_s(m.header)
        with self.lock:
            self.drone = {"x": p.x, "y": p.y, "z": p.z, "yaw": yaw}; self.drone_t = t
            if self.trail and t < self.trail[-1][0] - 0.5:
                self.trail.clear()
            if not self.trail or math.hypot(p.x - self.trail[-1][1], p.y - self.trail[-1][2]) >= TRAIL_STEP:
                self.trail.append((t, p.x, p.y, p.z))
            while self.trail and self.trail[0][0] < t - TRAIL_SECONDS:
                self.trail.popleft()

    def on_cam(self, m):
        t = stamp_s(m.header)
        R = quat_to_R(m.pose.orientation) @ OPT_TO_CAM          # optical frame -> world rotation
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        with self.lock:
            self.reset_if_rewound(t)
            self.cam_hist.append((t, R, p))

    def on_autopilot(self, m):
        try:
            a = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.autopilot = a; self.autopilot_wall = time.time()

    def send_goal(self, g):
        """Validate a command from the page and pass it to the autopilot. Returns an error text or None."""
        cmd = g.get("cmd")
        if cmd not in COMMANDS:
            return f"unknown command {cmd!r}"
        out = {"cmd": cmd}
        if cmd == "goto":
            try:
                out["x"], out["y"] = float(g["x"]), float(g["y"])
            except (KeyError, TypeError, ValueError):
                return "goto needs numbers x and y"
        if cmd == "nav":
            if g.get("source") not in ("slam", "truth"):
                return "nav needs source slam or truth"
            out["source"] = g["source"]
        self.pub_goal.publish(String(data=json.dumps(out)))
        return None

    def on_vslam(self, m):
        t = stamp_s(m.header); p = m.pose.position
        with self.lock:
            cam = self.cam_at(t)
            err = float(math.dist((p.x, p.y, p.z), cam[2])) if cam is not None and abs(cam[0] - t) < 0.02 else None
            if self.vslam_trail and t < self.vslam_trail[-1][0] - 0.5:
                self.reset_vslam()
            if not self.vslam_trail or math.hypot(p.x - self.vslam_trail[-1][1], p.y - self.vslam_trail[-1][2]) >= TRAIL_STEP:
                self.vslam_trail.append((t, p.x, p.y))
            while self.vslam_trail and self.vslam_trail[0][0] < t - TRAIL_SECONDS:
                self.vslam_trail.popleft()
            if err is not None:
                self.vslam_err.append((t, err))
            self.vslam_now = {"x": p.x, "y": p.y, "z": p.z, "err": err, "t": t}

    def on_vslam_status(self, m):
        try:
            st = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.vslam_status = st; self.vslam_status_wall = time.time()

    def vslam_summary(self):
        if self.vslam_status is None or time.time() - self.vslam_status_wall > 3:
            return None
        e = [x for _, x in self.vslam_err]
        return {"status": self.vslam_status, "now": self.vslam_now,
                "err_mean": float(np.mean(e)) if e else None, "err_max": float(max(e)) if e else None,
                "err_last": e[-1] if e else None, "n": len(e),
                "trail": [[round(t, 2), round(x, 3), round(y, 3)] for t, x, y in self.vslam_trail]}

    def on_gt(self, m):
        with self.lock:
            self.gt = [(q.position.x, q.position.y) for q in m.poses]

    def cam_at(self, t):
        """Camera pose closest in sim time to t (the detection is for the image taken at t)."""
        if not self.cam_hist:
            return None
        ts = [h[0] for h in self.cam_hist]
        i = bisect.bisect_left(ts, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(ts)), key=lambda j: abs(ts[j] - t))
        return self.cam_hist[best] if abs(ts[best] - t) < 0.25 else None

    def on_det(self, m):
        t = stamp_s(m.header)
        with self.lock:
            self.det_wall.append(time.time())
            cam = self.cam_at(t)
            if cam is None:
                return
            _, R, p = cam
            now = []
            for d in m.detections:
                if not d.results:
                    continue
                q = d.results[0].pose.pose.position
                local = np.array([q.x, q.y, q.z])
                w = R @ local + p
                now.append({"x": float(w[0]), "y": float(w[1]), "dist": float(np.linalg.norm(local))})
            self.detected = now; self.det_t = t
            self.score_frame(R, p, now)
            self.mark_covered(R, p)
            for person in now:
                self.add_found(person, t)
            self.history.append((t, min((x["dist"] for x in now), default=None)))
            while self.history and self.history[0][0] < t - HISTORY_SECONDS:
                self.history.popleft()
        out = PoseArray(); out.header = m.header; out.header.frame_id = "world"
        for person in now:
            pose = Pose(); pose.position.x, pose.position.y, pose.position.z = person["x"], person["y"], self.floor_z
            pose.orientation.w = 1.0; out.poses.append(pose)
        self.pub_world.publish(out)

    def mark_covered(self, R, p):
        """Count the floor cells inside this detector image's footprint (a convex quadrilateral)."""
        if math.degrees(math.acos(max(-1.0, min(1.0, -R[2, 2])))) > COVER_MAX_TILT:
            return                                          # R[:, 2] is the viewing direction; straight down = (0, 0, -1)
        fp = self.footprint(R, p)
        if fp is None:
            return
        x0, y0 = self.plan["bounds"][:2]
        xs = [q[0] for q in fp]; ys = [q[1] for q in fp]
        i0 = max(0, int((min(xs) - x0) / COVER_RES)); i1 = min(self.cw, int((max(xs) - x0) / COVER_RES) + 1)
        j0 = max(0, int((min(ys) - y0) / COVER_RES)); j1 = min(self.ch, int((max(ys) - y0) / COVER_RES) + 1)
        if i0 >= i1 or j0 >= j1:
            return
        X = self.cell_x[j0:j1, i0:i1]; Y = self.cell_y[j0:j1, i0:i1]
        (ax, ay), (bx, by), (qx, qy) = fp[0], fp[1], fp[2]
        sign = 1.0 if (bx - ax) * (qy - ay) - (by - ay) * (qx - ax) > 0 else -1.0   # winding of the corners
        inside = np.ones(X.shape, bool)
        for k in range(4):                                  # inside = on the same side of every edge
            (ax, ay), (bx, by) = fp[k], fp[(k + 1) % 4]
            inside &= ((bx - ax) * (Y - ay) - (by - ay) * (X - ax)) * sign >= 0
        c = self.cover[j0:j1, i0:i1]
        c[inside & (c < 255)] += 1

    def coverage(self):
        seen = (self.cover > 0) & self.floor_cells
        x0, y0 = self.plan["bounds"][:2]
        under = 0
        for gx, gy in self.gt:
            i, j = int((gx - x0) / COVER_RES), int((gy - y0) / COVER_RES)
            under += int(0 <= i < self.cw and 0 <= j < self.ch and self.cover[j, i] > 0)
        return {"res": COVER_RES, "x0": x0, "y0": y0, "w": self.cw, "h": self.ch,
                "counts": base64.b64encode(np.where(self.floor_cells, self.cover, 0).astype(np.uint8).tobytes()).decode(),
                "seen_frac": float(seen.sum() / max(1, self.floor_cells.sum())),
                "people_under": under, "people_total": len(self.gt)}

    def score_frame(self, R, p, now):
        """Match this frame's detections to the true people fairly in view (greedy, nearest pair first)."""
        view = self.visible(R, p, EDGE_MARGIN_PX)
        pairs = sorted((math.hypot(self.gt[g][0] - d["x"], self.gt[g][1] - d["y"]), g, i)
                       for g in view for i, d in enumerate(now))
        used_g, used_d, status = set(), set(), {}
        for e, g, i in pairs:
            if e > MATCH_RADIUS:
                break
            if g in used_g or i in used_d:
                continue
            used_g.add(g); used_d.add(i); status[g] = "hit"; self.acc["errors"].append(e)
        for g in view:
            status.setdefault(g, "miss")
        a = self.acc
        a["frames"] += 1; a["in_view"] += len(view); a["hits"] += len(used_g)
        # detections near a person outside the fair view (cut off by the edge) are neither hits nor false
        a["false"] += sum(1 for i, d in enumerate(now) if i not in used_d and not any(
            math.hypot(gx - d["x"], gy - d["y"]) <= MATCH_RADIUS for gx, gy in self.gt))
        a["seen"].update(view); a["found"].update(used_g)
        self.gt_status = status

    def add_found(self, person, t):
        best = min(self.found, key=lambda f: math.hypot(f["x"] - person["x"], f["y"] - person["y"]), default=None)
        if best and math.hypot(best["x"] - person["x"], best["y"] - person["y"]) < MERGE_RADIUS:
            n = best["n"]
            best["x"] = (best["x"] * n + person["x"]) / (n + 1); best["y"] = (best["y"] * n + person["y"]) / (n + 1)
            best["n"] = n + 1; best["last_t"] = t; best["closest"] = min(best["closest"], person["dist"])
        else:
            self.found.append({"id": len(self.found) + 1, "x": person["x"], "y": person["y"], "n": 1,
                               "first_t": t, "last_t": t, "closest": person["dist"]})

    def on_img(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.jpeg_cond:
                self.jpeg = buf.tobytes(); self.jpeg_seq += 1; self.jpeg_cond.notify_all()

    # ---- derived state ------------------------------------------------------------------------------------------------
    def footprint(self, R, p):
        """Where the image corners hit the floor (world x, y), or None if a corner ray misses it."""
        fx, fy, cx, cy, w, h = self.K
        pts = []
        for u, v in ((0, 0), (w, 0), (w, h), (0, h)):
            d = R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            if d[2] >= -1e-6:
                return None
            s = (self.floor_z - p[2]) / d[2]
            pts.append([round(float(p[0] + s * d[0]), 3), round(float(p[1] + s * d[1]), 3)])
        return pts

    def visible(self, R, p, margin=0):
        """Indices of the true people whose middle projects inside the image (shrunk by margin px)."""
        fx, fy, cx, cy, w, h = self.K
        out = []
        for g, (gx, gy) in enumerate(self.gt):
            local = R.T @ (np.array([gx, gy, self.floor_z + PERSON_MID_HEIGHT]) - p)
            if local[2] > 0.05:
                u = fx * local[0] / local[2] + cx; v = fy * local[1] / local[2] + cy
                if margin <= u < w - margin and margin <= v < h - margin:
                    out.append(g)
        return out

    def in_view(self, R, p):
        return len(self.visible(R, p))

    def accuracy(self):
        a = self.acc; e = a["errors"]
        return {"frames": a["frames"], "in_view": a["in_view"], "hits": a["hits"], "false": a["false"],
                "rate": a["hits"] / a["in_view"] if a["in_view"] else None,
                "false_per_frame": a["false"] / a["frames"] if a["frames"] else None,
                "err_mean": float(np.mean(e)) if e else None, "err_p90": float(np.percentile(e, 90)) if e else None,
                "err_max": float(max(e)) if e else None,
                "people_seen": len(a["seen"]), "people_found": len(a["found"] & a["seen"])}

    def snapshot(self):
        with self.lock:
            now = time.time()
            while self.det_wall and self.det_wall[0] < now - 5:
                self.det_wall.popleft()
            cam = self.cam_hist[-1] if self.cam_hist else None
            sim_t = cam[0] if cam else None
            state = {
                "sim_t": sim_t, "drone": self.drone,
                "footprint": self.footprint(cam[1], cam[2]) if cam else None,
                "in_view": self.in_view(cam[1], cam[2]) if cam else None,
                "detected": [{k: round(v, 3) for k, v in d.items()} for d in self.detected],
                "det_age": (sim_t - self.det_t) if (sim_t is not None and self.det_t is not None) else None,
                "found": [{"id": f["id"], "x": round(f["x"], 3), "y": round(f["y"], 3), "n": f["n"],
                           "closest": round(f["closest"], 3)} for f in self.found],
                "detector_fps": round(len(self.det_wall) / 5.0, 1),
                "history": [[round(t, 3), None if d is None else round(d, 3)] for t, d in self.history],
                "gt": [[round(x, 3), round(y, 3)] for x, y in self.gt],
                "gt_status": [self.gt_status.get(g, "") if self.det_t is not None and sim_t is not None
                              and sim_t - self.det_t < 2 else "" for g in range(len(self.gt))],
                "accuracy": self.accuracy(),
                "trail": [[round(t, 2), round(x, 3), round(y, 3)] for t, x, y, z in self.trail],
                "coverage": self.coverage(),
                "autopilot": self.autopilot if time.time() - self.autopilot_wall < 3 else None,
                "vslam": self.vslam_summary(),
            }
        return state


def make_handler(dash):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def send_body(self, body, ctype):
            self.send_response(200); self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store")
            self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path in ("/", "/index.html"):
                    with open(PAGE, "rb") as f:
                        self.send_body(f.read(), "text/html; charset=utf-8")
                elif path == "/floorplan.json":
                    self.send_body(json.dumps(dash.plan).encode(), "application/json")
                elif path == "/events":
                    self.send_response(200); self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-store"); self.end_headers()
                    while True:
                        body = json.dumps(dash.snapshot(), default=lambda o: o.item() if hasattr(o, "item") else str(o))
                        self.wfile.write(b"data: " + body.encode() + b"\n\n"); self.wfile.flush()
                        time.sleep(EVENT_PERIOD)
                elif path == "/camera.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store"); self.end_headers()
                    seq = -1
                    while True:
                        with dash.jpeg_cond:
                            dash.jpeg_cond.wait_for(lambda: dash.jpeg_seq != seq, timeout=5)
                            jpg, seq = dash.jpeg, dash.jpeg_seq
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                         str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"); self.wfile.flush()
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError):
                pass                                     # browser tab closed

        def do_POST(self):
            if self.path.split("?")[0] != "/cmd":
                self.send_error(404); return
            try:
                n = int(self.headers.get("Content-Length") or 0)
                g = json.loads(self.rfile.read(min(n, 4096)) or b"{}")
                err = dash.send_goal(g) if isinstance(g, dict) else "expected a JSON object"
            except ValueError:
                err = "bad JSON"
            body = json.dumps({"ok": err is None, "error": err}).encode()
            self.send_response(200 if err is None else 400); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

    return Handler


def main():
    rclpy.init()
    dash = Dashboard()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), make_handler(dash))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    dash.get_logger().info(f"dashboard on http://127.0.0.1:{PORT}/")
    try:
        rclpy.spin(dash)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown(); dash.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    main()
