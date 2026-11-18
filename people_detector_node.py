# people_detector_node.py -- ROS 2 node: finds people in the drone camera and measures their distance.
#   Start it with run_people_detector.sh (sets up Isaac Sim's bundled ROS 2 + PyTorch), not plain python.
# In:  /rgb (rgb8), /depth (32FC1, metres to the image plane), /camera_info -- all from Camera_Pseudo_Depth, pixel-aligned.
# Out: /people/image_annotated  rgb8 image, green box + distance label per person
#      /people/detections       vision_msgs/Detection2DArray; each result's pose.position = person point in the camera frame (m)
#      /people/distances        std_msgs/Float32MultiArray, straight-line camera-to-person distance (m), same order as detections
# How: Faster R-CNN (COCO) proposes person boxes. Seen from above it also gives split boxes (half a person), group boxes
# (several people) and part boxes (feet), so the boxes are checked against depth: a plane is fitted to the floor in the
# depth image (it tilts with the drone) and pixels clearly nearer than it are "raised"; raised pixels form one blob per
# person (and per piece of furniture, which no person box confirms). A box confirms a blob when most of its raised pixels
# belong to that blob and it covers a fair share of it. Each confirmed blob is one person: its outline is the drawn box and
# the median of its pixels' 3D points (camera intrinsics x depth) is the person's position.
# Two backends propose the boxes (DETECTOR env): "brev" (default) = Faster R-CNN here on the Brev GPU; "nano" = YOLOv8n on
# the drone's Jetson Nano companion computer (nano_detector.py), which gets each frame as a JPEG over TCP and sends back
# its boxes; the depth check, distances and topics are the same for both. Extra out: /people/detector_status (JSON String).
import os, time, json, socket, struct, threading, queue
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray, String
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose

SCORE_MIN = 0.2        # detector confidence needed for a box to be considered (depth check rejects the false ones).
                       # Seen straight from above, a T-posed person scores low as "person" (high as bird/kite); room
                       # sweep at 2.6 m (2026-11-12): 0.5 found 52%, 0.2 found 64%, both 0 false; 0.1 72% but false
                       # detections on the wall start (3 in 45 frames)
DETECT_SCALE = 3       # the 640x400 image is enlarged this much before detection (small, half-size people from ~2.7 m:
                       # 2x found 4 of 8, 3x found 6 of 8; ~40 ms per frame on an L40S)
PERSON_LABEL = 1       # COCO class id for person
DETECT_EVERY = int(os.environ.get("DETECT_EVERY", "3"))   # run detection on every Nth sim frame (1 = every frame).
                       # The detector shares the GPU with Isaac Sim, so skipping frames speeds up the simulation.
                       # Measured 2026-11-12 (hover + room pass at 2.6 m), sim fps / detections per real second:
                       # every 1st 10.0 / 9.8, 2nd 11.5 / 5.5, 3rd 12.3 / 3.8, 6th 14.0 / 2.1; detection quality the
                       # same for all (17/17 people found on the pass, ~83% per frame hovering). Override: DETECT_EVERY=N
MAX_DEPTH_GAP_S = 0.1    # s (sim time): an image is only used with a depth frame at most this far from it
FLOOR_GAP = 0.25       # m: a pixel is "raised" if it is at least this much nearer than the fitted floor plane
BLOB_MIN_PX = 150      # raised blobs smaller than this are ignored
BOX_PURITY = 0.7       # a box confirms a blob if >= this share of the box's raised pixels belong to it...
BLOB_COVER = 0.35      # ...and the box holds >= this share of the blob (counting only the blob's part inside person boxes)
BOX_PAD = 8            # px: a person's pixels are their blob inside their confirming boxes grown by this much
                       # (keeps a wall or table the person touches out of the distance)
GREEN = (0, 255, 0)

DETECTOR = os.environ.get("DETECTOR", "brev")          # "brev" = Faster R-CNN here, "nano" = Jetson Nano (see top)
NANO_PORT = int(os.environ.get("NANO_PORT", "8231"))   # TCP port on 127.0.0.1 the Nano reaches through the ssh tunnels
NANO_SCORE_MIN = float(os.environ.get("NANO_SCORE_MIN", "0.1"))  # YOLOv8n scores lower than Faster R-CNN; benchmark
                       # 2026-11-18 (45 frames, this depth check): 0.1 found 62% with 0 false, 0.2 found 50%
NANO_TIMEOUT_S = 2.0   # real s: a request unanswered this long means the link is dead; it is dropped (Nano reconnects)
NANO_IMAGE = os.environ.get("NANO_IMAGE", "jpg100")   # how frames travel to the Nano: "jpgNN" (JPEG quality NN) or
                       # "png" (lossless). Link test 2026-11-18 (45 saved frames, found at cut-off 0.1, round trip):
                       # jpg90 21 KB 56% 251 ms, jpg95 33 KB 56%, jpg100 86 KB 64% 274 ms, png 222 KB 62% 309 ms
                       # (png = the offline benchmark exactly; JPEG artefacts cost the small people below q100)


def encode_frame(img, fmt=None):
    """RGB image -> bytes for the Nano (OpenCV BGR encoding; the Nano decodes either format with cv2.imdecode)."""
    fmt = fmt or NANO_IMAGE; bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if fmt == "png":
        ok, b = cv2.imencode(".png", bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    else:
        ok, b = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(fmt[3:])])
    return b.tobytes()


def send_msg(sock, data):
    sock.sendall(struct.pack(">I", len(data)) + data)


def recv_msg(sock):
    """One length-prefixed message (4-byte big-endian length, then the bytes)."""
    def exact(n):
        buf = b""
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        return buf
    return exact(struct.unpack(">I", exact(4))[0])


class NanoLink:
    """TCP server for one Jetson Nano client (nano_detector.py). Protocol, all messages length-prefixed:
    Nano -> here once: JSON hello {"model": ...}; here -> Nano: JSON header {"id", "t"} + b"\\n" + JPEG/PNG (BGR);
    Nano -> here: JSON {"id", "boxes": [[x0, y0, x1, y1, score], ...], "ms": Nano processing time}."""

    def __init__(self, port, log):
        self.log = log; self.lock = threading.Lock(); self.conn = None; self.model = None
        self.replies = queue.Queue()
        self.srv = socket.create_server(("127.0.0.1", port))
        threading.Thread(target=self.accept_loop, daemon=True).start()

    def accept_loop(self):
        while True:
            c, _ = self.srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                c.settimeout(10); hello = json.loads(recv_msg(c)); c.settimeout(None)
            except Exception as e:
                self.log(f"nano: bad hello ({e}), closing"); c.close(); continue
            with self.lock:
                old, self.conn, self.model = self.conn, c, hello.get("model", "?")
            if old:
                old.close()
            self.log(f"nano: connected, model {self.model}")
            threading.Thread(target=self.read_loop, args=(c,), daemon=True).start()

    def read_loop(self, c):
        try:
            while True:
                self.replies.put(json.loads(recv_msg(c)))
        except Exception:
            self.drop(c, "connection closed")

    def drop(self, c=None, why=""):
        with self.lock:
            if self.conn is None or (c is not None and self.conn is not c):
                return
            c, self.conn = self.conn, None
        try:
            c.close()
        except OSError:
            pass
        self.log(f"nano: disconnected ({why})")

    @property
    def connected(self):
        return self.conn is not None

    def send(self, req_id, t, jpeg):
        with self.lock:
            c = self.conn
        if c is None:
            return False
        try:
            send_msg(c, json.dumps({"id": req_id, "t": t}).encode() + b"\n" + jpeg)
            return True
        except OSError as e:
            self.drop(c, f"send failed: {e}")
            return False


class PeopleDetector(Node):
    def __init__(self):
        super().__init__("people_detector")
        self.K = None; self.depth = {}; self.rgb = None; self.last_t = None
        if DETECTOR == "nano":
            self.dev = "Jetson Nano"
            self.link = NanoLink(NANO_PORT, self.get_logger().info)
            self.pending = None; self.req_id = 0
            self.stat = {"nano_ms": [], "rtt_ms": [], "timeouts": 0}
        else:
            import torch, torchvision   # only the Brev backend needs them (keeps the GPU free in nano mode)
            self.torch = torch
            self.dev = "cuda" if torch.cuda.is_available() else "cpu"
            w = torchvision.models.detection.FasterRCNN_ResNet50_FPN_Weights.COCO_V1
            self.model = torchvision.models.detection.fasterrcnn_resnet50_fpn(weights=w).eval().to(self.dev)
            self.model.transform.min_size = (400 * DETECT_SCALE,)
            self.model.transform.max_size = 640 * DETECT_SCALE
        self.create_subscription(CameraInfo, "/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/depth", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, "/rgb", self.on_rgb, qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, "/people/image_annotated", 10)
        self.pub_det = self.create_publisher(Detection2DArray, "/people/detections", 10)
        self.pub_dist = self.create_publisher(Float32MultiArray, "/people/distances", 10)
        self.pub_status = self.create_publisher(String, "/people/detector_status", 10)
        self.create_timer(0.02, self.step)      # process the newest frame; frames that arrive meanwhile are dropped
        self.create_timer(1.0, self.publish_status)
        self.n = 0; self.t_log = time.time(); self.fps = 0.0
        self.get_logger().info(f"people_detector ready on {self.dev}, detecting every {DETECT_EVERY} sim frame(s)"
                               + (f", waiting for the Nano on 127.0.0.1:{NANO_PORT}" if DETECTOR == "nano" else ""))

    @staticmethod
    def stamp_key(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])   # fx, fy, cx, cy

    def on_depth(self, m):
        k = self.stamp_key(m)
        if self.depth and k < min(self.depth):  # sim time went back (stop / replay): forget the old frames
            self.depth.clear(); self.last_t = None
        self.depth[k] = m
        if len(self.depth) > 10:
            del self.depth[min(self.depth)]

    def on_rgb(self, m):
        self.rgb = m

    def pair(self):
        """Newest rgb frame with the depth frame of the same timestamp (or the nearest one within MAX_DEPTH_GAP_S;
        ros_rgb_publisher.py sends both with the same stamp, but a depth message can be dropped in transport)."""
        if self.rgb is None or not self.depth:
            return None
        k = self.stamp_key(self.rgb)
        gap = lambda s: abs((s[0] - k[0]) + (s[1] - k[1]) * 1e-9)
        near = min(self.depth, key=gap)
        if gap(near) > MAX_DEPTH_GAP_S:
            if near < k:                         # depth not here yet: keep the image and try again on the next step
                return None
            self.rgb = None                      # only depth from much later (sim time went back): drop this image
            return None
        rgb, self.rgb = self.rgb, None
        return rgb, self.depth[near]

    @staticmethod
    def raised_mask(depth):
        """Pixels at least FLOOR_GAP nearer than the floor. Seen from above, the floor's distance to the image plane is
        z = a*u + b*v + c (a plane, tilted with the drone); it is fitted to the pixels that are not raised."""
        h, w = depth.shape
        vv, uu = np.mgrid[0:h:4, 0:w:4]
        z = depth[::4, ::4]
        ok = np.isfinite(z) & (z > 0)
        A = np.stack([uu[ok], vv[ok], np.ones(ok.sum())], axis=1); zs = z[ok]
        keep = zs >= np.percentile(zs, 40)       # start from the far pixels, which are mostly floor
        for _ in range(3):
            coef = np.linalg.lstsq(A[keep], zs[keep], rcond=None)[0]
            keep = zs - A @ coef > -FLOOR_GAP / 2
        VV, UU = np.mgrid[0:h, 0:w]
        floor = coef[0] * UU + coef[1] * VV + coef[2]
        return (np.isfinite(depth) & (depth > 0) & (depth < floor - FLOOR_GAP)).astype(np.uint8)

    def people_from_boxes(self, depth, boxes, scores):
        """Match detector boxes to raised-pixel blobs. Returns [(blob mask, (x0, y0, x1, y1), score)], one per person."""
        if not len(boxes):
            return []
        h, w = depth.shape
        _, labels = cv2.connectedComponents(self.raised_mask(depth), connectivity=8)
        in_boxes = np.zeros((h, w), bool)        # union of all person boxes, padded
        for x0, y0, x1, y1 in boxes:
            in_boxes[max(0, y0 - BOX_PAD):y1 + BOX_PAD, max(0, x0 - BOX_PAD):x1 + BOX_PAD] = True
        size = np.bincount(labels[in_boxes], minlength=labels.max() + 1)   # blob size within person boxes
        best = {}                                # blob label -> (highest confirming score, its confirming boxes)
        for (x0, y0, x1, y1), s in zip(boxes, scores):
            ids, counts = np.unique(labels[y0:y1, x0:x1], return_counts=True)
            counts, ids = counts[ids > 0], ids[ids > 0]
            if not len(ids):
                continue
            top = np.argmax(counts); blob = ids[top]
            if size[blob] < BLOB_MIN_PX:
                continue
            if counts[top] >= BOX_PURITY * counts.sum() and counts[top] >= BLOB_COVER * size[blob]:
                sc, bxs = best.get(blob, (0.0, []))
                best[blob] = (max(sc, float(s)), bxs + [(x0, y0, x1, y1)])
        people = []
        for blob, (s, bxs) in best.items():
            region = np.zeros((h, w), bool)
            for x0, y0, x1, y1 in bxs:
                region[max(0, y0 - BOX_PAD):y1 + BOX_PAD, max(0, x0 - BOX_PAD):x1 + BOX_PAD] = True
            mask = (labels == blob) & region
            if mask.sum() < BLOB_MIN_PX:
                continue
            ys, xs = np.nonzero(mask)
            people.append((mask, (int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1), s))
        return sorted(people, key=lambda p: p[1][0])

    def blob_point(self, depth, mask):
        """Median 3D point (camera frame, m) of the blob's pixels."""
        fx, fy, cx, cy = self.K
        vv, uu = np.nonzero(mask)
        zz = depth[vv, uu]
        pts = np.stack([(uu - cx) / fx * zz, (vv - cy) / fy * zz, zz], axis=1)
        return np.median(pts, axis=0)

    def step(self):
        if self.K is None:
            return
        if DETECTOR == "nano":
            self.poll_nano()
            if self.pending is not None:         # the Nano is still busy with the previous frame
                return
        p = self.pair()
        if p is None:
            return
        rgb_msg, d_msg = p
        t = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None and self.last_t <= t < self.last_t + (DETECT_EVERY - 0.5) / 60.0:
            return                               # too soon after the last detected frame (sim time; 60 frames/s)
        self.last_t = t
        img = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, -1)[..., :3]
        depth = np.frombuffer(d_msg.data, np.float32).reshape(d_msg.height, d_msg.width)
        h, w = depth.shape
        if DETECTOR == "nano":
            self.send_nano(rgb_msg, img, depth, t)
            return
        torch = self.torch
        with torch.inference_mode():
            x = torch.from_numpy(img.copy()).permute(2, 0, 1).float().div(255).to(self.dev)
            out = self.model([x])[0]
        keep = (out["labels"] == PERSON_LABEL) & (out["scores"] >= SCORE_MIN)
        boxes = out["boxes"][keep].round().int().cpu().numpy().clip(0, [w, h, w, h])
        scores = out["scores"][keep].cpu().numpy()
        self.finish(rgb_msg, img, depth, boxes, scores)

    def send_nano(self, rgb_msg, img, depth, t):
        if not self.link.connected:              # show that detection is off instead of freezing the image
            self.finish(rgb_msg, img, depth, np.zeros((0, 4), int), np.zeros(0), banner="Nano detector offline")
            return
        self.req_id += 1
        if self.link.send(self.req_id, t, encode_frame(img)):
            self.pending = (self.req_id, rgb_msg, img, depth, time.time())

    def poll_nano(self):
        """Handle the Nano's replies; give up on a request after NANO_TIMEOUT_S."""
        while True:
            try:
                r = self.link.replies.get_nowait()
            except queue.Empty:
                break
            if self.pending is None or r.get("id") != self.pending[0]:
                continue                         # late reply to a request we already gave up on
            req_id, rgb_msg, img, depth, t_sent = self.pending; self.pending = None
            self.stat["rtt_ms"].append(1000 * (time.time() - t_sent)); self.stat["nano_ms"].append(r.get("ms", 0))
            h, w = depth.shape
            bx = [b for b in r.get("boxes", []) if b[4] >= NANO_SCORE_MIN]
            boxes = np.array([b[:4] for b in bx], float).reshape(-1, 4).round().astype(int).clip(0, [w, h, w, h])
            self.finish(rgb_msg, img, depth, boxes, np.array([b[4] for b in bx], float))
        if self.pending is not None and time.time() - self.pending[4] > NANO_TIMEOUT_S:
            self.get_logger().warn(f"nano: no reply in {NANO_TIMEOUT_S:.0f} s, dropping the link")
            self.stat["timeouts"] += 1; self.pending = None; self.link.drop(why="timeout")

    def publish_status(self):
        s = {"backend": DETECTOR, "fps": round(self.fps, 1)}
        if DETECTOR == "nano":
            avg = lambda v: round(float(np.mean(v[-20:])), 1) if v else None
            s.update(connected=self.link.connected, model=self.link.model, nano_ms=avg(self.stat["nano_ms"]),
                     rtt_ms=avg(self.stat["rtt_ms"]), timeouts=self.stat["timeouts"])
        self.pub_status.publish(String(data=json.dumps(s)))

    def finish(self, rgb_msg, img, depth, boxes, scores, banner=None):
        """Depth check on the boxes, then publish the annotated image, detections and distances."""
        people = self.people_from_boxes(depth, boxes, scores)

        vis = img.copy()
        if banner:
            cv2.putText(vis, banner, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 60, 60), 2, cv2.LINE_AA)
        dets = Detection2DArray(); dets.header = rgb_msg.header; dets.header.frame_id = "drone_camera"
        dists = []
        for mask, (x0, y0, x1, y1), s in people:
            pt = self.blob_point(depth, mask)
            dist = float(np.linalg.norm(pt))
            dists.append(dist)
            label = f"{dist:.2f} m"
            cv2.rectangle(vis, (x0, y0), (x1, y1), GREEN, 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
            ty = y0 - 6 if y0 - th - 8 > 0 else y1 + th + 6
            cv2.rectangle(vis, (x0, ty - th - 4), (x0 + tw + 6, ty + 4), GREEN, -1)
            cv2.putText(vis, label, (x0 + 3, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)

            d = Detection2D(); d.header = dets.header
            d.bbox.center.position.x = (x0 + x1) / 2.0; d.bbox.center.position.y = (y0 + y1) / 2.0
            d.bbox.size_x = float(x1 - x0); d.bbox.size_y = float(y1 - y0)
            hyp = ObjectHypothesisWithPose(); hyp.hypothesis.class_id = "person"; hyp.hypothesis.score = s
            hyp.pose.pose.position.x, hyp.pose.pose.position.y, hyp.pose.pose.position.z = map(float, pt)
            d.results.append(hyp); dets.detections.append(d)

        out_img = Image(); out_img.header = rgb_msg.header; out_img.height, out_img.width = vis.shape[:2]
        out_img.encoding = "rgb8"; out_img.step = vis.shape[1] * 3; out_img.data = vis.tobytes()
        self.pub_img.publish(out_img); self.pub_det.publish(dets); self.pub_dist.publish(Float32MultiArray(data=dists))

        self.n += 1
        if time.time() - self.t_log > 5:
            self.fps = self.n / (time.time() - self.t_log)
            extra = ""
            if DETECTOR == "nano":
                st = self.stat
                extra = (f", nano {np.mean(st['nano_ms'][-20:]):.0f} ms, round trip {np.mean(st['rtt_ms'][-20:]):.0f} ms"
                         if self.link.connected and st["rtt_ms"] else "" if self.link.connected else ", nano offline")
            self.get_logger().info(f"{self.fps:.1f} fps{extra}, people: {[round(x, 2) for x in dists]}")
            self.n = 0; self.t_log = time.time()


def main():
    rclpy.init()
    node = PeopleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
