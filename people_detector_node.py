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
import os, time
import numpy as np, cv2, torch, torchvision, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray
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


class PeopleDetector(Node):
    def __init__(self):
        super().__init__("people_detector")
        self.dev = "cuda" if torch.cuda.is_available() else "cpu"
        w = torchvision.models.detection.FasterRCNN_ResNet50_FPN_Weights.COCO_V1
        self.model = torchvision.models.detection.fasterrcnn_resnet50_fpn(weights=w).eval().to(self.dev)
        self.model.transform.min_size = (400 * DETECT_SCALE,)
        self.model.transform.max_size = 640 * DETECT_SCALE
        self.K = None; self.depth = {}; self.rgb = None; self.last_t = None
        self.create_subscription(CameraInfo, "/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/depth", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, "/rgb", self.on_rgb, qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, "/people/image_annotated", 10)
        self.pub_det = self.create_publisher(Detection2DArray, "/people/detections", 10)
        self.pub_dist = self.create_publisher(Float32MultiArray, "/people/distances", 10)
        self.create_timer(0.02, self.step)      # process the newest frame; frames that arrive meanwhile are dropped
        self.n = 0; self.t_log = time.time()
        self.get_logger().info(f"people_detector ready on {self.dev}, detecting every {DETECT_EVERY} sim frame(s)")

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
        with torch.inference_mode():
            t = torch.from_numpy(img.copy()).permute(2, 0, 1).float().div(255).to(self.dev)
            out = self.model([t])[0]
        keep = (out["labels"] == PERSON_LABEL) & (out["scores"] >= SCORE_MIN)
        h, w = depth.shape
        boxes = out["boxes"][keep].round().int().cpu().numpy().clip(0, [w, h, w, h])
        scores = out["scores"][keep].cpu().numpy()
        people = self.people_from_boxes(depth, boxes, scores)

        vis = img.copy()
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
            self.get_logger().info(f"{self.n / (time.time() - self.t_log):.1f} fps, people: {[round(x, 2) for x in dists]}")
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
