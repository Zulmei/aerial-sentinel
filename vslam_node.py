# vslam_node.py -- ROS 2 node: visual(-inertial) SLAM for the drone camera with NVIDIA cuVSLAM (RGB-D + IMU).
#   Start it with run_vslam.sh (sets up Isaac Sim's bundled ROS 2 + cuVSLAM + CUDA libraries), not plain python.
# In:  /rgb (rgb8) + /depth (32FC1, metres to the image plane), same stamps (ros_rgb_publisher.py), Camera_Pseudo_Depth
#      /imu + /imu/extrinsics  RealSense IMU, one sample per sim frame (ros_rgb_publisher.py); used if it arrives
#      /drone/camera_pose   only ONCE, to place the start of the estimated path in the room (a real drone knows where it
#                           took off); after that the estimate uses the camera images only
# Out: /vslam/camera_pose   geometry_msgs/PoseStamped, estimated camera pose in the world frame (same convention as
#                           /drone/camera_pose: orientation of the USD camera, x right, y up, looking along -z)
#      /vslam/status        std_msgs/String JSON: state, frames, lost frames, restarts, loop closures, ms per frame
# How: cuVSLAM tracks image features with the depth image giving their distance (visual odometry), and its SLAM part
# keeps a map of what it has seen and corrects drift when the drone comes back to a place it knows (loop closure).
# If tracking is lost the tracker is restarted from the last good estimate (no ground truth is used for that).
# IMU (cuVSLAM Multisensor mode, VSLAM_IMU=1; OFF by default): keeps the estimate level - without it roll/pitch drift tilted the path and the height
# was off by up to ~1 m. The IMU is weighted weakly (VSLAM_IMU_NOISE = 3000 x a typical IMU's noise): trusted fully,
# cuVSLAM's position slid sideways by metres and loop closure failed (replays of a recorded sweep, 2026-11-15:
# RGB-D 31-34 cm mean error, 2.4 deg tilt; IMU x3000 17-20 cm, 0.6 deg; IMU x1 23-176 cm, run to run).
# But on a second flight (flown on SLAM, 2026-11-15) the IMU made the position over the floor much WORSE (horizontal
# error 33-60 cm mean, up to 1.8 m, at every IMU weight) while RGB-D alone gave 18 cm (max 44 cm), and RGB-D was also
# fine on the first flight (29 cm, max 67 cm). The IMU data was checked and is clean in both. Navigation only needs the
# horizontal position (the height comes from the flight controller), so RGB-D alone is the default: it is repeatable
# and has the smaller worst case. Its height drifts (tilt ~3 deg), which only matters for the dashboard's 3D error.
# Start: tracking begins only when the depth image says the drone is in the air (median depth > VSLAM_START_DEPTH);
# on the ground the camera sits a few cm above the floor and the tracker starts badly in every mode.
import json, os, time
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, Imu
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import cuvslam as cv

USE_SLAM = os.environ.get("VSLAM_SLAM", "1") == "1"   # loop closure on top of visual odometry
# VSLAM_SYNC=1: bundle adjustment and loop closure inside each track() call instead of in background threads. That
# made the IMU mode repeatable in replays, but live it stalled the tracker during flight (128 ms per image on average,
# vs ~8 ms) so its positions arrived late. Without the IMU the background mode is as accurate (replays 2026-11-15,
# horizontal error 14-28 cm mean / 35-77 cm max on two flights), so it is the default.
SYNC = os.environ.get("VSLAM_SYNC", "0") == "1"
DEPTH_SCALE = 1000.0                                  # depth is handed to cuVSLAM as uint16 millimetres
OPT = np.diag([1.0, -1.0, -1.0])                      # optical frame (x right, y down, z forward) <-> USD camera frame
USE_IMU = os.environ.get("VSLAM_IMU", "0") == "1"   # off by default since 2026-11-15, see the header
IMU_NOISE = float(os.environ.get("VSLAM_IMU_NOISE", "3000"))     # scale on the noise model below (see header)
IMU_RATE = 60.0                                                  # one sample per physics step
START_DEPTH = float(os.environ.get("VSLAM_START_DEPTH", "1.0"))  # m, median depth needed to start tracking
QOS = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
QOS_IMU = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
QOS_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """(x, y, z, w) of a rotation matrix."""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * np.sqrt(1.0 + t)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R))); j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s; q[j] = (R[j, i] + R[i, j]) / s; q[k] = (R[k, i] + R[i, k]) / s; q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def pose_to_T(p):
    T = np.eye(4); T[:3, :3] = quat_to_R(*[float(v) for v in p.rotation]); T[:3, 3] = [float(v) for v in p.translation]
    return T


stamp_ns = lambda h: h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


class VSlam(Node):
    def __init__(self):
        super().__init__("vslam")
        self.K = None; self.trk = None
        self.rgb = {}; self.depth = {}; self.cam_true = {}
        self.anchor = None          # world_from_tracker-start (optical frames), set when a tracker starts
        self.last_world = None      # last good estimated world_from_optical
        self.last_t = None
        self.imu_buf = []           # (stamp_ns, acc, gyro) not yet handed to the tracker
        self.imu_last = None        # stamp of the newest IMU sample received
        self.rig_from_imu = None    # from /imu/extrinsics
        self.trk_imu = False        # the current tracker uses the IMU
        self.ready = []             # (t, rgb msg, depth msg) pairs waiting for their IMU sample
        self.st = {"state": "waiting", "frames": 0, "lost": 0, "restarts": 0, "loop_closures": 0, "ms": None,
                   "slam": USE_SLAM, "imu": False, "imu_samples": 0}
        self.ms = []
        self.create_subscription(CameraInfo, "/camera_info", self.on_info, QOS)
        self.create_subscription(Image, "/rgb", lambda m: self.on_img(m, self.rgb), QOS)
        self.create_subscription(Image, "/depth", lambda m: self.on_img(m, self.depth), QOS)
        self.create_subscription(PoseStamped, "/drone/camera_pose", self.on_cam_true, 50)
        if USE_IMU:
            self.create_subscription(Imu, "/imu", self.on_imu, QOS_IMU)
            self.create_subscription(String, "/imu/extrinsics", self.on_extr, QOS_LATCHED)
        self.pub_pose = self.create_publisher(PoseStamped, "/vslam/camera_pose", 10)
        self.pub_status = self.create_publisher(String, "/vslam/status", 10)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(f"vslam ready (cuVSLAM {cv.get_version()[0]}, RGB-D{' + IMU x' + str(IMU_NOISE) + ' noise' if USE_IMU else ''}, "
                               f"loop closure {'on' if USE_SLAM else 'off'}, {'synchronous' if SYNC else 'background'} optimisation, start at depth > {START_DEPTH} m)")

    def on_extr(self, m):
        self.rig_from_imu = np.array(json.loads(m.data)["rig_from_imu"], dtype=float)

    def on_imu(self, m):
        t = stamp_ns(m.header)
        if self.imu_last is not None and t <= self.imu_last:
            if t < self.imu_last - 500_000_000:     # sim time went back (Stop + Play)
                self.imu_buf.clear()
            else:
                return
        self.imu_last = t
        a, w = m.linear_acceleration, m.angular_velocity
        self.imu_buf.append((t, [a.x, a.y, a.z], [w.x, w.y, w.z]))
        del self.imu_buf[:-600]
        self.process_ready()

    def on_info(self, m):
        self.K = (m.width, m.height, m.k[0], m.k[4], m.k[2], m.k[5])

    def on_cam_true(self, m):
        # Only used to place the very first estimate in the room (see the header comment).
        if self.anchor is None and self.last_world is None:
            p, q = m.pose.position, m.pose.orientation
            T = np.eye(4); T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w) @ OPT; T[:3, 3] = [p.x, p.y, p.z]
            self.cam_true[stamp_ns(m.header)] = T
            while len(self.cam_true) > 300:
                del self.cam_true[min(self.cam_true)]

    def imu_live(self, t):
        return USE_IMU and self.rig_from_imu is not None and self.imu_last is not None and \
            abs(self.imu_last - t) < 1_000_000_000

    def new_tracker(self, t):
        w, h, fx, fy, cx, cy = self.K
        cam = cv.Camera(size=(w, h), principal=(cx, cy), focal=(fx, fy))
        self.trk_imu = self.imu_live(t)
        imus = []
        if self.trk_imu:
            odom = cv.Tracker.OdometryConfig(
                odometry_mode=cv.Tracker.OdometryMode.Multisensor, async_sba=not SYNC,
                multisensor_settings=cv.Tracker.OdometryMultisensorSettings(
                    depth_camera_ids=[0], depth_scale_factor=DEPTH_SCALE, enable_depth_stereo_tracking=False))
            M = self.rig_from_imu; n = IMU_NOISE
            imus = [cv.ImuCalibration(rig_from_imu=cv.Pose(rotation=list(R_to_quat(M[:3, :3])), translation=M[:3, 3].tolist()),
                                      gyroscope_noise_density=1.7e-4 * n, gyroscope_random_walk=1.9e-5 * n,
                                      accelerometer_noise_density=2.0e-3 * n, accelerometer_random_walk=3.0e-3 * n,
                                      frequency=IMU_RATE)]
            self.imu_buf = [s for s in self.imu_buf if s[0] >= t]   # older samples belong before this tracker's start
        else:
            odom = cv.Tracker.OdometryConfig(
                odometry_mode=cv.Tracker.OdometryMode.RGBD, async_sba=not SYNC,
                rgbd_settings=cv.Tracker.OdometryRGBDSettings(depth_scale_factor=DEPTH_SCALE, depth_camera_id=0))
        slam = cv.Tracker.SlamConfig(sync_mode=SYNC) if USE_SLAM else None
        self.trk = cv.Tracker(cv.Rig(cameras=[cam], imus=imus), odom, slam)
        self.st["imu"] = self.trk_imu
        self.trk_t = None           # time of the last frame this tracker tracked
        self.anchor = None

    def on_img(self, m, store):
        store[stamp_ns(m.header)] = m
        for t in sorted(set(self.rgb) & set(self.depth)):
            self.ready.append((t, self.rgb.pop(t), self.depth.pop(t)))
        for s in (self.rgb, self.depth):
            while len(s) > 20:
                del s[min(s)]
        self.process_ready()

    def process_ready(self):
        """Track complete rgb+depth pairs in order; with the IMU on, wait (briefly) until the frame's IMU sample is in."""
        self.ready.sort(key=lambda x: x[0])
        while self.ready:
            t = self.ready[0][0]
            if self.imu_live(t) and self.imu_last < t and len(self.ready) < 5:
                return
            self.step(*self.ready.pop(0))

    def step(self, t, r, d):
        if self.K is None:
            return
        if self.last_t is not None and t <= self.last_t:
            if t < self.last_t - 500_000_000:   # sim time went back (Stop + Play): start over
                self.trk = None; self.last_world = None; self.cam_true.clear()
                self.st.update(state="waiting", frames=0, lost=0, restarts=0, loop_closures=0, imu_samples=0)
            else:
                return                          # duplicate / out of order frame
        self.last_t = t
        img = np.frombuffer(r.data, np.uint8).reshape(r.height, r.width, -1)[..., :3]
        dep = np.frombuffer(d.data, np.float32).reshape(d.height, d.width)
        if self.trk is None and self.last_world is None:     # first start: wait until the drone is in the air
            valid = dep[np.isfinite(dep) & (dep > 0)]
            if valid.size == 0 or float(np.median(valid)) < START_DEPTH:
                self.st["state"] = "waiting for take-off"
                self.imu_buf = [s for s in self.imu_buf if s[0] > t]
                return
        if self.trk is None:
            self.new_tracker(t)
        if self.trk_imu:                        # every IMU sample up to and including this frame's time, in order
            n = 0
            for s in self.imu_buf:
                if s[0] > t:
                    break
                n += 1
                if self.trk_t is not None and s[0] < self.trk_t:   # arrived after a later frame was tracked: too late
                    continue
                self.trk.register_imu_measurement(0, cv.ImuMeasurement(timestamp_ns=s[0], linear_accelerations=s[1],
                                                                      angular_velocities=s[2]))
            del self.imu_buf[:n]; self.st["imu_samples"] += n
        dep16 = np.clip(np.nan_to_num(dep, nan=0.0, posinf=0.0, neginf=0.0) * DEPTH_SCALE, 0, 65535).astype(np.uint16)
        t0 = time.perf_counter()
        odom, slam_pose = self.trk.track(t, [np.ascontiguousarray(img)], depths=[dep16])
        self.trk_t = t
        self.ms.append((time.perf_counter() - t0) * 1000); self.ms = self.ms[-100:]
        self.st["frames"] += 1
        if odom.world_from_rig is None:
            self.st["lost"] += 1; self.st["state"] = "lost"
            if self.anchor is not None:         # restart from the last good estimate on the next frame
                self.trk = None; self.st["restarts"] += 1
            return
        T_track = pose_to_T(slam_pose if slam_pose is not None else odom.world_from_rig.pose)
        if self.anchor is None:
            if self.last_world is not None:     # restart after a loss: continue from the last estimate
                start = self.last_world
            else:                               # very first start: the known take-off pose
                if not self.cam_true:
                    return
                k = min(self.cam_true, key=lambda s: abs(s - t))
                if abs(k - t) > 50_000_000:
                    return
                start = self.cam_true[k]
            self.anchor = start @ np.linalg.inv(T_track)
            self.cam_true.clear()
        W = self.anchor @ T_track
        self.last_world = W; self.st["state"] = "tracking"
        if USE_SLAM and self.trk.slam is not None and self.st["frames"] % 30 == 0:
            try:
                self.st["loop_closures"] = len(self.trk.slam.get_loop_closure_poses())
            except Exception:
                pass
        m = PoseStamped(); m.header = r.header; m.header.frame_id = "world"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in W[:3, 3])
        qx, qy, qz, qw = R_to_quat(W[:3, :3] @ OPT)
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
        self.pub_pose.publish(m)

    def publish_status(self):
        self.st["ms"] = round(float(np.mean(self.ms)), 1) if self.ms else None
        self.pub_status.publish(String(data=json.dumps(self.st)))


def main():
    rclpy.init()
    node = VSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
