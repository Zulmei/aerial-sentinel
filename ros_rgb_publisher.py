# ros_rgb_publisher.py -- publishes the drone camera's colour image on /rgb from inside Isaac Sim.
# Why: in Isaac Sim 6.0 the ROS_DroneCamera graph's RGB publisher sends all-zero (black) images. The colour it receives
# is valid, but the built-in RGBA->RGB conversion node (LdrColorSDIsaacConvertRGBAToRGB) outputs zeros. The depth
# path is unaffected. This script disables that publisher (and detaches the writer it leaves running once the
# simulation has played, which otherwise keeps sending black frames) and publishes /rgb from the "rgb" annotator instead, on the
# same render product (so it stays pixel-aligned with /depth) and stamped with simulation time like the graph's topics.
# It also publishes /depth (32FC1, metres to the image plane) from the "distance_to_image_plane" annotator with the SAME
# stamp as /rgb: the graph's own /depth arrived only ~4 times per second with stamps on a different time grid, so rgb and
# depth rarely matched (measured 2026-11-12: 5 common stamps in 6 s). Matching pairs are needed by Visual SLAM (RGB-D)
# and keep the people detector's depth from lagging behind its image.
# It also publishes the RealSense IMU (Imu_Sensor) on /imu every simulated frame with the same stamp (one sample per
# physics step, 60 Hz sim time), RELIABLE so no samples are lost even when image frames are, plus the camera<-IMU
# transform once on the latched topic /imu/extrinsics, for visual-inertial SLAM (vslam_node.py).
#   exec(open("/isaac-sim/ros_rgb_publisher.py").read())        stop with ros_rgb_publisher["close"]()
import numpy as np, rclpy, omni.kit.app, omni.timeline, omni.usd, omni.graph.core as og, omni.replicator.core as rep
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile as _QoS, ReliabilityPolicy as _Rel, DurabilityPolicy as _Dur
from sensor_msgs.msg import Image as _RosImage, Imu as _RosImu
from std_msgs.msg import String as _RosString
from pxr import UsdGeom as _UsdGeom
import json as _json
from isaacsim.core.simulation_manager import SimulationManager
from omni.replicator.core.scripts.writers import WriterRegistry as _WriterRegistry

if "ros_rgb_publisher" in globals():
    ros_rgb_publisher["close"]()


def _detach_graph_image_writers(rp, topic):
    """Detach ROS image writers the graph already attached to rp for topic (disabling the node does not remove them)."""
    gone = []
    for w in list(_WriterRegistry._active_writers.get((rp,), {}).values()):
        if getattr(w, "node_type_id", "") == "isaacsim.ros2.bridge.ROS2PublishImage" and w._kwargs.get("topicName") == topic:
            w.detach()
            gone.append(w)
    return len(gone)


def _imu_extrinsics(cam_path, imu_path):
    """rig_from_imu: 4x4 (column vectors) taking IMU-frame vectors to the camera's OPTICAL frame (x right, y down,
    z forward), which is the frame cuVSLAM uses for the camera rig."""
    stage = omni.usd.get_context().get_stage()
    xfc = _UsdGeom.XformCache()
    m = xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(imu_path)) * \
        xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(cam_path)).GetInverse()   # Gf row vectors: imu -> USD camera
    T = np.array(m, dtype=float).T
    T[:3, :3] /= np.linalg.norm(T[:3, :3], axis=0)
    return (np.diag([1.0, -1.0, -1.0, 1.0]) @ T).tolist()


def _make_ros_rgb_publisher(graph="/Graph/ROS_DroneCamera", topic="/rgb", depth_topic="/depth",
                            cam_path="/World/iris/body/rsd455/RSD455/Camera_Pseudo_Depth",
                            imu_path="/World/iris/body/rsd455/RSD455/Imu_Sensor"):
    og.Controller.attribute("inputs:enabled", og.Controller.node(f"{graph}/RGBPublish")).set(False)
    og.Controller.attribute("inputs:enabled", og.Controller.node(f"{graph}/DepthPublish")).set(False)
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    dann = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("drone_rgb_publisher")
    pub = node.create_publisher(_RosImage, topic, qos_profile_sensor_data)
    dpub = node.create_publisher(_RosImage, depth_topic, qos_profile_sensor_data)
    ipub = node.create_publisher(_RosImu, "/imu", _QoS(depth=500, reliability=_Rel.RELIABLE))
    xpub = node.create_publisher(_RosString, "/imu/extrinsics",
                                 _QoS(depth=1, reliability=_Rel.RELIABLE, durability=_Dur.TRANSIENT_LOCAL))
    imu = {"sensor": None, "sent": 0, "err": None, "extr": False}
    tl = omni.timeline.get_timeline_interface()
    stats = {"sent": 0, "played": 0, "rp": None, "depth_rp": None, "depth_sent": 0,
             "hook": None,                        # optional f(t, rgb, depth): sees every published frame (recording)
             "imu": imu}

    def publish_imu(t, header):
        """One IMU sample per simulated frame, same stamp as the images of that frame."""
        try:
            if imu["sensor"] is None:
                import isaacsim.sensors.experimental.physics as _sep
                imu["sensor"] = _sep.IMUSensor(imu_path)
            if not imu["extr"]:
                xpub.publish(_RosString(data=_json.dumps({"rig_from_imu": _imu_extrinsics(cam_path, imu_path),
                                                          "frame": "camera optical (x right, y down, z forward)"})))
                imu["extr"] = True
            r = imu["sensor"].get_sensor_reading()
            if not r.is_valid:
                return
            im = _RosImu(); im.header.stamp = header.stamp; im.header.frame_id = "imu"   # not the image's header object
            im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = (
                float(r.linear_acceleration_x), float(r.linear_acceleration_y), float(r.linear_acceleration_z))
            im.angular_velocity.x, im.angular_velocity.y, im.angular_velocity.z = (
                float(r.angular_velocity_x), float(r.angular_velocity_y), float(r.angular_velocity_z))
            im.orientation_covariance[0] = -1.0          # no orientation estimate
            ipub.publish(im)
            imu["sent"] += 1
        except Exception as e:                           # the IMU must never stop the image publishing
            imu["err"] = repr(e); imu["sensor"] = None

    def attach_to_render_product():
        """The graph creates its render product on the first played frame of a freshly opened scene, so attach
        (or re-attach) once it exists."""
        rp = og.Controller.attribute("outputs:renderProductPath", og.Controller.node(f"{graph}/RenderProduct")).get()
        if not rp or rp == stats["rp"] or not omni.usd.get_context().get_stage().GetPrimAtPath(rp).IsValid():
            return
        if stats["rp"]:
            for a in (ann, dann):
                try:
                    a.detach()
                except Exception:
                    pass
            stats["depth_rp"] = None
        ann.attach([rp])
        stats["rp"] = rp

    def on_update(_):
        if not tl.is_playing():
            stats["played"] = 0
            return
        stats["played"] += 1
        if stats["played"] <= 10:                # render product appears / graph (re)attaches its writer on the first frames of each play
            attach_to_render_product()
            if stats["rp"]:
                _detach_graph_image_writers(stats["rp"], topic)
                _detach_graph_image_writers(stats["rp"], depth_topic)
        if not stats["rp"]:
            return
        if stats["played"] > 10 and stats["depth_rp"] != stats["rp"]:
            dann.attach([stats["rp"]])           # after the graph's depth writer is gone (same-name annotators are shared)
            stats["depth_rp"] = stats["rp"]
        x = ann.get_data()
        if not getattr(x, "size", 0):
            return
        rgb = np.ascontiguousarray(x[..., :3])
        t = SimulationManager.get_simulation_time()
        m = _RosImage()
        m.header.stamp.sec = int(t); m.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1_000_000_000
        m.header.frame_id = "world"
        publish_imu(t, m.header)                 # before the images, so it is there when the frame arrives
        m.height, m.width = rgb.shape[:2]; m.encoding = "rgb8"; m.step = m.width * 3; m.data = rgb.tobytes()
        pub.publish(m)
        stats["sent"] += 1
        if stats["depth_rp"]:
            d = dann.get_data()
            if getattr(d, "size", 0):
                d = np.ascontiguousarray(d, dtype=np.float32)
                dm = _RosImage(); dm.header = m.header
                dm.height, dm.width = d.shape[:2]; dm.encoding = "32FC1"; dm.step = dm.width * 4; dm.data = d.tobytes()
                dpub.publish(dm)
                stats["depth_sent"] += 1
                if stats["hook"] is not None:
                    try:
                        stats["hook"](t, rgb, d)
                    except Exception as e:       # a broken hook must not stop publishing
                        stats["hook"] = None; stats["hook_err"] = repr(e)

    sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update, name="drone_rgb_publisher")

    def close(restore_graph_publisher=True):
        nonlocal sub
        if stats.get("closed"):
            return
        stats["closed"] = True
        sub = None
        if stats["rp"]:
            for a in (ann, dann):
                try:
                    a.detach()
                except Exception:                # render product already gone (e.g. the stage was reopened)
                    pass
        node.destroy_node()
        if restore_graph_publisher:
            for name in ("RGBPublish", "DepthPublish"):
                try:
                    og.Controller.attribute("inputs:enabled", og.Controller.node(f"{graph}/{name}")).set(True)
                except Exception:
                    pass

    return {"close": close, "stats": stats, "sub": lambda: sub}


ros_rgb_publisher = _make_ros_rgb_publisher()
print("drone /rgb + /depth + /imu publisher installed (starts sending when the simulation plays)")
