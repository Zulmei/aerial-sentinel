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
#   exec(open("/isaac-sim/ros_rgb_publisher.py").read())        stop with ros_rgb_publisher["close"]()
import numpy as np, rclpy, omni.kit.app, omni.timeline, omni.usd, omni.graph.core as og, omni.replicator.core as rep
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as _RosImage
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


def _make_ros_rgb_publisher(graph="/Graph/ROS_DroneCamera", topic="/rgb", depth_topic="/depth"):
    og.Controller.attribute("inputs:enabled", og.Controller.node(f"{graph}/RGBPublish")).set(False)
    og.Controller.attribute("inputs:enabled", og.Controller.node(f"{graph}/DepthPublish")).set(False)
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    dann = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("drone_rgb_publisher")
    pub = node.create_publisher(_RosImage, topic, qos_profile_sensor_data)
    dpub = node.create_publisher(_RosImage, depth_topic, qos_profile_sensor_data)
    tl = omni.timeline.get_timeline_interface()
    stats = {"sent": 0, "played": 0, "rp": None, "depth_rp": None, "depth_sent": 0}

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
print("drone /rgb + /depth publisher installed (starts sending when the simulation plays)")
