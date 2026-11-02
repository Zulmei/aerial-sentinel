# people_viewer.py -- "Drone People Detection" window inside Isaac Sim (visible in the web viewer).
# Shows /people/image_annotated live and lists the distances from /people/distances.
#   exec(open("/isaac-sim/people_viewer.py").read())        close it with people_viewer["close"]()
import time, numpy as np, rclpy, omni.kit.app, omni.ui as ui
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as _RosImage
from std_msgs.msg import Float32MultiArray as _RosFloats

if "people_viewer" in globals():
    people_viewer["close"]()


def _make_people_viewer():
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("people_viewer")
    state = {"img": None, "dists": None, "t_img": 0.0}
    node.create_subscription(_RosImage, "/people/image_annotated", lambda m: state.update(img=m, t_img=time.time()), qos_profile_sensor_data)
    node.create_subscription(_RosFloats, "/people/distances", lambda m: state.update(dists=list(m.data)), 10)

    provider = ui.ByteImageProvider()
    win = ui.Window("Drone People Detection", width=680, height=520)
    with win.frame:
        with ui.VStack(spacing=4):
            ui.ImageWithProvider(provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
            label = ui.Label("waiting for /people/image_annotated ...", height=24)

    def on_update(_):
        for _ in range(10):                      # drain pending ROS messages without blocking the app
            rclpy.spin_once(node, timeout_sec=0)
        m = state["img"]
        if m is not None:
            state["img"] = None
            rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            rgba = np.concatenate([rgb, np.full((m.height, m.width, 1), 255, np.uint8)], axis=2)
            if hasattr(provider, "set_data_array"):
                provider.set_data_array(rgba, [m.width, m.height])
            else:
                provider.set_bytes_data(rgba.flatten().tolist(), [m.width, m.height])
        d = state["dists"]
        if time.time() - state["t_img"] > 2:
            label.text = "no detector output (is the simulation playing and the detector running?)"
        elif d is not None:
            label.text = "no people in view" if not d else "people: " + ",  ".join(f"#{i + 1} {x:.2f} m" for i, x in enumerate(d))

    sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update, name="people_viewer")

    def close():
        nonlocal sub
        if state.get("closed"):
            return
        state["closed"] = True
        sub = None
        win.visible = False
        win.destroy()
        node.destroy_node()

    return {"close": close, "node": node, "window": win, "state": state, "sub": lambda: sub}


people_viewer = _make_people_viewer()
print("people viewer window open")
