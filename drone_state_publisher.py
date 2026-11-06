# drone_state_publisher.py -- publishes what the dashboard needs from inside Isaac Sim, stamped with simulation time:
#   /drone/pose            geometry_msgs/PoseStamped  drone body in the world (frame "world", z up)
#   /drone/camera_pose     geometry_msgs/PoseStamped  downward camera (Camera_Pseudo_Depth, the one the detector uses) in
#                                                     the world, USD camera convention: looks along its -Z, +Y is image up
#   /people/ground_truth   geometry_msgs/PoseArray    where the people really are (floor positions), for "people in view"
# and writes the static floor plan once to /isaac-sim/dashboard_floorplan.json.
#   exec(open("/isaac-sim/drone_state_publisher.py").read())        stop with drone_state_publisher["close"]()
import json
import rclpy, omni.kit.app, omni.timeline, omni.usd
import omni.physics.tensors as _pt
from pxr import Gf, Usd, UsdGeom, UsdUtils
from geometry_msgs.msg import PoseStamped as _PoseStamped, PoseArray as _PoseArray, Pose as _Pose
from isaacsim.core.simulation_manager import SimulationManager

if "drone_state_publisher" in globals():
    drone_state_publisher["close"]()

FLOORPLAN_PATH = "/isaac-sim/dashboard_floorplan.json"


def _write_floorplan(stage, path=FLOORPLAN_PATH):
    """Top-down rectangles (x0, y0, x1, y1) of the room's walls and table, the take-off spot and the camera intrinsics."""
    bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    def rect(prim):
        r = bb.ComputeWorldBound(prim).ComputeAlignedRange()
        return [round(r.GetMin()[0], 3), round(r.GetMin()[1], 3), round(r.GetMax()[0], 3), round(r.GetMax()[1], 3)]
    walls, table = [], None
    for c in stage.GetPrimAtPath("/World/simple_room").GetChildren():
        n = c.GetName().lower()
        if ("wall" in n or "window_frame_side" in n) and "rim" not in n:
            walls.append(rect(c))
        elif n.startswith("table"):
            table = rect(c)
    xs = [v for w in walls for v in (w[0], w[2])]; ys = [v for w in walls for v in (w[1], w[3])]
    iris = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath("/World/iris")).ExtractTranslation()
    plan = {"bounds": [min(xs), min(ys), max(xs), max(ys)], "walls": walls, "table": table,
            "takeoff": [round(iris[0], 3), round(iris[1], 3)],
            "camera": {"width": 640, "height": 400, "fx": 317.04, "fy": 317.04, "cx": 320.0, "cy": 200.0}, "floor_z": 0.0}
    with open(path, "w") as f:
        json.dump(plan, f, indent=1)
    return plan


def _make_drone_state_publisher(body_path="/World/iris/body",
                                cam_path="/World/iris/body/rsd455/RSD455/Camera_Pseudo_Depth", people_root="/World/People"):
    stage = omni.usd.get_context().get_stage()
    xfc = UsdGeom.XformCache()
    cam_in_body = xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(cam_path)) * \
        xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)).GetInverse()   # fixed mount (camera rigid body is disabled)
    floorplan = _write_floorplan(stage)
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("drone_state_publisher")
    pub_pose = node.create_publisher(_PoseStamped, "/drone/pose", 10)
    pub_cam = node.create_publisher(_PoseStamped, "/drone/camera_pose", 10)
    pub_gt = node.create_publisher(_PoseArray, "/people/ground_truth", 10)
    tl = omni.timeline.get_timeline_interface()
    st = {"sv": None, "view": None, "frames": 0, "sent": 0, "err": None}

    def stamp(msg, t):
        msg.header.stamp.sec = int(t); msg.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1_000_000_000
        msg.header.frame_id = "world"

    def fill(pose, m):
        p = m.ExtractTranslation(); q = m.ExtractRotationQuat()
        pose.position.x, pose.position.y, pose.position.z = p[0], p[1], p[2]
        im = q.GetImaginary()
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = im[0], im[1], im[2], q.GetReal()

    def people_positions():
        root = omni.usd.get_context().get_stage().GetPrimAtPath(people_root)
        cache = UsdGeom.XformCache()
        return [cache.GetLocalToWorldTransform(p).ExtractTranslation() for p in root.GetChildren()] if root else []

    def on_update(_):
        if not tl.is_playing():
            st.update(sv=None, view=None, frames=0)
            return
        st["frames"] += 1
        try:
            if st["view"] is None:
                if st["frames"] < 15:            # physics views only work once the simulation has stepped a few times
                    return
                st["sv"] = _pt.create_simulation_view("numpy", stage_id=UsdUtils.StageCache.Get().GetId(
                    omni.usd.get_context().get_stage()).ToLongInt())
                st["view"] = st["sv"].create_rigid_body_view(body_path)
            px, py, pz, qx, qy, qz, qw = (float(v) for v in st["view"].get_transforms()[0])
            body = Gf.Matrix4d().SetTransform(Gf.Rotation(Gf.Quatd(qw, qx, qy, qz)), Gf.Vec3d(px, py, pz))
            t = SimulationManager.get_simulation_time()
            m = _PoseStamped(); stamp(m, t); fill(m.pose, body); pub_pose.publish(m)
            c = _PoseStamped(); stamp(c, t); fill(c.pose, cam_in_body * body); pub_cam.publish(c)
            if st["frames"] % 10 == 0:           # people may be moved by other scripts later; cheap enough every 10 frames
                g = _PoseArray(); stamp(g, t)
                for p in people_positions():
                    q = _Pose(); q.position.x, q.position.y, q.position.z = p[0], p[1], p[2]; q.orientation.w = 1.0
                    g.poses.append(q)
                pub_gt.publish(g)
            st["sent"] += 1
        except Exception as e:                   # keep the app running; the error is visible in drone_state_publisher["stats"]
            st["err"] = repr(e); st.update(sv=None, view=None, frames=0)

    sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update, name="drone_state_publisher")

    def close():
        nonlocal sub
        if st.get("closed"):
            return
        st["closed"] = True
        sub = None
        st.update(sv=None, view=None)
        node.destroy_node()

    return {"close": close, "stats": st, "floorplan": floorplan}


drone_state_publisher = _make_drone_state_publisher()
print("drone state publisher installed (/drone/pose, /drone/camera_pose, /people/ground_truth)")
