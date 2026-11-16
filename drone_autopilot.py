# drone_autopilot.py -- simple autopilot for /World/iris on top of drone_keyboard_flight.py (needs drone_ctl).
#   exec(open("/isaac-sim/drone_autopilot.py").read())        stop with drone_autopilot["close"]()
# In:  /drone/goal       std_msgs/String, JSON: {"cmd": "takeoff" | "land" | "hold" | "goto" | "path" | "sweep" | "manual"
#                        | "nav", "x": .., "y": .., "z": .., "points": [[x, y], ...], "source": "slam" | "truth"}
#                        (sent by the dashboard)
#      /vslam/camera_pose + /vslam/status   (vslam_node.py) the drone's own position estimate
# Out: /drone/autopilot  std_msgs/String, JSON status: mode, target, waypoints left, message, navigation source
#                        (about 5 times a second)
# Navigation (where the drone is, which way it faces) comes from Visual SLAM by default ("nav" source "slam"): the
# drone navigates on its own estimate, not the simulator's. The simulator's true position is then only used for
# scoring on the dashboard. "truth" flies on the simulator's position instead (for comparison).
# What stays on the simulator either way: the flight controller underneath (drone_keyboard_flight.py: tilt, speed,
# height hold), like a real drone's flight controller with its own IMU, optical flow and barometer; and the height
# used here for climbing / landing.
# Without a SLAM position (before it starts, after take-off above ~1 m, or when it is lost or stops arriving) the
# drone does not move sideways: it hovers, and if that lasts AP_LOST_LAND s while in the air it lands where it is.
# It flies by calling drone_ctl["command"](vx, vy, vz, yaw_rate) every frame. Pressing any flight key hands control
# back to the keyboard at once (mode "manual"). Positions are held with a proportional controller, which also stops
# the slow drift of a hover with no command.
import json, math
import numpy as np
import rclpy, omni.kit.app, omni.timeline, omni.usd
from pxr import UsdGeom as _UsdGeom
from std_msgs.msg import String as _String
from geometry_msgs.msg import PoseStamped as _PoseStamped
from isaacsim.core.simulation_manager import SimulationManager as _SimMgr

if "drone_autopilot" in globals():
    drone_autopilot["close"]()

AP_CRUISE_Z = 2.7       # m: take-off / travel height (people show up from ~2.5 m; the ceiling slab is at ~3.4 m)
AP_MAX_Z = 3.0
AP_SPEED = 0.8          # m/s: horizontal travel speed (sim time)
AP_KP = 0.9             # 1/s: horizontal speed per m of position error
AP_VZ = 0.7             # m/s: climb / descent speed
AP_REACHED = 0.2        # m: a waypoint counts as reached this close
AP_WALL_MARGIN = 1.1    # m: targets are kept this far inside the room's outer bounds (clears the 0.8 m corner
                        # pillars plus the drone's own size) when the position is exact (navigating on the true position)
AP_WALL_MARGIN_SLAM = 1.7   # m: the same when navigating on SLAM: + 0.6 m for the estimate's error (RGB-D replays,
                            # horizontal: 18-29 cm mean, 44-67 cm max). The camera still sees the walls (+-1.7 m across
                            # a lane at 2.7 m high).
AP_SWEEP_LANE = 2.4     # m: spacing of the sweep's lanes (one 2.7 m image is ~3.4 m across its short side)
AP_NAV_STALE = 0.5      # s (sim): a SLAM position older than this is not used
AP_LOST_LAND = 10.0     # s (sim): in the air without a SLAM position for this long -> land where it is
AP_AIRBORNE_Z = 1.2     # m: above this the drone counts as in the air for AP_LOST_LAND
BODY_PATH = "/World/iris/body"
CAM_PATH = "/World/iris/body/rsd455/RSD455/Camera_Pseudo_Depth"


def _quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _make_autopilot():
    plan = json.load(open("/isaac-sim/dashboard_floorplan.json"))
    bx0, by0, bx1, by1 = plan["bounds"]
    lims = {src: (bx0 + mg, by0 + mg, bx1 - mg, by1 - mg)
            for src, mg in (("truth", AP_WALL_MARGIN), ("slam", AP_WALL_MARGIN_SLAM))}
    lim_now = lambda: lims[st["nav"]]                             # st is defined below

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("drone_autopilot")
    pub = node.create_publisher(_String, "/drone/autopilot", 10)
    tl = omni.timeline.get_timeline_interface()
    st = {"mode": "manual", "z": None, "points": [], "hold": None, "msg": "keyboard", "n": 0, "err": None,
          "goal_z": AP_CRUISE_Z, "nav": "slam", "nav_xy": None, "nav_yaw": None, "lost_since": None, "lost_s": 0.0}

    # The camera sits at a fixed place under the body: body pose = camera pose x (camera in body)^-1
    stage = omni.usd.get_context().get_stage(); xfc = _UsdGeom.XformCache()
    m = xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(CAM_PATH)) * \
        xfc.GetLocalToWorldTransform(stage.GetPrimAtPath(BODY_PATH)).GetInverse()     # Gf row vectors
    body_from_cam = np.array(m, dtype=float).T
    body_from_cam[:3, :3] /= np.linalg.norm(body_from_cam[:3, :3], axis=0)
    cam_from_body = np.linalg.inv(body_from_cam)
    slam = {"xy": None, "yaw": None, "t": None, "state": None}

    def on_slam_pose(m):
        p, q = m.pose.position, m.pose.orientation
        T = np.eye(4); T[:3, :3] = _quat_R(q.x, q.y, q.z, q.w); T[:3, 3] = [p.x, p.y, p.z]
        B = T @ cam_from_body
        slam.update(xy=(float(B[0, 3]), float(B[1, 3])), yaw=math.atan2(B[1, 0], B[0, 0]),
                    t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def on_slam_status(m):
        try:
            slam["state"] = json.loads(m.data).get("state")
        except ValueError:
            pass

    node.create_subscription(_PoseStamped, "/vslam/camera_pose", on_slam_pose, 10)
    node.create_subscription(_String, "/vslam/status", on_slam_status, 10)

    def nav_fix(now, last):
        """(x, y, yaw rad) the autopilot navigates on, or None when the chosen source has no usable position."""
        if st["nav"] == "truth":
            return (last["pos"][0], last["pos"][1], math.radians(last["yaw"])) if "pos" in last else None
        if slam["t"] is None or slam["state"] != "tracking":
            return None
        if slam["t"] > now + 0.5:                                 # from before a Stop + Play
            slam.update(xy=None, yaw=None, t=None); return None
        if now - slam["t"] > AP_NAV_STALE:
            return None
        return (*slam["xy"], slam["yaw"])

    def clamp_xy(x, y):
        lim = lim_now()
        return (min(max(float(x), lim[0]), lim[2]), min(max(float(y), lim[1]), lim[3]))

    def sweep_points():
        """Back-and-forth lanes along x, covering the room from the low-y side to the high-y side."""
        lim = lim_now()
        pts, y, flip = [], lim[1], False
        while y <= lim[3] + 1e-6:
            row = [(lim[0], y), (lim[2], y)]
            pts += row[::-1] if flip else row
            y += AP_SWEEP_LANE; flip = not flip
        if pts and pts[-1][1] < lim[3] - 0.5:                     # last lane right at the far side
            row = [(lim[0], lim[3]), (lim[2], lim[3])]
            pts += row[::-1] if flip else row
        return pts

    def on_goal(m):
        try:
            g = json.loads(m.data); cmd = g.get("cmd")
            fix = nav_fix(_SimMgr.get_simulation_time(), drone_ctl["st"].get("last") or {})
            pos = fix[:2] if fix else None                         # where the drone thinks it is (None: unknown)
            if cmd == "nav":
                if g.get("source") in ("slam", "truth"):
                    st["nav"] = g["source"]; st["lost_since"] = None
                    st["points"] = [clamp_xy(px, py) for px, py in st["points"]]
                    if st["mode"] in ("hold", "land"):
                        st["hold"] = None                          # re-taken from the new source
                return
            if cmd == "manual":
                st.update(mode="manual", points=[], msg="keyboard")
            elif cmd == "takeoff":
                st.update(mode="hold", goal_z=AP_CRUISE_Z, points=[], hold=clamp_xy(*pos[:2]) if pos else None,
                          msg=f"taking off to {AP_CRUISE_Z:.1f} m")
            elif cmd == "land":
                st.update(mode="land", points=[], hold=clamp_xy(*pos[:2]) if pos else None, msg="landing")
            elif cmd == "hold":
                st.update(mode="hold", points=[], hold=clamp_xy(*pos[:2]) if pos else None, msg="holding position")
            elif cmd == "goto":
                st.update(mode="path", points=[clamp_xy(g["x"], g["y"])], msg="flying to the point")
                if "z" in g: st["goal_z"] = min(max(float(g["z"]), 1.0), AP_MAX_Z)
            elif cmd == "path":
                st.update(mode="path", points=[clamp_xy(x, y) for x, y in g["points"]], msg="following the path")
            elif cmd == "sweep":
                pts = sweep_points()
                if pos:                                           # start at the nearer end
                    if math.hypot(pts[-1][0] - pos[0], pts[-1][1] - pos[1]) < math.hypot(pts[0][0] - pos[0], pts[0][1] - pos[1]):
                        pts = pts[::-1]
                st.update(mode="path", points=pts, goal_z=AP_CRUISE_Z, msg="sweeping the room")
            if not tl.is_playing() and cmd != "manual":
                st["msg"] += " (press Play to start)"
        except Exception as ex:
            st["err"] = repr(ex)

    sub_goal = node.create_subscription(_String, "/drone/goal", on_goal, 10)

    def on_update(_):
        try:
            rclpy.spin_once(node, timeout_sec=0)
            s = drone_ctl["st"]; last = s.get("last") or {}
            if s["pressed"] and st["mode"] != "manual":
                st.update(mode="manual", points=[], msg="keyboard (a flight key was pressed)")
            if st["mode"] == "manual":                             # keep the status' position current
                st["lost_since"] = None; st["lost_s"] = 0.0
                f = nav_fix(_SimMgr.get_simulation_time(), last) if tl.is_playing() else None
                st["nav_xy"] = f[:2] if f else None
            if tl.is_stopped() and st["mode"] != "manual":        # Stop resets the drone: never take off on the next Play
                st.update(mode="manual", points=[], hold=None, msg="simulation stopped")
            if tl.is_playing() and st["mode"] != "manual" and "pos" in last:
                z = last["pos"][2]                                # height: the flight controller's (see header)
                now = _SimMgr.get_simulation_time()
                fix = nav_fix(now, last)
                if fix:
                    x, y, yaw = fix; st["nav_xy"] = (x, y); st["nav_yaw"] = yaw; st["lost_since"] = None; st["lost_s"] = 0.0
                    if st["mode"] in ("hold", "land") and st["hold"] is None:
                        st["hold"] = clamp_xy(x, y)                # e.g. take-off: hold where SLAM first fixed
                else:
                    x = y = None; yaw = math.radians(last["yaw"]); st["nav_xy"] = None   # yaw only turns a zero command
                    if z > AP_AIRBORNE_Z:
                        if st["lost_since"] is None: st["lost_since"] = now
                        st["lost_s"] = now - st["lost_since"]
                        if st["lost_s"] > AP_LOST_LAND and st["mode"] != "land":
                            st.update(mode="land", points=[], hold=None,
                                      msg=f"no SLAM position for {AP_LOST_LAND:.0f} s: landing where it is")
                vwx = vwy = 0.0; vz = 0.0; target = None
                if st["mode"] == "land":
                    vz = -AP_VZ; target = st["hold"] if z > 0.4 and x is not None else None
                    if s.get("hold_z") is not None and s["hold_z"] < 0.1 and z < 0.25:
                        st.update(mode="manual", hold=None, msg="landed")
                else:
                    vz = max(-AP_VZ, min(AP_VZ, 1.2 * (st["goal_z"] - z)))
                    if st["mode"] == "path" and x is not None:
                        if not st["points"]:
                            st.update(mode="hold", hold=(x, y), msg="arrived, holding position")
                        else:
                            tx, ty = st["points"][0]
                            if math.hypot(tx - x, ty - y) < AP_REACHED:
                                st["points"].pop(0); st["hold"] = (tx, ty)
                                if not st["points"]:
                                    st.update(mode="hold", msg="arrived, holding position")
                    target = st["points"][0] if st["mode"] == "path" and st["points"] else st["hold"]
                    if x is None:
                        target = None                             # position unknown: hover (no sideways command)
                    if z <= 1.0 and st["mode"] == "path":
                        target = None                             # climb clear of the people before moving sideways
                if target:
                    ex, ey = target[0] - x, target[1] - y
                    vwx, vwy = AP_KP * ex, AP_KP * ey
                    sp = math.hypot(vwx, vwy)
                    if sp > AP_SPEED: vwx, vwy = vwx * AP_SPEED / sp, vwy * AP_SPEED / sp
                c, sn = math.cos(yaw), math.sin(yaw)
                drone_ctl["command"](c * vwx + sn * vwy, -sn * vwx + c * vwy, vz, 0.0)   # world -> heading frame
            st["n"] += 1
            if st["n"] % 12 == 0:
                tgt = st["points"][0] if st["mode"] == "path" and st["points"] else st["hold"] if st["mode"] in ("hold", "land") else None
                pub.publish(_String(data=json.dumps({
                    "mode": st["mode"], "msg": st["msg"], "playing": tl.is_playing(),
                    "target": [round(tgt[0], 3), round(tgt[1], 3)] if tgt else None, "goal_z": st["goal_z"],
                    "points": [[round(px, 3), round(py, 3)] for px, py in st["points"]][:200],
                    "limits": [round(v, 3) for v in lim_now()], "nav": st["nav"],
                    "nav_ok": st["nav_xy"] is not None,
                    "nav_xy": [round(v, 3) for v in st["nav_xy"]] if st["nav_xy"] else None,
                    "lost_s": round(st["lost_s"], 1) if st["lost_since"] is not None else None})))
        except Exception as ex:
            st["err"] = repr(ex)

    sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update, name="drone_autopilot")

    def close():
        nonlocal sub
        sub = None
        try: node.destroy_node()
        except Exception: pass

    return {"st": st, "close": close, "node": node, "limits": lims, "sweep_points": sweep_points, "slam": slam}


drone_autopilot = _make_autopilot()
print("drone autopilot installed (/drone/goal in, /drone/autopilot out)")
