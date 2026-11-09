# drone_autopilot.py -- simple autopilot for /World/iris on top of drone_keyboard_flight.py (needs drone_ctl).
#   exec(open("/isaac-sim/drone_autopilot.py").read())        stop with drone_autopilot["close"]()
# In:  /drone/goal       std_msgs/String, JSON: {"cmd": "takeoff" | "land" | "hold" | "goto" | "path" | "sweep" | "manual",
#                        "x": .., "y": .., "z": .., "points": [[x, y], ...]}   (sent by the dashboard)
# Out: /drone/autopilot  std_msgs/String, JSON status: mode, target, waypoints left, message (about 5 times a second)
# It flies by calling drone_ctl["command"](vx, vy, vz, yaw_rate) every frame. Pressing any flight key hands control
# back to the keyboard at once (mode "manual"). Positions are held with a proportional controller, which also stops
# the slow drift of a hover with no command.
import json, math
import rclpy, omni.kit.app, omni.timeline
from std_msgs.msg import String as _String

if "drone_autopilot" in globals():
    drone_autopilot["close"]()

AP_CRUISE_Z = 2.7       # m: take-off / travel height (people show up from ~2.5 m; the ceiling slab is at ~3.4 m)
AP_MAX_Z = 3.0
AP_SPEED = 0.8          # m/s: horizontal travel speed (sim time)
AP_KP = 0.9             # 1/s: horizontal speed per m of position error
AP_VZ = 0.7             # m/s: climb / descent speed
AP_REACHED = 0.2        # m: a waypoint counts as reached this close
AP_WALL_MARGIN = 1.1    # m: targets are kept this far inside the room's outer bounds (clears the 0.8 m corner
                        # pillars plus the drone's own size)
AP_SWEEP_LANE = 2.4     # m: spacing of the sweep's lanes (one 2.7 m image is ~3.4 m across its short side)


def _make_autopilot():
    plan = json.load(open("/isaac-sim/dashboard_floorplan.json"))
    bx0, by0, bx1, by1 = plan["bounds"]
    lim = (bx0 + AP_WALL_MARGIN, by0 + AP_WALL_MARGIN, bx1 - AP_WALL_MARGIN, by1 - AP_WALL_MARGIN)

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("drone_autopilot")
    pub = node.create_publisher(_String, "/drone/autopilot", 10)
    tl = omni.timeline.get_timeline_interface()
    st = {"mode": "manual", "z": None, "points": [], "hold": None, "msg": "keyboard", "n": 0, "err": None,
          "goal_z": AP_CRUISE_Z}

    def clamp_xy(x, y):
        return (min(max(float(x), lim[0]), lim[2]), min(max(float(y), lim[1]), lim[3]))

    def sweep_points():
        """Back-and-forth lanes along x, covering the room from the low-y side to the high-y side."""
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
            pos = (drone_ctl["st"]["last"] or {}).get("pos")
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
            if tl.is_stopped() and st["mode"] != "manual":        # Stop resets the drone: never take off on the next Play
                st.update(mode="manual", points=[], hold=None, msg="simulation stopped")
            if tl.is_playing() and st["mode"] != "manual" and "pos" in last:
                x, y, z = last["pos"]; yaw = math.radians(last["yaw"])
                vwx = vwy = 0.0; vz = 0.0; target = None
                if st["mode"] == "land":
                    vz = -AP_VZ; target = st["hold"] if z > 0.4 else None
                    if s.get("hold_z") is not None and s["hold_z"] < 0.1 and z < 0.25:
                        st.update(mode="manual", hold=None, msg="landed")
                else:
                    vz = max(-AP_VZ, min(AP_VZ, 1.2 * (st["goal_z"] - z)))
                    if st["mode"] == "path":
                        if not st["points"]:
                            st.update(mode="hold", hold=(x, y), msg="arrived, holding position")
                        else:
                            tx, ty = st["points"][0]
                            if math.hypot(tx - x, ty - y) < AP_REACHED:
                                st["points"].pop(0); st["hold"] = (tx, ty)
                                if not st["points"]:
                                    st.update(mode="hold", msg="arrived, holding position")
                    target = st["points"][0] if st["mode"] == "path" and st["points"] else st["hold"]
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
                    "limits": [round(v, 3) for v in lim]})))
        except Exception as ex:
            st["err"] = repr(ex)

    sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update, name="drone_autopilot")

    def close():
        nonlocal sub
        sub = None
        try: node.destroy_node()
        except Exception: pass

    return {"st": st, "close": close, "node": node, "limits": lim, "sweep_points": sweep_points}


drone_autopilot = _make_autopilot()
print("drone autopilot installed (/drone/goal in, /drone/autopilot out)")
