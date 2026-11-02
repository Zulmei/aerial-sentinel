
# drone_keyboard_flight.py -- keyboard flight for /World/iris in Isaac Sim 6.0.
# Load with:  exec(open("/isaac-sim/drone_keyboard_flight.py").read())      (install while the sim is stopped)
# Keys: arrows = forward/back/strafe, I/K = up/down, J/L = yaw.  Click the viewport first.
# Other code (e.g. a ROS 2 cmd_vel callback) can fly it with:  drone_ctl["command"](vx, vy, vz, yaw_rate)
#   vx fwd, vy left, vz up (m/s, in the drone's heading frame), yaw_rate rad/s (+ = left). Expires after 0.5 s.
import asyncio, math, time
import numpy as np
import carb.input, omni.appwindow, omni.kit.app, omni.timeline, omni.usd
import omni.physics.tensors as pt
from pxr import UsdUtils, UsdGeom

BODY = "/World/iris/body"
MASS, GRAV = 1.5, 9.81                                   # body mass (kg), gravity
INERTIA = np.array([0.029125, 0.029125, 0.055225])       # body inertia diagonal
F_MAX, YAW_K = 8.0, 0.016                          # max thrust per rotor (N), yaw reaction torque per N
V_MAX, TILT_MAX, KV = 2.0, 0.30, 0.25              # top speed (m/s), tilt limit (rad), rad of tilt per m/s error
CMD_TIMEOUT = 0.5
FALLBACK_OFFS = [(0.138, -0.207), (-0.125, 0.219), (0.138, 0.203), (-0.124, -0.222)]   # rotor x,y in body frame

def install():
    try: drone_ctl["stop"]()
    except Exception: pass
    stage = omni.usd.get_context().get_stage()
    sid = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    tl = omni.timeline.get_timeline_interface()
    inp = carb.input.acquire_input_interface()
    kb = omni.appwindow.get_default_app_window().get_keyboard()
    K = carb.input.KeyboardInput
    keymap = {K.UP: "fwd", K.DOWN: "back", K.LEFT: "left", K.RIGHT: "right", K.I: "up", K.K: "down", K.J: "yawl", K.L: "yawr"}

    offs = np.array(FALLBACK_OFFS, dtype=float)
    try:
        if not tl.is_playing():                    # live positions are only trustworthy before the sim moves things
            cache = UsdGeom.XformCache(); bp = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(BODY)).ExtractTranslation()
            offs = np.array([[*(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(f"/World/iris/rotor{i}")).ExtractTranslation() - bp)][:2] for i in range(4)])
    except Exception: pass
    x, y = offs[:, 0], offs[:, 1]
    spin = np.array([-1.0, -1.0, 1.0, 1.0])        # rotors 0,1 are CCW props, 2,3 CW; a CCW prop turns the airframe CW
    A = np.array([np.ones(4), y, -x, YAW_K * spin])  # [thrust, tau_x, tau_y, tau_z] = A @ f
    Ainv = np.linalg.inv(A)

    st = dict(view=None, sv=None, frames=0, pressed=set(), ext=(0, 0, 0, 0), ext_t=0.0, hold_z=None, iz=0.0, err=None, last={}, running=True)

    def step(dt):
        v = st["view"]
        if v is None: return
        tr = v.get_transforms()[0]; vel = v.get_velocities()[0]
        p = tr[:3]; qx, qy, qz, qw = tr[3:7]
        R = np.array([[1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw), 2*(qx*qz+qy*qw)],
                      [2*(qx*qy+qz*qw), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
                      [2*(qx*qz-qy*qw), 2*(qy*qz+qx*qw), 1-2*(qx*qx+qy*qy)]])
        if st["hold_z"] is None: st["hold_z"] = float(p[2]); st["iz"] = 0.0
        pr = st["pressed"]
        ax = lambda a, b: (1.0 if a in pr else 0.0) - (1.0 if b in pr else 0.0)
        ex = st["ext"] if time.time() - st["ext_t"] < CMD_TIMEOUT else (0, 0, 0, 0)
        vx_t = max(-V_MAX, min(V_MAX, V_MAX * ax("fwd", "back") + ex[0]))
        vy_t = max(-V_MAX, min(V_MAX, V_MAX * ax("left", "right") + ex[1]))
        st["hold_z"] = max(0.0, st["hold_z"] + dt * (1.0 * ax("up", "down") + ex[2]))
        yaw_t = 1.5 * ax("yawl", "yawr") + ex[3]
        yaw = math.atan2(R[1, 0], R[0, 0]); c, s = math.cos(yaw), math.sin(yaw)
        vxb, vyb = c * vel[0] + s * vel[1], -s * vel[0] + c * vel[1]          # velocity in the drone's heading frame
        pitch_cmd = max(-TILT_MAX, min(TILT_MAX, KV * (vx_t - vxb)))
        roll_cmd = max(-TILT_MAX, min(TILT_MAX, -KV * (vy_t - vyb)))
        roll = math.atan2(R[2, 1], R[2, 2]); pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        wb = R.T @ vel[3:6]
        tau = np.array([INERTIA[0] * (30 * (roll_cmd - roll) - 8 * wb[0]),
                        INERTIA[1] * (30 * (pitch_cmd - pitch) - 8 * wb[1]),
                        INERTIA[2] * 4 * (yaw_t - wb[2])])
        ez = st["hold_z"] - p[2]
        if abs(ez) < 0.5: st["iz"] = max(-3.0, min(3.0, st["iz"] + 2.0 * ez * dt))   # trims out the extra rotor mass
        az = max(-5.0, min(5.0, 6.0 * ez - 4.0 * vel[2] + st["iz"]))
        T = MASS * (GRAV + az) / max(R[2, 2], 0.7)
        f = np.clip(Ainv @ np.array([T, *tau]), 0.0, F_MAX)
        Fw = R @ np.array([0.0, 0.0, f.sum()]); Tw = R @ (A[1:] @ f)
        if st["hold_z"] < 0.15 and p[2] < 0.25:                 # landed / idle on the ground: no thrust, so it just sits there
            st["iz"] = 0.0; Fw = Fw * 0.0; Tw = Tw * 0.0
        v.apply_forces_and_torques_at_position(Fw.reshape(1, 3).astype(np.float32), Tw.reshape(1, 3).astype(np.float32),
                                               np.asarray(p, dtype=np.float32).reshape(1, 3), np.array([0], dtype=np.uint32), True)
        st["last"] = dict(hold=st["hold_z"], roll=math.degrees(roll), pitch=math.degrees(pitch), yaw=math.degrees(yaw),
                          v=[round(float(vxb), 2), round(float(vyb), 2)], pos=[round(float(q), 2) for q in p])

    async def control_loop():
        app = omni.kit.app.get_app()
        while st["running"]:
            await app.next_update_async()
            if tl.is_playing():
                st["frames"] += 1
                if st["view"] is None and st["frames"] >= 15:
                    try:                                                          # keep a reference to sv or the view dies
                        st["sv"] = pt.create_simulation_view("numpy", stage_id=UsdUtils.StageCache.Get().GetId(omni.usd.get_context().get_stage()).ToLongInt())
                        st["view"] = st["sv"].create_rigid_body_view(BODY)
                    except Exception as ex: st["err"] = repr(ex)
                try: step(1.0 / 60.0)
                except Exception as ex: st["err"] = repr(ex)
            else:
                st.update(view=None, sv=None, frames=0, hold_z=None)

    def on_key(e):
        name = keymap.get(e.input)
        if name:
            if e.type in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_REPEAT): st["pressed"].add(name)
            elif e.type == carb.input.KeyboardEventType.KEY_RELEASE: st["pressed"].discard(name)
        return True

    key_sub = inp.subscribe_to_keyboard_events(kb, on_key)
    task = asyncio.ensure_future(control_loop())

    def stop():
        st["running"] = False; st["view"] = None
        try: inp.unsubscribe_to_keyboard_events(kb, key_sub)
        except Exception: pass

    def command(vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0):
        st["ext"] = (vx, vy, vz, yaw_rate); st["ext_t"] = time.time()

    return dict(st=st, stop=stop, command=command, task=task)

drone_ctl = install()
print("drone keyboard flight installed")
