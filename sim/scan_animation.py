"""
Animate /World/iris through a 360 deg scan: takeoff (0-2s) -> yaw 360 deg
while hovering (2-10s) -> landing (10-12s). Total duration 12s at 30 fps.

/World/iris is a PhysX articulation root; /World/iris/body and
/World/iris/body/rsd455/RSD455 are PhysX rigid bodies. Scripted keyframe
animation would otherwise fight the physics solver, so physics is disabled
for this interactive session ONLY, in the session layer:
  - physxArticulation:articulationEnabled = False on /World/iris
  - physics:kinematicEnabled = True on the two rigid bodies

The session layer is not part of the saved stage, so a later save of the
root layer keeps physics intact for PX4 work. The actual animation
keyframes (translate + rotateZ on /World/iris) are authored in the root
layer, since those should persist.

Intended to be run inside the Isaac Sim Python environment (e.g. via the
isaac-sim MCP server's run_python tool), not as a standalone script.
Does NOT press play - only sets up the timeline range (0-12s @ 30fps).
"""
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

stage = omni.usd.get_context().get_stage()
session_layer = stage.GetSessionLayer()
root_layer = stage.GetRootLayer()

IRIS_PATH = "/World/iris"
BODY_PATH = "/World/iris/body"
RSD455_PATH = "/World/iris/body/rsd455/RSD455"

iris_prim = stage.GetPrimAtPath(IRIS_PATH)
body_prim = stage.GetPrimAtPath(BODY_PATH)
rsd_prim = stage.GetPrimAtPath(RSD455_PATH)
assert iris_prim.IsValid() and body_prim.IsValid() and rsd_prim.IsValid()

# ---------------------------------------------------------------------------
# 1. Session-layer-only: make the rig animation-safe without touching the
#    physics setup that will be saved for later PX4 work.
# ---------------------------------------------------------------------------
with Usd.EditContext(stage, session_layer):
    artic_api = PhysxSchema.PhysxArticulationAPI(iris_prim)
    artic_attr = artic_api.GetArticulationEnabledAttr() or artic_api.CreateArticulationEnabledAttr()
    artic_attr.Set(False)

    for p in (body_prim, rsd_prim):
        rb_api = UsdPhysics.RigidBodyAPI(p)
        kin_attr = rb_api.GetKinematicEnabledAttr() or rb_api.CreateKinematicEnabledAttr()
        kin_attr.Set(True)

# ---------------------------------------------------------------------------
# 2. Root layer: time-sampled translate + rotateZ keyframes on /World/iris
# ---------------------------------------------------------------------------
FPS = 30.0
DURATION_S = 12.0
HOVER_HEIGHT = 1.5


def s_to_tc(seconds):
    return seconds * FPS  # timeCodesPerSecond == fps, so timecode == frame number


with Usd.EditContext(stage, root_layer):
    xformable = UsdGeom.Xformable(iris_prim)
    xformable.ClearXformOpOrder()
    translate_op = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    rotateZ_op = xformable.AddRotateZOp(UsdGeom.XformOp.PrecisionFloat)

    # Takeoff 0 -> 2s: (0,0,0) -> (0,0,1.5), no yaw
    translate_op.Set(Gf.Vec3d(0, 0, 0.0), Usd.TimeCode(s_to_tc(0)))
    translate_op.Set(Gf.Vec3d(0, 0, HOVER_HEIGHT), Usd.TimeCode(s_to_tc(2)))
    # Hover 2 -> 10s: hold altitude, yaw 0 -> 360
    translate_op.Set(Gf.Vec3d(0, 0, HOVER_HEIGHT), Usd.TimeCode(s_to_tc(10)))
    # Landing 10 -> 12s: (0,0,1.5) -> (0,0,0), no further yaw
    translate_op.Set(Gf.Vec3d(0, 0, 0.0), Usd.TimeCode(s_to_tc(12)))

    rotateZ_op.Set(0.0, Usd.TimeCode(s_to_tc(0)))
    rotateZ_op.Set(0.0, Usd.TimeCode(s_to_tc(2)))
    rotateZ_op.Set(360.0, Usd.TimeCode(s_to_tc(10)))
    rotateZ_op.Set(360.0, Usd.TimeCode(s_to_tc(12)))

    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(s_to_tc(DURATION_S))
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)

# ---------------------------------------------------------------------------
# 3. Timeline range only - do NOT press play.
#    time_codes_per_second must be set before start/end time, otherwise the
#    timeline rescales the previously-set bounds against the new rate.
# ---------------------------------------------------------------------------
timeline = omni.timeline.get_timeline_interface()
timeline.set_time_codes_per_second(FPS)
timeline.set_start_time(0.0)
timeline.set_end_time(DURATION_S)
timeline.set_current_time(0.0)

# ---------------------------------------------------------------------------
# 4. Verify by reading back the xform at t = 1s, 6s, 11s
# ---------------------------------------------------------------------------
for t_s in (1.0, 6.0, 11.0):
    tc = Usd.TimeCode(t_s * FPS)
    translate_val = translate_op.Get(tc)
    rotz_val = rotateZ_op.Get(tc)
    world_pos = UsdGeom.Xformable(iris_prim).ComputeLocalToWorldTransform(tc).ExtractTranslation()
    print(f"t={t_s:>4.1f}s (tc={tc.GetValue():>5.1f}): "
          f"translate={tuple(translate_val)}, rotateZ={rotz_val:.2f} deg, "
          f"world_pos={tuple(round(v, 4) for v in world_pos)}")
