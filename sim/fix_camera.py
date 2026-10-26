"""
Final camera-mount fix for /World/iris/body/rsd455 and its RSD455 cameras.

Chain: body -> rsd455 (mount) -> RSD455 (sensor housing) -> cameras.

- /World/iris/body/rsd455 (mount): translate (0.1, 0, -0.05), orientation is
  a 180 deg yaw about body +Z, THEN a +15 deg pitch about body +Y (applied
  in that order -- yaw first, then pitch). This combination is needed
  because Left/Right/Color's own baked local orientation makes them look
  toward body -X when the mount is identity (see history below), so a 180
  deg yaw is required to flip them to face +X; the pitch sign (+15, not
  -15) is chosen relative to the ALREADY-YAWED frame so the view tilts
  down, not up.
- /World/iris/body/rsd455/RSD455: identity (translate/orient/scale).
- Camera_OmniVision_OV9782_Color: local orientation copied verbatim from
  Camera_OmniVision_OV9782_Left; local translate set to the midpoint of
  Left and Right's translates; only [translate, orient] ops kept (no scale).

History: a pitch-only mount (no yaw) satisfied up.worldZ > 0.95 but gave
forward.heading ~ -0.96 (looking backward) because Left/Right/Color's own
quaternion inherently faces body -X under an identity parent. Adding the
180 deg yaw fixes that: forward.heading flips to +0.9659.

Intended to be run inside the Isaac Sim Python environment (e.g. via the
isaac-sim MCP server's run_python tool), not as a standalone script.
"""
import math

import omni.usd
from pxr import Gf, Usd, UsdGeom

stage = omni.usd.get_context().get_stage()
root_layer = stage.GetRootLayer()

rsd455_mount = stage.GetPrimAtPath("/World/iris/body/rsd455")
rsd455_inner = stage.GetPrimAtPath("/World/iris/body/rsd455/RSD455")
color_cam = stage.GetPrimAtPath("/World/iris/body/rsd455/RSD455/Camera_OmniVision_OV9782_Color")
left_prim = stage.GetPrimAtPath("/World/iris/body/rsd455/RSD455/Camera_OmniVision_OV9782_Left")
right_prim = stage.GetPrimAtPath("/World/iris/body/rsd455/RSD455/Camera_OmniVision_OV9782_Right")

# ---------------------------------------------------------------------------
# 1. Mount: translate (0.1, 0, -0.05), 180 deg yaw about +Z THEN +15 deg
#    pitch about +Y (order matters: yaw first, then pitch on top of it)
# ---------------------------------------------------------------------------
mat_yaw = Gf.Matrix4d(1.0)
mat_yaw.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 180.0))

mat_pitch = Gf.Matrix4d(1.0)
mat_pitch.SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), 15.0))

mount_quat = (mat_yaw * mat_pitch).ExtractRotation().GetQuat()  # apply yaw first, then pitch

with Usd.EditContext(stage, root_layer):
    for op in UsdGeom.Xformable(rsd455_mount).GetOrderedXformOps():
        name = op.GetOpName()
        if name == "xformOp:translate":
            op.Set(Gf.Vec3d(0.1, 0.0, -0.05))
        elif name == "xformOp:orient":
            op.Set(Gf.Quatf(float(mount_quat.GetReal()), *[float(c) for c in mount_quat.GetImaginary()]))
        elif name == "xformOp:scale":
            op.Set(Gf.Vec3f(1, 1, 1))

    # 2. RSD455 inner: identity
    for op in UsdGeom.Xformable(rsd455_inner).GetOrderedXformOps():
        name = op.GetOpName()
        if name == "xformOp:translate":
            op.Set(Gf.Vec3d(0, 0, 0))
        elif name == "xformOp:orient":
            op.Set(Gf.Quatd(1, 0, 0, 0))
        elif name == "xformOp:scale":
            op.Set(Gf.Vec3f(1, 1, 1))

    # 3. Color camera: Left's exact orientation, midpoint translate, no scale op
    left_t = left_prim.GetAttribute("xformOp:translate").Get(Usd.TimeCode.Default())
    left_q = left_prim.GetAttribute("xformOp:orient").Get(Usd.TimeCode.Default())
    right_t = right_prim.GetAttribute("xformOp:translate").Get(Usd.TimeCode.Default())
    mid_t = Gf.Vec3d(
        (left_t[0] + right_t[0]) / 2.0,
        (left_t[1] + right_t[1]) / 2.0,
        (left_t[2] + right_t[2]) / 2.0,
    )

    xformable = UsdGeom.Xformable(color_cam)
    xformable.ClearXformOpOrder()
    t_op = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    o_op = xformable.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    t_op.Set(mid_t)
    o_op.Set(Gf.Quatd(left_q.GetReal(), left_q.GetImaginary()))

# ---------------------------------------------------------------------------
# 4. Verify at t = 6s: up.worldZ > 0.95, forward.heading > 0.95,
#    forward.worldZ ~ -0.26 (15 deg down)
# ---------------------------------------------------------------------------
FPS = 30.0


def verify(t_s):
    tc = Usd.TimeCode(t_s * FPS)
    drone_mat = UsdGeom.Xformable(stage.GetPrimAtPath("/World/iris")).ComputeLocalToWorldTransform(tc)
    heading = drone_mat.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
    world_z = Gf.Vec3d(0, 0, 1)
    results = {}
    for name, prim in [("Color", color_cam), ("Left", left_prim), ("Right", right_prim)]:
        mat = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(tc)
        fwd = mat.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
        up = mat.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()
        results[name] = {
            "up_dot_worldZ": Gf.Dot(up, world_z),
            "forward_dot_heading": Gf.Dot(fwd, heading),
            "forward_dot_worldZ": Gf.Dot(fwd, world_z),
        }
    return results


if __name__ == "__main__":
    print("Verification at t=6s (mount: 180 deg yaw + 15 deg pitch):")
    for name, r in verify(6.0).items():
        print(
            f"  {name}: up.worldZ={r['up_dot_worldZ']:.4f}  "
            f"forward.heading={r['forward_dot_heading']:.4f}  "
            f"forward.worldZ={r['forward_dot_worldZ']:.4f}"
        )
