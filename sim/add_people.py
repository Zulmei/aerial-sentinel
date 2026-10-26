"""
Place 5 people around /World/simple_room's origin at given clock positions,
facing the origin, scaled to fit inside the room, plus a small GroundStation
box. Writes ground-truth placement data to /tmp/ground_truth.json.

Clock convention: 12 o'clock = +X, clockwise when viewed from above
(so 3 o'clock = -Y, 6 o'clock = -X, 9 o'clock = +Y).

Intended to be run inside the Isaac Sim Python environment (e.g. via the
isaac-sim MCP server's run_python tool), not as a standalone script.
"""
import json
import math

import omni.client
import omni.usd
from pxr import Gf, Usd, UsdGeom

stage = omni.usd.get_context().get_stage()

# ---------------------------------------------------------------------------
# 1. Room bounds
# ---------------------------------------------------------------------------
ROOM_PATH = "/World/simple_room"
room_prim = stage.GetPrimAtPath(ROOM_PATH)
assert room_prim.IsValid(), f"{ROOM_PATH} not found on stage"

bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), UsdGeom.Imageable.GetOrderedPurposeTokens())

# The room's combined bbox has a reliable X/Y footprint, but its Z range is
# inflated by mislabeled full-height "Floor2..Floor5" panels in this asset
# (they span the whole room height despite the name). So floor height is
# taken from the physics GroundPlane collision mesh instead.
room_range = bbox_cache.ComputeWorldBound(room_prim).ComputeAlignedRange()
room_min, room_max = room_range.GetMin(), room_range.GetMax()

ground_plane = stage.GetPrimAtPath(f"{ROOM_PATH}/GroundPlane/CollisionPlane")
floor_z = bbox_cache.ComputeWorldBound(ground_plane).ComputeAlignedRange().GetMin()[2]

# ---------------------------------------------------------------------------
# 2. Clock-position geometry
# ---------------------------------------------------------------------------
CLOCK_DISTANCES = {12: 3.5, 2: 4.0, 5: 3.0, 7: 6.0, 10: 5.0}
ORDER = [12, 2, 5, 7, 10]  # Person_1..Person_5, in the order given by the user


def clock_to_xy(hour, distance):
    angle_deg = -((hour % 12) * 30.0)
    angle_rad = math.radians(angle_deg)
    return distance * math.cos(angle_rad), distance * math.sin(angle_rad)


WALL_MARGIN = 0.5  # keep people this far from any wall

avail = {
    "+x": room_max[0] - WALL_MARGIN,
    "-x": -room_min[0] - WALL_MARGIN,
    "+y": room_max[1] - WALL_MARGIN,
    "-y": -room_min[1] - WALL_MARGIN,
}
assert min(avail.values()) > 0, f"room too small for margin: {avail}"

# Find the single limiting scale factor across all 5 points/directions;
# never scale up, only down.
scale = 1.0
for h, d in CLOCK_DISTANCES.items():
    x, y = clock_to_xy(h, d)
    if x > 0:
        scale = min(scale, avail["+x"] / x)
    elif x < 0:
        scale = min(scale, avail["-x"] / -x)
    if y > 0:
        scale = min(scale, avail["+y"] / y)
    elif y < 0:
        scale = min(scale, avail["-y"] / -y)

# ---------------------------------------------------------------------------
# 3. Find a character USD under <assets_root>/Isaac/People/Characters
#    (fallback to <assets_root>/People/Characters, then capsules)
# ---------------------------------------------------------------------------
def find_character_usd(assets_root):
    candidates = [f"{assets_root}/Isaac/People/Characters", f"{assets_root}/People/Characters"]
    for base in candidates:
        result, entries = omni.client.list(base)
        if result != omni.client.Result.OK:
            continue
        subdirs = [e.relative_path for e in entries if not e.relative_path.startswith(".") and "." not in e.relative_path]
        for sub in subdirs:
            sub_path = f"{base}/{sub}"
            r2, entries2 = omni.client.list(sub_path)
            if r2 != omni.client.Result.OK:
                continue
            usd_files = [e.relative_path for e in entries2 if e.relative_path.lower().endswith((".usd", ".usda", ".usdc"))]
            if usd_files:
                return f"{sub_path}/{usd_files[0]}"
    return None


character_usd = None
try:
    import isaacsim.storage.native as storage_native
    assets_root = storage_native.get_assets_root_path()
    if assets_root:
        character_usd = find_character_usd(assets_root)
except Exception as e:
    print("asset search error:", e)

use_capsules = character_usd is None

# ---------------------------------------------------------------------------
# Helper: author a single, unambiguous transform op. This avoids type
# conflicts (float vs double) between our own ops and whatever xformOps a
# referenced character asset may already carry on its root prim.
# ---------------------------------------------------------------------------
def set_world_transform(prim, x, y, z, yaw_deg=0.0, scale_xyz=None):
    xformable = UsdGeom.Xformable(prim)
    xformable.ClearXformOpOrder()
    mat = Gf.Matrix4d(1.0)
    if scale_xyz is not None:
        mat.SetScale(Gf.Vec3d(*scale_xyz))
    if yaw_deg:
        rot = Gf.Matrix4d(1.0)
        rot.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg))
        mat = mat * rot
    mat.SetTranslateOnly(Gf.Vec3d(x, y, z))
    xformable.AddTransformOp().Set(mat)


# ---------------------------------------------------------------------------
# 4. Place Person_1..5
# ---------------------------------------------------------------------------
PERSON_HEIGHT = 1.75
CAPSULE_RADIUS = 0.2

people_results = []
for idx, h in enumerate(ORDER, start=1):
    d_final = CLOCK_DISTANCES[h] * scale
    x, y = clock_to_xy(h, d_final)
    dir_x, dir_y = -x, -y  # face the origin
    yaw_deg = math.degrees(math.atan2(dir_y, dir_x))

    prim_path = f"/World/Person_{idx}"
    if use_capsules:
        capsule = UsdGeom.Capsule.Define(stage, prim_path)
        capsule.CreateHeightAttr(PERSON_HEIGHT - 2 * CAPSULE_RADIUS)
        capsule.CreateRadiusAttr(CAPSULE_RADIUS)
        capsule.CreateAxisAttr("Z")
        prim = capsule.GetPrim()
        z = floor_z + PERSON_HEIGHT / 2.0  # capsule is center-pivoted
    else:
        prim = stage.DefinePrim(prim_path, "Xform")
        prim.GetReferences().AddReference(character_usd)
        z = floor_z  # provisional; corrected below once the asset's actual
                     # root-to-feet offset is known

    set_world_transform(prim, x, y, z, yaw_deg=yaw_deg)

    people_results.append({
        "name": f"Person_{idx}", "prim_path": prim_path, "clock": h,
        "distance": d_final, "x": x, "y": y, "z": z, "yaw_deg": yaw_deg,
    })

# Character assets are often rooted at a joint above the feet (e.g. pelvis),
# not at the feet themselves. Measure the offset from one placed character
# and reapply it to all 5 so everyone's feet rest exactly on the floor.
if not use_capsules:
    probe_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), UsdGeom.Imageable.GetOrderedPurposeTokens())
    probe_prim = stage.GetPrimAtPath(people_results[0]["prim_path"])
    probe_min_z = probe_cache.ComputeWorldBound(probe_prim).ComputeAlignedRange().GetMin()[2]
    foot_offset = people_results[0]["z"] - probe_min_z
    for entry in people_results:
        corrected_z = floor_z + foot_offset
        prim = stage.GetPrimAtPath(entry["prim_path"])
        set_world_transform(prim, entry["x"], entry["y"], corrected_z, yaw_deg=entry["yaw_deg"])
        entry["z"] = corrected_z
else:
    foot_offset = 0.0

# ---------------------------------------------------------------------------
# 5. GroundStation: small flat box at (-0.6, 0, 0)
# ---------------------------------------------------------------------------
GS_PATH = "/World/GroundStation"
GS_SIZE = (0.3, 0.3, 0.05)  # width, depth, height (m)
gs_x, gs_y = -0.6, 0.0
gs_z = floor_z + GS_SIZE[2] / 2.0

cube = UsdGeom.Cube.Define(stage, GS_PATH)
cube.CreateSizeAttr(1.0)
set_world_transform(cube.GetPrim(), gs_x, gs_y, gs_z, scale_xyz=GS_SIZE)

# ---------------------------------------------------------------------------
# 6. Ground-truth JSON
# ---------------------------------------------------------------------------
ground_truth = {
    "room_bounds": {
        "min": [float(room_min[0]), float(room_min[1]), float(room_min[2])],
        "max": [float(room_max[0]), float(room_max[1]), float(room_max[2])],
        "note": ("min/max X,Y are the real room footprint; min/max Z are "
                  "inflated by mislabeled full-height Floor2-5 panels and "
                  "not used for floor height"),
    },
    "floor_z": float(floor_z),
    "wall_margin_m": WALL_MARGIN,
    "distance_scale_factor": scale,
    "character_asset": character_usd,
    "used_capsule_fallback": use_capsules,
    "foot_offset_m": foot_offset,
    "people": people_results,
    "ground_station": {
        "name": "GroundStation", "prim_path": GS_PATH,
        "x": gs_x, "y": gs_y, "z": gs_z, "size_m": list(GS_SIZE),
    },
}

with open("/tmp/ground_truth.json", "w") as f:
    json.dump(ground_truth, f, indent=2)

print(json.dumps(ground_truth, indent=2))
