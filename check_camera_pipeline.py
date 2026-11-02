
# check_camera_pipeline.py -- run on a FRESH Isaac Sim start (scene loaded, nothing else run) to see if camera data flows.
#   exec(open("/isaac-sim/check_camera_pipeline.py").read())
# It attaches rgb + depth annotators to the active viewport's render product, plays ~3 s, reports whether data arrived, then cleans up.
import asyncio, numpy as np, omni.kit.app, omni.timeline, omni.replicator.core as rep
from omni.kit.viewport.utility import get_active_viewport
async def _check():
    app = omni.kit.app.get_app(); tl = omni.timeline.get_timeline_interface(); tl.stop(); await app.next_update_async()
    vp = get_active_viewport(); rp = vp.render_product_path
    print("orchestrator before:", rep.orchestrator.get_status(), "| viewport camera:", vp.camera_path)
    a = rep.AnnotatorRegistry.get_annotator("rgb"); d = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    a.attach([rp]); d.attach([rp]); got = {}
    try:
        tl.play()
        for k in range(180):
            await app.next_update_async()
            if k in (30, 90, 179):
                r, z = a.get_data(), d.get_data(); got[k] = (getattr(r, "shape", None), getattr(z, "shape", None))
    finally:
        a.detach(); d.detach(); tl.stop(); await app.next_update_async()
        t = asyncio.ensure_future(rep.orchestrator.stop_async())
        for _ in range(60):
            await app.next_update_async()
            if t.done(): break
    ok = any(s[0] and len(s[0]) == 3 for s in got.values())
    print("annotator data by frame:", got); print("RESULT:", "camera data flows" if ok else "NO camera data (empty arrays)")
asyncio.ensure_future(_check())
