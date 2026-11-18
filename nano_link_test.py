# nano_link_test.py -- end-to-end test of the Brev <-> Jetson Nano detector link on saved det_debug frames, without the
# sim: serves the frames through people_detector_node.NanoLink + encode_frame (the live code path), collects the Nano's
# boxes and writes them in nano_bench.py format for nano_score.py; prints sizes and round-trip times per image format.
# Inside the Isaac container (nano_detector.py running on the Nano, nano_tunnel.sh on the Mac):
#   bash /isaac-sim/nano_link_test.sh <frames_dir> <out.json> [format ...]     formats: jpg90 jpg95 jpg100 png
import sys, os, glob, json, time
import numpy as np
sys.path.insert(0, "/isaac-sim")
import people_detector_node as P

FRAMES, OUT = sys.argv[1], sys.argv[2]
FORMATS = sys.argv[3:] or [P.NANO_IMAGE]
link = P.NanoLink(P.NANO_PORT, print)
t_end = time.time() + 60
while not link.connected and time.time() < t_end:
    time.sleep(0.2)
if not link.connected:
    sys.exit("the Nano did not connect within 60 s (tunnels up? nano_detector running?)")
imgs = [(os.path.basename(f), np.load(f)["img"]) for f in sorted(glob.glob(os.path.join(FRAMES, "*.npz")))]
result = {"network": "link " + (link.model or "?"), "classes": ["person"], "modes": {}}
req = 0
for fmt in FORMATS:
    per_frame = {}; rtt = []; nano = []; size = []
    for fn, img in imgs:
        data = P.encode_frame(img, fmt); size.append(len(data))
        req += 1; t0 = time.time()
        assert link.send(req, 0.0, data), "send failed"
        r = link.replies.get(timeout=P.NANO_TIMEOUT_S * 3)
        assert r["id"] == req
        rtt.append(1000 * (time.time() - t0)); nano.append(r["ms"])
        per_frame[fn] = [b[:4] + [0, b[4]] for b in r["boxes"]]
    print("%-6s frames %d, %3.0f KB, Nano %.0f ms, round trip %.0f ms mean / %.0f p95 / %.0f max" % (
        fmt, len(rtt), np.mean(size) / 1024, np.mean(nano[1:]), np.mean(rtt[1:]), np.percentile(rtt[1:], 95),
        np.max(rtt[1:])), flush=True)
    result["modes"][fmt] = {"frames": per_frame, "ms_mean": float(np.mean(rtt[1:]))}
json.dump(result, open(OUT, "w"))
print("wrote", OUT)
