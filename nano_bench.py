# nano_bench.py -- run a jetson-inference detector on saved det_debug frames (*.npz) and dump
# every box so nano_score.py (on Brev) can score them with the production depth check.
# Runs on the Jetson Nano inside dustynv/jetson-inference:r32.7.1 (Python 3.6):
#   python3 nano_bench.py <frames_dir> <out.json> [network] [mode ...]
# modes: full   = whole 640x400 frame (network resizes it to its input, 300x300 for SSD)
#        tile2  = 2x2 overlapping tiles (~1.8x zoom) + full frame, merged with NMS
#        tile3  = 3x2 overlapping tiles (~2.6x zoom) + full frame, merged with NMS
import sys, os, glob, json, time
import numpy as np
import jetson.inference
import jetson.utils

FRAMES, OUT = sys.argv[1], sys.argv[2]
NET = sys.argv[3] if len(sys.argv) > 3 else "ssd-mobilenet-v2"
MODES = sys.argv[4:] or ["full", "tile2", "tile3"]
MIN_SCORE = 0.05
W, H = 640, 400


def tiles(nx, ny, overlap=0.25):
    tw = int(W / (nx - (nx - 1) * overlap)); th = int(H / (ny - (ny - 1) * overlap))
    xs = [round(i * (W - tw) / max(1, nx - 1)) for i in range(nx)]
    ys = [round(j * (H - th) / max(1, ny - 1)) for j in range(ny)]
    return [(x, y, tw, th) for y in ys for x in xs]


TILES = {"full": [(0, 0, W, H)],
         "tile2": [(0, 0, W, H)] + tiles(2, 2),
         "tile3": [(0, 0, W, H)] + tiles(3, 2)}


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max(1e-6, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def nms(boxes, thr=0.5):
    boxes = sorted(boxes, key=lambda b: -b[5]); keep = []
    for b in boxes:
        if all(b[4] != k[4] or iou(b, k) < thr for k in keep):
            keep.append(b)
    return keep


net = jetson.inference.detectNet(NET, threshold=MIN_SCORE)
names = [net.GetClassDesc(i) for i in range(net.GetNumClasses())]
files = sorted(glob.glob(os.path.join(FRAMES, "*.npz")), key=lambda f: int("".join(c for c in os.path.basename(f) if c.isdigit()) or 0))
result = {"network": NET, "classes": names, "modes": {}}
for mode in MODES:
    per_frame = {}; times = []
    for i, f in enumerate(files):
        img = np.load(f)["img"]
        t0 = time.time(); boxes = []
        for (x, y, tw, th) in TILES[mode]:
            crop = np.ascontiguousarray(img[y:y + th, x:x + tw])
            cu = jetson.utils.cudaFromNumpy(crop)
            for d in net.Detect(cu, overlay="none"):
                boxes.append([d.Left + x, d.Top + y, d.Right + x, d.Bottom + y, int(d.ClassID), float(d.Confidence)])
        if len(TILES[mode]) > 1:
            boxes = nms(boxes)
        jetson.utils.cudaDeviceSynchronize()
        if i > 0:  # first frame warms up
            times.append(time.time() - t0)
        per_frame[os.path.basename(f)] = boxes
    ms = 1000 * np.array(times)
    result["modes"][mode] = {"frames": per_frame, "ms_mean": float(ms.mean()), "ms_p95": float(np.percentile(ms, 95))}
    print("%-6s %d frames  %.1f ms/frame mean  %.1f p95  (%.1f fps)" % (mode, len(files), ms.mean(),
          np.percentile(ms, 95), 1000 / ms.mean()), flush=True)
json.dump(result, open(OUT, "w"))
print("wrote", OUT)
