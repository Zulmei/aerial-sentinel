# nano_bench_yolo.py -- run YOLOv8 TensorRT engines on saved det_debug frames (*.npz) and dump person boxes in
# nano_bench.py's JSON format, to score with nano_score.py on Brev (production depth check, same as det_debug.py).
# Runs on the Jetson Nano inside dustynv/jetson-inference:r32.7.1, next to nano_yolo.py:
#   python3 nano_bench_yolo.py <frames_dir> <out.json> <model.engine> [...more engines]
# Timing covers the whole frame: letterbox + copy in + inference + copy out + decode + NMS.
# Results 2026-11-18 (45 frames, Nano MAXN, FP16): yolov8n 416x640 40% 46 ms, yolov8s 416x640 50% 84 ms,
# yolov8n 832x1280 62% 212 ms, yolov8s 832x1280 59% 345 ms (found at cut-off 0.1, 0 false); Faster R-CNN x3 on the
# L40S 64% at 0.2. See ROADMAP.md "Jetson Nano".
import sys, os, re, glob, json, time
import numpy as np
from nano_yolo import YoloPerson

FRAMES, OUT, ENGINES = sys.argv[1], sys.argv[2], sys.argv[3:]

files = sorted(glob.glob(os.path.join(FRAMES, "*.npz")), key=lambda f: int(re.sub(r"\D", "", os.path.basename(f)) or 0))
imgs = [(os.path.basename(f), np.load(f)["img"]) for f in files]
result = {"network": "yolov8", "classes": ["person"], "modes": {}}
for ep in ENGINES:
    det = YoloPerson(ep)
    name = os.path.basename(ep).split(".")[0]
    per_frame = {}; times = []
    for i, (fn, img) in enumerate(imgs):
        t0 = time.time()
        boxes = det(img)
        if i > 0:  # first frame warms up
            times.append(time.time() - t0)
        per_frame[fn] = [b[:4] + [0, b[4]] for b in boxes]   # nano_score.py format: x0 y0 x1 y1 class score
    ms = 1000 * np.array(times)
    result["modes"][name] = {"frames": per_frame, "ms_mean": float(ms.mean()), "ms_p95": float(np.percentile(ms, 95))}
    print("%-18s input %dx%d  %d frames  %.1f ms/frame mean  %.1f p95  (%.1f fps)" % (
        name, det.ih, det.iw, len(imgs), ms.mean(), np.percentile(ms, 95), 1000 / ms.mean()), flush=True)
    del det
json.dump(result, open(OUT, "w"))
print("wrote", OUT)
