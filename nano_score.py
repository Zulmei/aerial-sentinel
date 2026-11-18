# nano_score.py -- score detector boxes on saved det_debug frames with the PRODUCTION depth check
# (people_detector_node.people_from_boxes), same hit/false rules as det_debug.py:
#   hit   = a found person lands within 0.4 m (floor x,y) of a true person whose mid-body point is
#           in view (20 px edge margin); false = found person with no true person within 0.4 m.
# Run inside the Isaac container with the detector env (needs torch only for --frcnn):
#   bash det_debug.sh-style env:  python nano_score.py <frames_dir> [boxes.json ...] [--frcnn]
# boxes.json = output of nano_bench.py (Nano). --frcnn also scores our Faster R-CNN baseline.
import sys, os, glob, json, math, time
import numpy as np
sys.path.insert(0, "/isaac-sim")
import people_detector_node as P

K = (317.04, 317.04, 320.0, 200.0); W, H = 640, 400
MID = 0.42
THRESH = (0.5, 0.4, 0.3, 0.2, 0.15, 0.1)
args = [a for a in sys.argv[1:] if not a.startswith("--")]
FRAMES, JSONS = args[0], args[1:]
fake = type("F", (), {})(); fake.K = K
fake.raised_mask = P.PeopleDetector.raised_mask


def project(R, p, xyz):
    l = R.T @ (np.asarray(xyz) - p)
    if l[2] <= 0.05:
        return None
    return K[0] * l[0] / l[2] + K[2], K[1] * l[1] / l[2] + K[3]


frames = {}
for f in glob.glob(os.path.join(FRAMES, "*.npz")):
    d = np.load(f); frames[os.path.basename(f)] = (d["depth"], d["R"], d["p"], d["gt"])


def score(name, boxes_per_frame, person_id, ms=None):
    """boxes_per_frame: {frame: [[x0,y0,x1,y1,cls,score], ...]}"""
    for th in THRESH:
        view = hits = false = 0
        for fn, (depth, R, p, gt) in frames.items():
            bx = [b for b in boxes_per_frame.get(fn, []) if b[4] == person_id and b[5] >= th]
            bb = np.array([b[:4] for b in bx], float).reshape(-1, 4).round().astype(int).clip(0, [W, H, W, H])
            sc = np.array([b[5] for b in bx], float)
            fd = [R @ P.PeopleDetector.blob_point(fake, depth, m) + p
                  for m, _, _ in P.PeopleDetector.people_from_boxes(fake, depth, bb, sc)]
            vis = [gi for gi, (gx, gy) in enumerate(gt) if (lambda m: m is not None and 20 <= m[0] < W - 20
                                                             and 20 <= m[1] < H - 20)(project(R, p, (gx, gy, MID)))]
            view += len(vis)
            hits += sum(1 for gi in vis if any(math.hypot(f[0] - gt[gi][0], f[1] - gt[gi][1]) <= 0.4 for f in fd))
            false += sum(1 for f in fd if not any(math.hypot(f[0] - gx, f[1] - gy) <= 0.4 for gx, gy in gt))
        print("%-28s cut-off %.2f: found %3d/%d = %3.0f%%  false %2d%s" % (
            name, th, hits, view, 100.0 * hits / max(1, view), false,
            ("   (%.0f ms/frame)" % ms) if ms and th == THRESH[0] else ""), flush=True)
    print()


for js in JSONS:
    r = json.load(open(js))
    pid = r["classes"].index("person")
    for mode, m in r["modes"].items():
        score("%s %s" % (r["network"], mode), m["frames"], pid, m.get("ms_mean"))

if "--frcnn" in sys.argv:
    import torch, torchvision
    wts = torchvision.models.detection.FasterRCNN_ResNet50_FPN_Weights.COCO_V1
    model = torchvision.models.detection.fasterrcnn_resnet50_fpn(weights=wts, box_score_thresh=0.05).eval().cuda()
    model.transform.min_size = (400 * P.DETECT_SCALE,); model.transform.max_size = 640 * P.DETECT_SCALE
    out = {}; times = []
    for fn in frames:
        img = np.load(os.path.join(FRAMES, fn))["img"]
        t0 = time.time()
        with torch.inference_mode():
            o = model([torch.from_numpy(img).permute(2, 0, 1).float().div(255).cuda()])[0]
        torch.cuda.synchronize(); times.append(time.time() - t0)
        out[fn] = [list(map(float, b)) + [int(l), float(s)] for b, l, s in
                   zip(o["boxes"].cpu().numpy(), o["labels"].cpu().numpy(), o["scores"].cpu().numpy())]
    score("FasterRCNN x%d (Brev L40S)" % P.DETECT_SCALE, out, P.PERSON_LABEL, 1000 * float(np.mean(times[1:])))
