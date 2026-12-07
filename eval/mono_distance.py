# mono_distance.py -- how far off is a person's distance without a depth camera? For every person box of a recorded
# walk, compares the Kinect distance (dist_m, forward depth z) with two single-image estimates:
#   box    pinhole from the box height: fx * 1.70 m / box height in pixels. Only meaningful for a standing person who
#          is fully in view, so boxes touching the image edge are flagged and also scored separately.
#   depth  Depth Anything V2 Metric Indoor Small: median predicted depth inside the shrunken box (same central region
#          as the Kinect distance).
#   python eval/mono_distance.py <walk folder> --out <folder> [--no-depth]
# Writes boxes.csv (one row per box), bins.csv and bins.md (error by Kinect distance) and run_info.json.
import argparse
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from walk_reader import read_walk   # noqa: E402

PERSON_H_M = 1.70
EDGE_PX = 3                                 # a box this close to the image border may be cut off
BIN_EDGES_M = [0, 1, 2, 3, 4, 5, 7]         # the Kinect distance stops at 6 m x 1.026
METHODS = ("box", "depth")
FIELDS = ["file", "t_ns", "person", "score", "x0", "y0", "x1", "y1", "edge", "kinect_m", "box_m", "box_err_m",
          "depth_m", "depth_err_m"]

# Copied unchanged from nano_kinect_people.py, which cannot be imported here (it needs freenect and TensorRT).
MIN_D, MAX_D = 400, 6000        # mm, Kinect v1 usable range (it returns 0 when it can't measure)
BIN = 100                       # mm
CLUSTER_FRAC = 0.15             # nearest bin group with at least this share of the valid pixels
MIN_VALID = 30                  # pixels with depth needed inside the shrunk box
MIN_VALID_FRAC = 0.4            # ... and at least this share of it (less = person too close to measure)


def person_distance(depth, box):
    """(distance_mm, (u, v)) of the nearest solid cluster inside the central part of box, or (None, None)."""
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    # central 50% of the width, 15%..75% of the height (torso + head, no feet/floor)
    u0, u1 = int(x0 + 0.25 * w), int(x1 - 0.25 * w)
    v0, v1 = int(y0 + 0.15 * h), int(y0 + 0.75 * h)
    u0, v0 = max(u0, 0), max(v0, 0)
    u1, v1 = min(u1, depth.shape[1]), min(v1, depth.shape[0])
    if u1 <= u0 or v1 <= v0:
        return None, None
    patch = depth[v0:v1, u0:u1]
    vv, uu = np.nonzero((patch >= MIN_D) & (patch <= MAX_D))
    # Closer than the Kinect's ~0.5 m minimum the person reads as 0 (no depth) and only the background behind
    # them is left, which would give a far, wrong distance (walk test: 3.7-4.1 m for someone at ~0.45 m).
    if vv.size < MIN_VALID or vv.size < MIN_VALID_FRAC * patch.size:
        return None, None
    d = patch[vv, uu].astype(np.float32)
    hist = np.bincount(((d - MIN_D) // BIN).astype(int), minlength=(MAX_D - MIN_D) // BIN + 1)
    smooth = hist + np.r_[0, hist[:-1]] + np.r_[hist[1:], 0]          # bin + both neighbours
    ok = np.nonzero(smooth >= CLUSTER_FRAC * d.size)[0]
    b = ok[0] if ok.size else int(smooth.argmax())
    lo, hi = MIN_D + (b - 1) * BIN, MIN_D + (b + 2) * BIN
    sel = (d >= lo) & (d < hi)
    return float(np.median(d[sel])), (float(np.median(uu[sel]) + u0), float(np.median(vv[sel]) + v0))


def shrunken_box(box, shape):
    """Integer (u0, v0, u1, v1) of the region person_distance looks at, or None when it is empty."""
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    u0, u1 = max(int(x0 + 0.25 * w), 0), min(int(x1 - 0.25 * w), shape[1])
    v0, v1 = max(int(y0 + 0.15 * h), 0), min(int(y0 + 0.75 * h), shape[0])
    return (u0, v0, u1, v1) if u1 > u0 and v1 > v0 else None


def predicted_distance(depth_m, box):
    """(z in metres, (u, v)): median predicted depth inside the shrunken box and the box's centre pixel, or
    (None, None)."""
    s = shrunken_box(box, depth_m.shape)
    if s is None:
        return None, None
    u0, v0, u1, v1 = s
    return float(np.median(depth_m[v0:v1, u0:u1])), ((u0 + u1 - 1) / 2.0, (v0 + v1 - 1) / 2.0)


def box_height_distance(box, fx, person_h_m=PERSON_H_M):
    h = box[3] - box[1]
    return fx * person_h_m / h if h > 0 else None


def touched_edges(box, width, height, margin=EDGE_PX):
    """Image edges the box touches, as letters out of 'LTRB' ('' = fully inside)."""
    x0, y0, x1, y1 = box
    return "".join(c for c, hit in (("L", x0 < margin), ("T", y0 < margin), ("R", x1 > width - margin),
                                    ("B", y1 > height - margin)) if hit)


def evaluate(frames, predict=None):
    """One dict (FIELDS) per person box. predict: rgb -> depth in metres, or None to skip the depth method."""
    rows = []
    for f in frames:
        people = f.header.get("people") or []
        if not people:
            continue
        width, height, fx = f.header["K"][:3]
        depth_m = predict(f.rgb) if predict else None
        for i, p in enumerate(people):
            est = {"box": box_height_distance(p["box"], fx),
                   "depth": predicted_distance(depth_m, p["box"])[0] if predict else None}
            ref = p.get("dist_m")
            row = dict(zip(("x0", "y0", "x1", "y1"), p["box"]), file=f.n, t_ns=f.t_ns, person=i, score=p.get("score"),
                       edge=touched_edges(p["box"], width, height), kinect_m=ref)
            for m in METHODS:
                row[m + "_m"] = est[m]
                row[m + "_err_m"] = est[m] - ref if est[m] is not None and ref is not None else None
            rows.append(row)
    return rows


def bin_table(rows, edges=BIN_EDGES_M):
    """Error statistics per box set (all / not touching the edge), method and Kinect distance bin, plus a total row
    per method. Error = estimate - Kinect. Boxes without a Kinect distance are left out."""
    out = []
    for name, keep in (("all", lambda r: True), ("no_edge", lambda r: not r["edge"])):
        for m in METHODS:
            pts = np.array([(r["kinect_m"], r[m + "_err_m"]) for r in rows
                            if keep(r) and r[m + "_err_m"] is not None], float).reshape(-1, 2)
            for lo, hi in list(zip(edges, edges[1:])) + [(edges[0], None)]:
                sel = pts if hi is None else pts[(pts[:, 0] >= lo) & (pts[:, 0] < hi)]
                if not len(sel):
                    continue
                ref, err = sel[:, 0], sel[:, 1]
                out.append({"boxes": name, "method": m, "kinect_range_m": "total" if hi is None else "%g-%g" % (lo, hi),
                            "n": len(sel), "mean_err_m": err.mean(), "mean_abs_err_m": np.abs(err).mean(),
                            "median_abs_err_m": np.median(np.abs(err)),
                            "mean_abs_err_pct": 100 * (np.abs(err) / ref).mean()})
    return out


def table_markdown(table, info):
    lines = ["# Single-image person distance vs Kinect", "",
             "Walk `%s`: %d person boxes in %d tracking frames, %d without a Kinect distance, %d touching the image "
             "edge." % (info["walk"], info["boxes"], info["frames"], info["boxes_without_kinect_distance"],
                        info["boxes_touching_edge"]),
             "Error = estimate - Kinect. The Kinect is the reference here, not ground truth."]
    if "depth_hardware" in info:
        lines.append("Depth model: %s, %s, run on %s." % (info["depth_model"], info["precision"],
                                                         info["depth_hardware"]))
    lines += ["", "| boxes | method | Kinect distance (m) | n | mean error (m) | mean abs. error (m) | "
              "median abs. error (m) | mean abs. error (%) |", "|---|---|---|---|---|---|---|---|"]
    for r in table:
        lines.append("| %s | %s | %s | %d | %+.2f | %.2f | %.2f | %.1f |" % (
            r["boxes"], r["method"], r["kinect_range_m"], r["n"], r["mean_err_m"], r["mean_abs_err_m"],
            r["median_abs_err_m"], r["mean_abs_err_pct"]))
    return "\n".join(lines) + "\n"


def write_csv(path, fields, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in r.items()})


def run(walk, out, predict=None, info=None):
    n_frames = [0]

    def counted():
        for f in read_walk(walk):
            n_frames[0] += 1
            yield f
    rows = evaluate(counted(), predict)
    table = bin_table(rows)
    info = dict(info or {}, walk=os.path.basename(os.path.abspath(walk)), frames=n_frames[0], boxes=len(rows),
                boxes_without_kinect_distance=sum(r["kinect_m"] is None for r in rows),
                boxes_touching_edge=sum(bool(r["edge"]) for r in rows), person_height_m=PERSON_H_M)
    os.makedirs(out, exist_ok=True)
    write_csv(os.path.join(out, "boxes.csv"), FIELDS, rows)
    write_csv(os.path.join(out, "bins.csv"), ["boxes", "method", "kinect_range_m", "n", "mean_err_m", "mean_abs_err_m",
                                             "median_abs_err_m", "mean_abs_err_pct"], table)
    md = table_markdown(table, info)
    with open(os.path.join(out, "bins.md"), "w") as f:
        f.write(md)
    with open(os.path.join(out, "run_info.json"), "w") as f:
        json.dump(info, f, indent=1)
    return rows, table, md


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("walk")
    ap.add_argument("--out", required=True)
    ap.add_argument("--no-depth", action="store_true", help="box-height method only (no GPU, no model)")
    a = ap.parse_args()
    predict = None
    if not a.no_depth:
        from depth_predictor import DepthPredictor
        predict = DepthPredictor()
    print(run(a.walk, a.out, predict, predict.info if predict else None)[2])


if __name__ == "__main__":
    main()
