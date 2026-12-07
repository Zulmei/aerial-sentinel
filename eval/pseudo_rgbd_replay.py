# pseudo_rgbd_replay.py -- replays a recorded walk through the room map (MapState + cuVSLAM RGB-D) with depth predicted
# from the colour image instead of the Kinect depth. dist_m and xyz_m of every person are replaced by predicted values
# too, so nothing on the resulting map comes from the Kinect's depth camera (levelling still uses its accelerometer).
#   python eval/pseudo_rgbd_replay.py <walk folder> --out <folder> [--runs 3] [--depth kinect] [--fast]
# Feeds every recorded frame, not only the tracking ones: SLAM needs the images in between. --depth kinect runs the same
# replay with the recorded depth, as the baseline. cuVSLAM is not deterministic, so compare several runs.
# Writes, in TUM format (timestamp tx ty tz qx qy qz qw; seconds, metres, camera optical axes, origin = first tracked
# frame, not levelled): traj_<depth>_run<N>.txt and traj_recorded.txt (the live map's own poses), plus
# summary_<depth>.json.
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
from depth_predictor import to_mm               # noqa: E402
from kinect_map_state import MapState             # noqa: E402
from mono_distance import predicted_distance     # noqa: E402
from walk_reader import read_records, read_walk   # noqa: E402


def with_predicted_people(header, depth_m):
    """Copy of the header with dist_m / xyz_m of every person taken from the predicted depth (metres)."""
    fx, fy, cx, cy = header["K"][2:]
    people = []
    for p in header.get("people") or []:
        z, uv = predicted_distance(depth_m, p["box"])
        if z is None or not np.isfinite(z) or z <= 0:
            people.append(dict(p, dist_m=None, xyz_m=None))
            continue
        people.append(dict(p, dist_m=round(z, 3), xyz_m=[round((uv[0] - cx) * z / fx, 3),
                                                        round((uv[1] - cy) * z / fy, 3), round(z, 3)]))
    return dict(header, people=people)


def walk_inputs(frames, predict=None):
    """(header, rgb, depth uint16 mm) per walk frame for MapState, with predicted depth when predict is given."""
    for f in frames:
        if predict is None:
            yield f.header, f.rgb, f.depth_mm
        else:
            depth_m = predict(f.rgb)
            yield with_predicted_people(f.header, depth_m), f.rgb, to_mm(depth_m)


def run_map(inputs, tracker_factory, paced=True):
    """Feeds (header, rgb, depth) tuples to a new MapState. Returns it with the trajectory [(t_ns, 4x4 T_world)] of
    the tracked frames. paced: never faster than recorded, because cuVSLAM's background optimisation falls behind."""
    m, traj, t_first, wall_first = MapState(tracker_factory), [], None, None
    for header, rgb, depth in inputs:
        if paced:
            if t_first is None:
                t_first, wall_first = header["t_ns"], time.time()
            wait = (header["t_ns"] - t_first) / 1e9 - (time.time() - wall_first)
            if wait > 0:
                time.sleep(wait)
        skipped = m.st["skipped"]
        m.on_frame(header, rgb, depth)
        if m.st["skipped"] == skipped and m.st["state"] == "tracking":
            traj.append((header["t_ns"], m.last_W.copy()))
    return m, traj


def quaternion(R):
    """(x, y, z, w) of a rotation matrix."""
    R = np.asarray(R, float)
    q = np.array([1 + R[0, 0] - R[1, 1] - R[2, 2], 1 - R[0, 0] + R[1, 1] - R[2, 2],
                  1 - R[0, 0] - R[1, 1] + R[2, 2], 1 + R[0, 0] + R[1, 1] + R[2, 2]])
    i = int(q.argmax())                       # largest component first: no division by a small number
    s = 2 * np.sqrt(q[i])
    a, b, c = R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]
    xy, xz, yz = R[0, 1] + R[1, 0], R[0, 2] + R[2, 0], R[1, 2] + R[2, 1]
    out = [(q[0], xy, xz, a), (xy, q[1], yz, b), (xz, yz, q[2], c), (a, b, c, q[3])][i]
    return np.array(out) / s


def save_tum(path, traj):
    with open(path, "w") as f:
        f.write("# timestamp tx ty tz qx qy qz qw\n")
        for t_ns, T in traj:
            T = np.asarray(T, float)
            f.write("%d.%09d " % divmod(int(t_ns), 10**9) +
                    " ".join("%.6f" % v for v in list(T[:3, 3]) + list(quaternion(T[:3, :3]))) + "\n")


def recorded_trajectory(walk):
    return [(r["header"]["t_ns"], r["state"]["T_world"]) for r in read_records(walk)
            if (r.get("state") or {}).get("state") == "tracking"]


def summarize(m, traj):
    s = m.snapshot()
    out = {k: s[k] for k in ("frames", "lost", "restarts", "jumps", "loop_closures", "skipped", "unplaced", "level")}
    pos = np.array([T[:3, 3] for _, T in traj]).reshape(-1, 3)
    out.update(tracked=len(traj), person_dots=len(s["dots"]),
               path_length_m=round(float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()), 3),
               end_to_start_m=round(float(np.linalg.norm(pos[-1] - pos[0])), 3) if len(pos) else None)
    return out


def gpu_name():
    """Name of the GPU cuVSLAM runs on, for the result files."""
    try:
        out = subprocess.check_output(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"])
        return out.decode().splitlines()[0].strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("walk")
    ap.add_argument("--out", required=True)
    ap.add_argument("--depth", choices=("predicted", "kinect"), default="predicted")
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--fast", action="store_true", help="no real-time pacing (worse SLAM, for quick checks only)")
    a = ap.parse_args()
    from kinect_map_node import CuvslamTracker
    predict = None
    if a.depth == "predicted":
        from depth_predictor import DepthPredictor
        predict = DepthPredictor()
    os.makedirs(a.out, exist_ok=True)
    save_tum(os.path.join(a.out, "traj_recorded.txt"), recorded_trajectory(a.walk))
    runs = []
    for r in range(1, a.runs + 1):
        m, traj = run_map(walk_inputs(read_walk(a.walk, tracking_only=False), predict), CuvslamTracker, not a.fast)
        save_tum(os.path.join(a.out, "traj_%s_run%d.txt" % (a.depth, r)), traj)
        runs.append(summarize(m, traj))
        print("run %d: %s" % (r, json.dumps(runs[-1])), flush=True)
    info = dict(predict.info if predict else {}, walk=os.path.basename(os.path.abspath(a.walk)), depth=a.depth,
                slam_hardware=gpu_name(), paced=not a.fast, runs=runs)
    with open(os.path.join(a.out, "summary_%s.json" % a.depth), "w") as f:
        json.dump(info, f, indent=1)


if __name__ == "__main__":
    main()
