# kinect_replay_poses.py -- replay a recorded walk like kinect_replay.py, but log the odometry pose and the SLAM pose of
# every frame, to see what trips MapState's jump guard (JUMP_GUARD.md). The guard is chosen at run time:
#   --guard-on slam       MapState's own check, on the SLAM pose
#   --guard-on odometry   the same check on the odometry pose; the SLAM pose may jump (loop closure)
#   --max-jump-m inf      no guard
#   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay_poses.py /isaac-sim/kinect_walks/<walk> --out <folder>
#       --guard-on slam [--max-jump-m 1.0] [--runs 3]
# Writes per run <folder>/<walk>_<guard>_<limit>m_run<N>.csv and .tum:
#   .csv  one line per frame. odom_* and slam_* are in the frame of the current tracker (column "tracker", +1 per
#         restart). *_step_m: distance from that tracker's last accepted pose, what the guard compares with limit_m.
#         loop_closures: distinct ones so far in the run. final_x/y: the map path (floor, metres), empty when no pose
#         was accepted. A cell is empty when there is no value.
#   .tum  "t x y z qx qy qz qw" of the accepted poses, same world as T_world in frames.jsonl (first camera's optical
#         axes: x right, y down, z forward), seconds and metres.
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kinect_map_state                       # noqa: E402
from kinect_map_state import MapState          # noqa: E402

AXES = ("x", "y", "z", "qx", "qy", "qz", "qw")
COLUMNS = (["file", "t_ns", "state", "tracker"] + ["odom_" + a for a in AXES] + ["slam_" + a for a in AXES] +
           ["odom_step_m", "slam_step_m", "limit_m", "loop_closures", "guard_fired", "final_x", "final_y"])


def quat(R):
    """Rotation matrix -> (x, y, z, w) with w >= 0."""
    xx, xy, xz, yx, yy, yz, zx, zy, zz = np.asarray(R, float).ravel()
    Q = np.array([[xx - yy - zz, 0, 0, 0],
                  [yx + xy, yy - xx - zz, 0, 0],
                  [zx + xz, zy + yz, zz - xx - yy, 0],
                  [zy - yz, xz - zx, yx - xy, xx + yy + zz]])
    q = np.linalg.eigh(Q)[1][:, -1]              # eigh reads the lower triangle
    return q if q[3] >= 0 else -q


class CuvslamPoses:
    """CuvslamTracker's cuVSLAM, returning both poses and the timestamps of its last (up to 10) loop closures."""

    def __init__(self, K):
        from kinect_map_node import CuvslamTracker
        self.trk = CuvslamTracker(K).trk

    def track(self, t_ns, rgb, depth_u16):
        from kinect_map_node import pose_to_T
        odom, slam = self.trk.track(int(t_ns), [np.ascontiguousarray(rgb)], depths=[np.ascontiguousarray(depth_u16)])
        try:
            closures = [p.timestamp_ns for p in self.trk.slam.get_loop_closure_poses()]
        except Exception:
            closures = None                      # logged as an empty cell, not as 0
        if odom.world_from_rig is None:
            return None, None, closures
        return pose_to_T(odom.world_from_rig.pose), None if slam is None else pose_to_T(slam), closures


class PoseReplay:
    """A MapState fed by poses_factory(K) trackers, whose track() returns (T_odom, T_slam, loop closure timestamps)."""

    def __init__(self, poses_factory, max_jump_m, guard_on):
        assert guard_on in ("slam", "odometry")
        self.poses_factory, self.max_jump_m, self.guard_on = poses_factory, max_jump_m, guard_on
        self.trackers, self.closures, self.rows, self.tum = 0, set(), [], []
        self.map = MapState(self._new_tracker)

    def _new_tracker(self, K):
        self.poses = self.poses_factory(K)
        self.trackers += 1
        self.prev = None                         # (t_ns, T_odom, T_slam) of this tracker's last accepted pose
        return self

    def track(self, t_ns, rgb, depth):
        """The tracker MapState sees: returns only the SLAM pose, or None when the odometry guard fires."""
        odom, slam, closures = self.poses.track(t_ns, rgb, depth)
        self.closures.update(closures or [])
        f = self.seen = {"odom": odom, "slam": slam, "closures": None if closures is None else len(self.closures)}
        if odom is None:
            return None, len(self.closures)
        f["used"] = slam if slam is not None else odom
        if self.prev is not None:
            t0, odom0, used0 = self.prev
            f["odom_step"] = float(np.linalg.norm(odom[:3, 3] - odom0[:3, 3]))
            f["slam_step"] = float(np.linalg.norm(f["used"][:3, 3] - used0[:3, 3]))
            f["limit"] = self.max_jump_m + kinect_map_state.MAX_SPEED_MPS * (t_ns - t0) / 1e9
            if self.guard_on == "odometry" and f["odom_step"] > f["limit"]:
                f["fired"] = True
                return None, len(self.closures)
        return f["used"], len(self.closures)

    def feed(self, header, rgb, depth, file=None):
        m, t, self.seen = self.map, header["t_ns"], {}
        skipped, jumps = m.st["skipped"], m.st["jumps"]
        default = kinect_map_state.MAX_JUMP_M
        kinect_map_state.MAX_JUMP_M = self.max_jump_m if self.guard_on == "slam" else float("inf")
        try:
            m.on_frame(header, rgb, depth)
        finally:
            kinect_map_state.MAX_JUMP_M = default
        f = self.seen
        state = "skipped" if m.st["skipped"] > skipped else m.st["state"]
        accepted = state == "tracking"
        row = {"file": file, "t_ns": t, "state": state, "tracker": self.trackers,
               "odom_step_m": f.get("odom_step"), "slam_step_m": f.get("slam_step"), "limit_m": f.get("limit"),
               "loop_closures": f.get("closures"), "guard_fired": int(f.get("fired", False) or m.st["jumps"] > jumps)}
        for name in ("odom", "slam"):
            T = f.get(name)
            if T is not None:
                row.update(zip([name + "_" + a for a in AXES], [*T[:3, 3], *quat(T[:3, :3])]))
        if accepted:
            self.prev = (t, f["odom"], f["used"])
            row["final_x"], row["final_y"] = m.path[-1]
            self.tum.append((t, *m.last_W[:3, 3], *quat(m.last_W[:3, :3])))
        self.rows.append(row)
        return row

    def write(self, base):
        with open(base + ".csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, COLUMNS, restval="")
            w.writeheader()
            for r in self.rows:
                w.writerow({k: "%.6f" % v if isinstance(v, float) else v for k, v in r.items()})
        with open(base + ".tum", "w") as fh:
            for t, *pose in self.tum:
                fh.write("%d.%09d %s\n" % (t // 10**9, t % 10**9, " ".join("%.6f" % v for v in pose)))


def load_frame(walk, n):
    """(rgb, depth) of one recorded frame, or None when a file is missing or unreadable."""
    import cv2
    rgb = cv2.imread(os.path.join(walk, "rgb", "%06d.jpg" % n))
    depth = cv2.imread(os.path.join(walk, "depth", "%06d.png" % n), cv2.IMREAD_UNCHANGED)
    return None if rgb is None or depth is None else (cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB), depth)


def run(walk, max_jump_m, guard_on, fast=False, poses_factory=CuvslamPoses):
    """Replay one walk (paced like kinect_replay.run). Returns the PoseReplay and the number of unreadable frames."""
    r, missing, t_first, wall_first = PoseReplay(poses_factory, max_jump_m, guard_on), 0, None, None
    with open(os.path.join(walk, "frames.jsonl")) as fh:
        for line in fh:
            rec = json.loads(line)
            h, n = rec["header"], rec.get("file", rec["header"]["n"])
            if not fast:
                if t_first is None:
                    t_first, wall_first = h["t_ns"], time.time()
                wait = (h["t_ns"] - t_first) / 1e9 - (time.time() - wall_first)
                if wait > 0:
                    time.sleep(wait)
            images = load_frame(walk, n)
            if images is None:
                missing += 1
                continue
            r.feed(h, *images, file=n)
    return r, missing


def report(r):
    """Text lines: totals, then every frame where a pose moved more than the limit or the guard fired."""
    s, end = r.map.snapshot(), [p for p in r.map.path if p is not None]
    fired = sum(row["guard_fired"] for row in r.rows)
    out = ["frames %d lost %d guard fired %d restarts %d loop closures %d | end %.2f m from start" % (
        s["frames"], s["lost"], fired, s["restarts"], len(r.closures), np.hypot(*end[-1]) if end else float("nan"))]
    steps = [row for row in r.rows if row["limit_m"] is not None]
    for name in ("odom", "slam"):
        if steps:
            big = max(steps, key=lambda row: row[name + "_step_m"])
            out.append("   largest %s step %.2f m at file %s" % (name, big[name + "_step_m"], big["file"]))
    for row in steps:
        odom, slam = row["odom_step_m"] > row["limit_m"], row["slam_step_m"] > row["limit_m"]
        if odom or slam:
            out.append("   file %s: odometry moved %.2f m, SLAM %.2f m, limit %.2f m, loop closures %s: %s, guard %s" % (
                row["file"], row["odom_step_m"], row["slam_step_m"], row["limit_m"], row["loop_closures"],
                "both jumped" if odom and slam else "only SLAM jumped" if slam else "only odometry jumped",
                "fired" if row["guard_fired"] else "did not fire"))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("walk")
    ap.add_argument("--out", required=True, help="folder for the .csv and .tum files")
    ap.add_argument("--guard-on", choices=("slam", "odometry"), required=True)
    ap.add_argument("--max-jump-m", type=float, default=kinect_map_state.MAX_JUMP_M, help="inf: no guard")
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--fast", action="store_true", help="no real-time pacing (much worse SLAM)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    walk_name = os.path.basename(os.path.normpath(a.walk))
    for i in range(1, a.runs + 1):
        r, missing = run(a.walk, a.max_jump_m, a.guard_on, a.fast)
        base = os.path.join(a.out, "%s_%s_%gm_run%d" % (walk_name, a.guard_on, a.max_jump_m, i))
        r.write(base)
        print("run %d, guard on %s, %g m: " % (i, a.guard_on, a.max_jump_m) + "\n".join(report(r)))
        if missing:
            print("   %d frames skipped: image missing or unreadable" % missing)
        print("   wrote %s.csv and .tum" % base, flush=True)


if __name__ == "__main__":
    main()
