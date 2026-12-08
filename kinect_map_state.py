# kinect_map_state.py -- the Kinect room map's state (numpy only, no cuVSLAM / cv2 / network), so it is unit-tested on
# the Mac (tests/test_kinect_map_state.py) and driven live by kinect_map_node.py and offline by kinect_replay.py.
# Per frame: skip old frames, wait for usable depth, track (tracker made by tracker_factory(K)), anchor the first pose
# as the map origin (restart from the last good pose after a loss, like vslam_node.py), level the map from the Kinect
# accelerometer (or a floor-plane fit when there is none), and place each person's 3D point as a dot on the floor map.
import time

import numpy as np

from kinect_geometry import T_world, anchor_for, heading, level_from_gravity, place, to_floor
from kinect_people_tracks import PeopleTracks

START_MEDIAN_MM = 600       # tracking starts on the first frame with median valid depth > 0.6 m ...
START_VALID_FRAC = 0.30     # ... and > 30% valid pixels
LEVEL_SPAN_NS = 1000000000  # accelerometer averaged over the first second
MAX_PATH, MAX_DOTS = 2000, 5000
# Walk 2026-11-24: with the Kinect set down facing the desk (10-13% valid depth) cuVSLAM did not report "lost" but
# jumped 4-6 m per frame. Such frames are not tracked, and a move > MAX_JUMP_M + MAX_SPEED_MPS * seconds since the
# last good pose counts as lost (an 8 m jump right after a no-depth gap got through a fixed 1 s window).
TRACK_VALID_FRAC = 0.25
MAX_JUMP_M = 1.0
MAX_SPEED_MPS = 1.5   # plus this much per second since the last good pose (gaps after "no depth view")


def floor_gravity(depth, K, iters=200, tol_m=0.03, seed=0):
    """Gravity direction (optical axes) from a RANSAC plane fit to the lower half of the depth image, or None when
    no floor-like plane (normal within 60 deg of the camera's up, holding >= 30% of the points) is found."""
    w, h, fx, fy, cx, cy = K
    d = depth[h // 2::8, ::8].astype(np.float64) / 1000.0
    v, u = np.mgrid[h // 2:h:8, 0:w:8]
    ok = d > 0
    if ok.sum() < 50:
        return None
    z = d[ok]
    P = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z], 1)
    rng = np.random.RandomState(seed)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        off = -n @ a
        if off < 0:                      # orient the normal towards the camera (= up for a floor below it)
            n, off = -n, -off
        if n @ np.array([0.0, -1.0, 0.0]) < 0.5:
            continue
        cnt = int((np.abs(P @ n + off) < tol_m).sum())
        if cnt > best_n:
            best, best_n = n, cnt
    if best is None or best_n < 0.3 * len(P):
        return None
    return (-best).tolist()


class MapState:
    def __init__(self, tracker_factory):
        self.factory = tracker_factory
        self.people = PeopleTracks()
        self.reset()

    def reset(self):
        self.trk, self.anchor, self.last_W, self.last_good_t = None, None, None, None
        self.last_t, self.started = None, False
        self.R, self.level, self.level_frozen = level_from_gravity([0, 1, 0]), "none", False
        self.acc, self.acc_t0 = [], None
        self.path, self.dots, self.cam = [], [], {"x": 0.0, "y": 0.0, "heading": 0.0}
        self.st = {"state": "waiting", "frames": 0, "lost": 0, "restarts": 0, "loop_closures": 0, "skipped": 0,
                   "unplaced": 0, "people_now": 0, "jumps": 0}
        self.ms, self.t_in = [], []
        self.people.reset()

    def _update_level(self, header, depth):
        if self.level_frozen:
            return
        a, t = header.get("accel"), header["t_ns"]
        if a is not None and np.linalg.norm(a) < 1.0:   # no reading (all zeros): would make the level NaN
            a = None
        if a is not None:
            if self.acc_t0 is None:
                self.acc_t0 = t
            self.acc.append(a)
            self.R, self.level = level_from_gravity(np.mean(self.acc, 0)), "accel"
            self.level_frozen = t - self.acc_t0 >= LEVEL_SPAN_NS
        elif not self.acc and header.get("accel") is None:
            g = floor_gravity(depth, header["K"])
            if g is not None:
                self.R, self.level, self.level_frozen = level_from_gravity(g), "floor", True

    def on_frame(self, header, rgb, depth):
        t = header["t_ns"]
        if self.last_t is not None and t <= self.last_t:
            self.st["skipped"] += 1
            return
        self.last_t = t
        self.t_in = [x for x in self.t_in if t - x < 2000000000] + [t]
        people = header.get("people") or []
        self.st["people_now"] = len(people)
        if not self.started:
            valid = depth[depth > 0]
            if valid.size < START_VALID_FRAC * depth.size or float(np.median(valid)) <= START_MEDIAN_MM:
                self.st["state"] = "waiting"
                return
            self.started = True
        # level from the camera's pose around the first tracked frame (= the map origin), not from while it waited
        self._update_level(header, depth)
        valid_frac = np.count_nonzero(depth) / float(depth.size)
        if valid_frac < TRACK_VALID_FRAC:          # camera covered / set down facing something close
            self.st["state"] = "no depth view"
            self.st["unplaced"] += len(people)
            return
        if self.trk is None:
            self.trk = self.factory(header["K"])
        t0 = time.perf_counter()
        T_track, lc = self.trk.track(t, rgb, depth)
        self.ms = (self.ms + [(time.perf_counter() - t0) * 1000])[-100:]
        self.st["frames"] += 1
        self.st["loop_closures"] = max(self.st["loop_closures"], int(lc or 0))
        W = None
        if T_track is not None:
            if self.anchor is None:
                if self.last_W is not None:
                    self.st["restarts"] += 1
                self.anchor = anchor_for(self.last_W if self.last_W is not None else np.eye(4), T_track)
            W = T_world(self.anchor, T_track)
            if self.last_W is not None and self.last_good_t is not None and \
                    np.linalg.norm(W[:3, 3] - self.last_W[:3, 3]) > \
                    MAX_JUMP_M + MAX_SPEED_MPS * (t - self.last_good_t) / 1e9:
                self.st["jumps"] += 1                  # faster than anyone walks with a camera
                W = None
        if W is None:
            self.st["lost"] += 1
            self.st["state"] = "lost"
            self.st["unplaced"] += len(people)
            if self.path and self.path[-1] is not None:
                self.path.append(None)
            if self.anchor is not None:            # restart from the last good pose on the next frame
                self.trk, self.anchor = None, None
            return
        self.last_W, self.last_good_t = W, t
        self.st["state"] = "tracking"
        x, y, _ = to_floor(self.R, W[:3, 3])
        self.cam = {"x": x, "y": y, "heading": heading(self.R, W)}
        self.path.append([x, y])
        seen = []
        for p in people:
            if p.get("dist_m") is None or not p.get("xyz_m"):
                self.st["unplaced"] += 1
                continue
            px, py, pz = to_floor(self.R, place(W, p["xyz_m"]))
            self.dots.append((t, px, py, pz, p["dist_m"]))
            seen.append((px, py))
        del self.dots[:-MAX_DOTS]
        self.people.update(t, seen)

    def snapshot(self):
        path = self.path
        if len(path) > MAX_PATH:
            step = len(path) // MAX_PATH + 1
            path = [q for i, q in enumerate(path) if q is None or i % step == 0 or i == len(path) - 1]
        now = self.last_t or 0
        fps = (len(self.t_in) - 1) / ((self.t_in[-1] - self.t_in[0]) / 1e9) if len(self.t_in) > 1 and \
            self.t_in[-1] > self.t_in[0] else 0.0
        s = dict(self.st)
        s.update(path=path, cam=self.cam, level=self.level, fps_in=round(fps, 1),
                 slam_ms=round(float(np.mean(self.ms)), 1) if self.ms else 0.0,
                 people=self.people.snapshot(now),
                 dots=[{"x": x, "y": y, "z": z, "dist_m": d, "age_s": round((now - t) / 1e9, 1)}
                       for (t, x, y, z, d) in self.dots])
        return s
