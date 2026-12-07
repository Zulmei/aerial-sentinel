# Run: python3 tests/test_kinect_map_state.py   (plain asserts, numpy only; MapState with a fake tracker)
import math
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kinect_map_state import MapState, floor_gravity  # noqa: E402

K = [640, 480, 525.0, 525.0, 319.5, 239.5]
RGB = np.zeros((480, 640, 3), np.uint8)
DEPTH_OK = np.full((480, 640), 2000, np.uint16)      # 2 m everywhere: passes the start gate
DEPTH_NONE = np.zeros((480, 640), np.uint16)
LEVEL = [0.0, 9.81, 0.0]


def T_at(x, y, z):
    T = np.eye(4); T[:3, 3] = [x, y, z]
    return T


class Fake:
    """tracker_factory: every tracker it makes pops results from one shared list; counts calls and trackers."""

    def __init__(self, results):
        self.results, self.calls, self.made = list(results), 0, 0

    def __call__(self, K):
        self.made += 1
        fake = self

        class Trk:
            def track(self, t_ns, rgb, depth):
                fake.calls += 1
                return fake.results.pop(0), 0
        return Trk()


def hdr(t, people=(), accel=LEVEL):
    return {"n": t, "t_ns": t, "K": K, "accel": accel, "people": list(people)}


def person(xyz, dist=None):
    return {"box": [0, 0, 10, 10], "score": 0.9, "dist_m": dist if dist is not None else (xyz[2] if xyz else None),
            "xyz_m": xyz}


def test_waits_for_depth():
    f = Fake([])
    m = MapState(f)
    m.on_frame(hdr(100), RGB, DEPTH_NONE)
    assert m.snapshot()["state"] == "waiting" and f.calls == 0


def test_origin_is_first_pose():
    m = MapState(Fake([T_at(5, 0, 0)]))
    m.on_frame(hdr(100), RGB, DEPTH_OK)
    s = m.snapshot()
    assert s["state"] == "tracking"
    assert abs(s["cam"]["x"]) < 1e-9 and abs(s["cam"]["y"]) < 1e-9


def test_skips_old_frames():
    f = Fake([np.eye(4), np.eye(4), np.eye(4)])
    m = MapState(f)
    for t in (100, 200, 150, 200):
        m.on_frame(hdr(t), RGB, DEPTH_OK)
    assert f.calls == 2


def test_unplaced_counts():
    f = Fake([np.eye(4), None, T_at(0, 0, 1)])
    m = MapState(f)
    m.on_frame(hdr(100, [person(None)]), RGB, DEPTH_OK)                   # no distance
    m.on_frame(hdr(200, [person([0, 0, 2])]), RGB, DEPTH_OK)              # tracking lost
    s = m.snapshot()
    assert s["unplaced"] == 2 and s["dots"] == [] and s["state"] == "lost"
    m.on_frame(hdr(300), RGB, DEPTH_OK)                                    # new tracker, continues
    s = m.snapshot()
    assert s["restarts"] == 1 and s["state"] == "tracking" and f.made == 2
    assert None in s["path"]
    assert abs(s["cam"]["x"]) < 1e-9                                      # continues from the last good pose


def test_person_dot_position():
    m = MapState(Fake([np.eye(4)]))
    m.on_frame(hdr(100, [person([0, 0, 2])]), RGB, DEPTH_OK)
    s = m.snapshot()
    assert len(s["dots"]) == 1
    d = s["dots"][0]
    assert abs(d["x"] - 2) < 1e-6 and abs(d["y"]) < 1e-6 and s["level"] == "accel"


def test_floor_gravity_from_depth():
    # camera 1.5 m above a flat floor, pitched 30 deg down: floor depth below the horizon
    a = math.radians(30)
    fx, fy, cx, cy = 525.0, 525.0, 319.5, 239.5
    v, u = np.mgrid[0:480, 0:640]
    ray = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1)
    down = np.array([0, math.cos(a), math.sin(a)])                 # gravity direction in optical axes
    along = ray @ down                                             # ray's downward component per unit z
    z = np.where(along > 0.05, 1.5 / np.maximum(along, 1e-9), 0)   # distance along z to the floor
    depth = np.clip(z * 1000, 0, 8000).astype(np.uint16)
    depth[z * 1000 > 8000] = 0
    g = floor_gravity(depth, K)
    assert g is not None
    g = np.asarray(g) / np.linalg.norm(g)
    assert np.degrees(np.arccos(np.clip(g @ down, -1, 1))) < 2.0


def test_no_accel_no_floor_level_none():
    m = MapState(Fake([np.eye(4)]))
    m.on_frame(hdr(100, accel=None), RGB, DEPTH_OK)   # a wall at 2 m, no floor: no level possible
    assert m.snapshot()["level"] == "none"


def test_low_depth_frames_not_tracked():
    # walk 2026-11-24: Kinect set down facing the desk, 10-13% valid depth -> cuVSLAM made 4-6 m jumps
    f = Fake([np.eye(4)])
    m = MapState(f)
    m.on_frame(hdr(100), RGB, DEPTH_OK)
    low = DEPTH_OK.copy(); low[:, 64:] = 0                       # 10% valid
    m.on_frame(hdr(200, [person([0, 0, 2])]), RGB, low)
    s = m.snapshot()
    assert f.calls == 1 and s["state"] == "no depth view" and s["unplaced"] == 1 and s["dots"] == []


def test_pose_jump_treated_as_lost():
    f = Fake([np.eye(4), T_at(4, 0, 0), T_at(0, 0, 0.1)])
    m = MapState(f)
    m.on_frame(hdr(100000000), RGB, DEPTH_OK)
    m.on_frame(hdr(200000000, [person([0, 0, 2])]), RGB, DEPTH_OK)   # 4 m in 0.1 s: bogus
    s = m.snapshot()
    assert s["state"] == "lost" and s["unplaced"] == 1 and s["dots"] == [] and s["jumps"] == 1
    m.on_frame(hdr(300000000), RGB, DEPTH_OK)                          # new tracker continues from the good pose
    s = m.snapshot()
    assert f.made == 2 and abs(s["cam"]["x"]) < 1e-9 and abs(s["cam"]["y"]) < 1e-9


class FakeOdom(Fake):
    """Like Fake, but results are (SLAM pose, odometry pose) and the trackers have T_odom, as CuvslamTracker does."""

    def __call__(self, K):
        trk = super().__call__(K)
        track = trk.track

        def split(t_ns, rgb, depth):
            (slam, trk.T_odom), lc = track(t_ns, rgb, depth)
            return slam, lc
        trk.track = split
        return trk


def test_odometry_jump_treated_as_lost():
    f = FakeOdom([(T_at(5, 0, 0), T_at(5, 0, 0)), (T_at(9, 0, 0), T_at(9, 0, 0)), (np.eye(4), np.eye(4))])
    m = MapState(f)
    m.on_frame(hdr(100000000), RGB, DEPTH_OK)
    m.on_frame(hdr(200000000, [person([0, 0, 2])]), RGB, DEPTH_OK)   # 4 m in 0.1 s
    s = m.snapshot()
    assert s["state"] == "lost" and s["unplaced"] == 1 and s["dots"] == [] and s["jumps"] == 1
    m.on_frame(hdr(300000000), RGB, DEPTH_OK)                          # new tracker: not compared with the old one's 5 m
    s = m.snapshot()
    assert f.made == 2 and s["jumps"] == 1 and s["state"] == "tracking" and abs(s["cam"]["y"]) < 1e-9


def test_slam_correction_with_steady_odometry_is_kept():
    f = FakeOdom([(np.eye(4), np.eye(4)), (T_at(0, 0, -1.5), T_at(0, 0, 0.1)), (T_at(0, 0, -1.4), T_at(0, 0, 0.2))])
    m = MapState(f)
    for k in (1, 2, 3):
        m.on_frame(hdr(k * 100000000), RGB, DEPTH_OK)
    s = m.snapshot()
    assert f.made == 1 and s["jumps"] == 0 and s["lost"] == 0 and abs(s["cam"]["x"] + 1.4) < 1e-9


def test_cuvslam_tracker_gives_the_guard_its_odometry_pose():
    sys.modules.setdefault("cv2", types.ModuleType("cv2"))             # imported by the node, not used here
    from kinect_map_node import CuvslamTracker

    def pose(x):
        return types.SimpleNamespace(rotation=[0, 0, 0, 1], translation=[x, 0, 0])
    trk = CuvslamTracker.__new__(CuvslamTracker)                       # without starting cuVSLAM
    trk.n, trk.lc = 0, 0
    for slam, want in ((pose(1), 1), (None, 2)):                       # no SLAM pose: the odometry pose is returned
        est = types.SimpleNamespace(world_from_rig=types.SimpleNamespace(pose=pose(2)))
        trk.trk = types.SimpleNamespace(track=lambda *a, **k: (est, slam))
        T, _ = trk.track(100, RGB, DEPTH_OK)
        assert T[0, 3] == want and trk.T_odom[0, 3] == 2


def test_jump_after_no_depth_gap_treated_as_lost():
    # walk 2026-11-24_213123: after a few seconds of "no depth view" the next pose was 8 m away and was accepted
    f = Fake([np.eye(4), T_at(6, 0, 5), T_at(0, 0, 0.2)])
    m = MapState(f)
    m.on_frame(hdr(100000000), RGB, DEPTH_OK)
    low = DEPTH_OK.copy(); low[:, 64:] = 0
    for k in range(2, 30):                                             # ~3 s without usable depth
        m.on_frame(hdr(k * 100000000), RGB, low)
    m.on_frame(hdr(3100000000), RGB, DEPTH_OK)                          # 7.8 m after 3 s: bogus
    s = m.snapshot()
    assert s["state"] == "lost" and s["jumps"] == 1


def test_walking_speed_after_gap_is_kept():
    f = Fake([np.eye(4), T_at(0, 0, 2.5)])
    m = MapState(f)
    m.on_frame(hdr(100000000), RGB, DEPTH_OK)
    m.on_frame(hdr(3100000000), RGB, DEPTH_OK)                          # 2.5 m in 3 s: plausible walking
    s = m.snapshot()
    assert s["state"] == "tracking" and s["jumps"] == 0


def test_level_measured_after_start_not_while_waiting():
    # review: streaming while set down (waiting) froze the level in that pose; the map origin is the first tracked frame
    m = MapState(Fake([np.eye(4)]))
    tilted = [0.0, math.cos(math.radians(40)), math.sin(math.radians(40))]   # facing down at the desk
    for k in range(1, 20):                                                   # 1.9 s waiting with that pose
        m.on_frame(hdr(k * 100000000, accel=[9.81 * v for v in tilted]), RGB, DEPTH_NONE)
    m.on_frame(hdr(2000000000, [person([0, 0, 2])], accel=LEVEL), RGB, DEPTH_OK)   # lifted level, starts
    d = m.snapshot()["dots"][0]
    assert abs(d["x"] - 2) < 1e-6 and abs(d["z"]) < 1e-6


def test_zero_accel_ignored():
    # review: [0, 0, 0] made level_from_gravity return NaN -> NaN in the SSE JSON froze the page
    m = MapState(Fake([np.eye(4)]))
    m.on_frame(hdr(100, [person([0, 0, 2])], accel=[0.0, 0.0, 0.0]), RGB, DEPTH_OK)
    s = m.snapshot()
    assert all(math.isfinite(v) for v in (s["cam"]["x"], s["cam"]["y"], s["cam"]["heading"]))
    assert all(math.isfinite(d["x"]) for d in s["dots"])


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
