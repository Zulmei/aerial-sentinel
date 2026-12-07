# Run: python3 tests/test_jump_guard_loop_closure.py   (plain asserts, numpy only; simulated walk, no cuVSLAM)
# A walk 5 m out and 5 m back at 0.7 m/s and 10 fps. Odometry drifts steadily; 1 s before the end the tracker closes the
# loop and its SLAM pose steps back onto the true path, while its odometry pose carries on. A tracker started after that
# knows nothing of the earlier map: its poses start at identity and it has no loop to close.
import csv
import json
import os
import sys
import tempfile
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import kinect_map_state  # noqa: E402
import kinect_replay_poses  # noqa: E402
from kinect_map_state import MapState  # noqa: E402
from kinect_replay_poses import PoseReplay, quat, report, run  # noqa: E402

K = [640, 480, 525.0, 525.0, 319.5, 239.5]
RGB = np.zeros((480, 640, 3), np.uint8)
DEPTH = np.full((480, 640), 2000, np.uint16)
DT_NS = 100000000
STEP_M = 0.07                                      # 0.7 m/s at 10 fps
Z = np.concatenate([np.arange(0, 72), np.arange(70, -1, -1)]) * STEP_M   # distance from the start, per frame
CLOSURE = len(Z) - 10
FAILURE = 40                                       # frame of the simulated tracking failure


def t_ns(i):
    return (i + 1) * DT_NS


def pose(z, back):
    T = np.diag([-1.0, 1.0, -1.0, 1.0]) if back else np.eye(4)     # walking back = turned around
    T[2, 3] = z
    return T


class SimTracker:
    """Returns (T_odom, T_slam, loop closure timestamps) like kinect_replay_poses.CuvslamPoses."""

    def __init__(self, drift_m, failure_m=0.0):
        self.drift_m, self.failure_m, self.start = drift_m, failure_m, None

    def track(self, t, rgb, depth):
        i = t // DT_NS - 1
        true = pose(Z[i], i >= 72)
        drifted = true.copy()
        drifted[2, 3] += self.drift_m * min(i / CLOSURE, 1.0)
        if self.start is None:
            self.start, self.first = np.linalg.inv(drifted), i
        odom = self.start @ drifted
        if self.first < FAILURE <= i:
            odom[0, 3] += self.failure_m                # a failure moves the odometry, and SLAM follows it
        if self.first == 0 and i >= CLOSURE:
            return odom, self.start @ true, [t_ns(CLOSURE)]
        return odom, odom.copy(), []


class SlamPoseOnly:
    """The (pose, loop closure count) interface MapState gets from kinect_map_node.CuvslamTracker."""

    def __init__(self, sim):
        self.sim = sim

    def track(self, t, rgb, depth):
        _, slam, closures = self.sim.track(t, rgb, depth)
        return slam, len(closures)


def header(i):
    return {"n": i, "t_ns": t_ns(i), "K": K, "accel": [0.0, 9.81, 0.0], "people": []}


def walk_plain(drift_m):
    m = MapState(lambda K: SlamPoseOnly(SimTracker(drift_m)))
    for i in range(len(Z)):
        m.on_frame(header(i), RGB, DEPTH)
    return m


def walk(guard_on, drift_m, failure_m=0.0, max_jump_m=1.0):
    r = PoseReplay(lambda K: SimTracker(drift_m, failure_m), max_jump_m, guard_on)
    for i in range(len(Z)):
        r.feed(header(i), RGB, DEPTH, file=i + 1)
    return r


def end_error(m):
    """The walk ends where it began, so the distance of the last path point from the origin is the error."""
    return float(np.hypot(*m.path[-1]))


def fired(r):
    return [i for i, row in enumerate(r.rows) if row["guard_fired"]]


def test_slam_pose_guard_rejects_the_closure_and_keeps_the_drift():
    for drift in (1.3, 1.5):
        m = walk_plain(drift)
        assert m.st["jumps"] == 1 and m.st["restarts"] == 1
        # the drift at the last accepted frame, plus the two steps lost while the tracker is replaced
        expected = drift * (CLOSURE - 1) / CLOSURE + 2 * STEP_M                 # 1.43 m and 1.63 m
        assert abs(end_error(m) - expected) < 1e-6, end_error(m)


def test_slam_pose_guard_accepts_a_closure_below_the_limit():
    for drift in (0.5, 1.0):
        m = walk_plain(drift)
        assert m.st["jumps"] == 0 and end_error(m) < 0.01


def test_replay_guard_on_slam_gives_the_same_path_as_mapstate():
    for drift in (1.0, 1.3, 1.5):
        assert walk("slam", drift).map.path == walk_plain(drift).path


def test_odometry_guard_accepts_the_closure_and_removes_the_drift():
    for drift in (1.3, 1.5):
        r = walk("odometry", drift)
        assert fired(r) == [] and r.trackers == 1 and r.map.st["lost"] == 0
        assert end_error(r.map) < 0.01, end_error(r.map)


def test_tracking_failure_is_rejected_by_both_guards():
    for guard_on in ("slam", "odometry"):
        r = walk(guard_on, drift_m=0.0, failure_m=4.0)
        assert fired(r) == [FAILURE] and r.trackers == 2
        assert r.rows[FAILURE]["state"] == "lost" and r.map.path[FAILURE] is None
        assert abs(end_error(r.map) - 2 * STEP_M) < 0.01            # only the two steps of the restart
        assert max(abs(p[1]) for p in r.map.path if p) < 0.01       # the 4 m sideways never reaches the path


def test_tracking_failure_reaches_the_path_without_a_guard():
    r = walk("odometry", drift_m=0.0, failure_m=4.0, max_jump_m=float("inf"))
    assert fired(r) == [] and max(abs(p[1]) for p in r.map.path) > 3.9


def test_log_tells_a_closure_from_a_tracking_failure():
    row = walk("slam", 1.3).rows[CLOSURE]
    assert row["guard_fired"] and row["loop_closures"] == 1
    assert row["odom_step_m"] < 0.1 < row["limit_m"] < row["slam_step_m"]
    row = walk("slam", 0.0, failure_m=4.0).rows[FAILURE]
    assert row["guard_fired"] and row["loop_closures"] == 0
    assert row["odom_step_m"] > row["limit_m"] and row["slam_step_m"] > row["limit_m"]
    assert any("only SLAM jumped, guard fired" in s for s in report(walk("slam", 1.3)))
    assert any("only SLAM jumped, guard did not fire" in s for s in report(walk("odometry", 1.3)))
    assert any("both jumped, guard fired" in s for s in report(walk("odometry", 0.0, failure_m=4.0)))


def test_max_jump_is_set_at_run_time_and_does_not_leak():
    before = kinect_map_state.MAX_JUMP_M
    assert fired(walk("slam", 1.3, max_jump_m=2.0)) == []
    assert fired(walk("slam", 1.0, max_jump_m=0.5)) == [CLOSURE]
    assert fired(walk("odometry", 0.0, failure_m=4.0, max_jump_m=5.0)) == []
    assert kinect_map_state.MAX_JUMP_M == before


def test_cuvslam_adapter_returns_both_poses_and_closure_times():
    sys.modules.setdefault("cv2", types.ModuleType("cv2"))         # imported by the node, not used here
    import kinect_map_node
    ns = types.SimpleNamespace

    def cu_pose(x):
        return ns(rotation=[0, 0, 0, 1], translation=[x, 0, 0])
    tracked = ns(world_from_rig=ns(pose=cu_pose(2)))
    results = [(tracked, cu_pose(1)), (tracked, None), (ns(world_from_rig=None), None)]
    cu = ns(track=lambda *a, **k: results.pop(0), slam=ns(get_loop_closure_poses=lambda: [ns(timestamp_ns=7)]))
    real = kinect_map_node.CuvslamTracker
    kinect_map_node.CuvslamTracker = lambda K: ns(trk=cu)
    try:
        poses = kinect_replay_poses.CuvslamPoses(K)
    finally:
        kinect_map_node.CuvslamTracker = real
    odom, slam, closures = poses.track(100, RGB, DEPTH)
    assert odom[0, 3] == 2 and slam[0, 3] == 1 and closures == [7]
    cu.slam = None                                                 # closures unavailable: None, not an empty list
    odom, slam, closures = poses.track(200, RGB, DEPTH)
    assert odom[0, 3] == 2 and slam is None and closures is None
    assert poses.track(300, RGB, DEPTH)[:2] == (None, None)


def test_quaternion_order_and_sign():
    s = np.sqrt(0.5)
    assert np.allclose(quat(np.eye(3)), [0, 0, 0, 1])
    assert np.allclose(quat([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), [s, 0, 0, s])       # +90 deg about x
    assert np.allclose(quat([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]), [0, s, 0, s])       # +90 deg about y
    assert np.allclose(quat([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]), [0, 0, -s, s])      # -90 deg about z


def test_recorded_walk_to_csv_and_tum():
    real_load = kinect_replay_poses.load_frame
    kinect_replay_poses.load_frame = lambda walk, n: None if n == 5 else (RGB, DEPTH)    # one unreadable frame
    try:
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "frames.jsonl"), "w") as fh:
                for i in list(range(len(Z))) + [len(Z) - 1]:                             # last frame sent twice
                    fh.write(json.dumps({"file": i + 1, "header": header(i), "state": {}}) + "\n")
            r, missing = run(d, 1.0, "slam", fast=True, poses_factory=lambda K: SimTracker(1.3))
            r.write(os.path.join(d, "out"))
            with open(os.path.join(d, "out.csv"), newline="") as fh:
                rows = list(csv.DictReader(fh))
            with open(os.path.join(d, "out.tum")) as fh:
                tum = [line.split() for line in fh]
    finally:
        kinect_replay_poses.load_frame = real_load
    assert missing == 1 and len(rows) == len(Z)                    # - the unreadable one + the repeated one
    assert rows[-1]["state"] == "skipped" and rows[-1]["final_x"] == "" and rows[-1]["odom_x"] == ""
    jump = [row for row in rows if row["guard_fired"] == "1"]
    assert [int(row["file"]) for row in jump] == [CLOSURE + 1]
    assert jump[0]["final_x"] == "" and float(jump[0]["slam_step_m"]) > float(jump[0]["limit_m"])
    tracked = [row for row in rows if row["state"] == "tracking"]
    assert len(tum) == len(tracked) == len(Z) - 2 and all(len(line) == 8 for line in tum)
    assert tum[0][0] == "0.100000000"
    # level camera: the floor's x is the optical z
    assert all(abs(float(line[3]) - float(row["final_x"])) < 1e-5 for line, row in zip(tum, tracked))


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
