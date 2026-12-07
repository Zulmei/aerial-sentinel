# Run: python3 tests/test_eval_pseudo_rgbd_replay.py   (numpy + Pillow; fake tracker and fake depth model, no GPU)
import math
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import person, record, run_tests, write_walk                                           # noqa: E402
from depth_predictor import to_mm                                                                        # noqa: E402
from make_fake_walk import pose_matrix                                                                     # noqa: E402
from pseudo_rgbd_replay import (quaternion, recorded_trajectory, run_map, save_tum,                       # noqa: E402
                                walk_inputs, with_predicted_people)
from walk_reader import read_walk                                                                          # noqa: E402


class StillTracker:
    """tracker_factory for MapState: the camera never moves; keeps the depth images it was given."""
    depths = []

    def __init__(self, K):
        pass

    def track(self, t_ns, rgb, depth):
        StillTracker.depths.append(depth)
        return np.eye(4), 0


def flat_3m(rgb):
    return np.full(rgb.shape[:2], 3.0, np.float32)


def test_predicted_depth_becomes_millimetres_without_the_kinect_correction():
    assert to_mm(np.array([[2.0, np.nan, -1.0, np.inf, 100.0]])).tolist() == [[2000, 0, 0, 0, 65535]]


def test_person_distance_and_point_come_from_the_predicted_depth():
    header = record(1, people=[person([270, 100, 370, 400], 2.0)])["header"]
    p = with_predicted_people(header, np.full((480, 640), 3.0, np.float32))["people"][0]
    assert p["dist_m"] == 3.0 and p["xyz_m"][2] == 3.0
    u, v = (295 + 345 - 1) / 2, (145 + 325 - 1) / 2
    assert np.allclose(p["xyz_m"][:2], [(u - 319.5) * 3 / 525, (v - 239.5) * 3 / 525], atol=1e-3)
    assert header["people"][0]["dist_m"] == 2.0               # the recorded header is not changed


def test_replay_gives_tracker_and_map_predicted_depth_only():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(i, people=[person([270, 100, 370, 400], 2.0)]) for i in (1, 2)], depth_mm=2000)
        StillTracker.depths = []
        m, traj = run_map(walk_inputs(read_walk(d, tracking_only=False), flat_3m), StillTracker, paced=False)
        assert [int(np.median(x)) for x in StillTracker.depths] == [3000, 3000]
        assert len(traj) == 2 and [round(q["dist_m"], 3) for q in m.snapshot()["dots"]] == [3.0, 3.0]
        assert abs(m.snapshot()["dots"][0]["x"] - 3.0) < 1e-6        # 3 m in front of the camera, not 2 m


def test_replay_without_a_model_uses_the_recorded_depth():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1, people=[person([270, 100, 370, 400], 2.0)])], depth_mm=2000)
        StillTracker.depths = []
        m, _ = run_map(walk_inputs(read_walk(d, tracking_only=False)), StillTracker, paced=False)
        assert (StillTracker.depths[0] == 2000).all() and m.snapshot()["dots"][0]["dist_m"] == 2.0


def test_trajectory_has_no_pose_for_lost_frames():
    class LosesSecond(StillTracker):
        n = 0

        def track(self, t_ns, rgb, depth):
            LosesSecond.n += 1
            return (None if LosesSecond.n == 2 else np.eye(4)), 0
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(i) for i in (1, 2, 3)])
        _, traj = run_map(walk_inputs(read_walk(d, tracking_only=False)), LosesSecond, paced=False)
        assert [t for t, _ in traj] == [100000000, 300000000]


def test_recorded_trajectory_leaves_out_frames_that_repeat_the_last_pose():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1, "waiting"), record(2), record(3, "lost"), record(4)])
        assert [t for t, _ in recorded_trajectory(d)] == [200000000, 400000000]


def test_quaternions_survive_a_round_trip_in_every_branch():
    for q in ([0, 0, 0, 1], [1, 0, 0, 0.1], [0, 1, 0.1, 0], [0.1, 0, 1, 0], [0.5, -0.5, 0.5, 0.5]):
        q = np.array(q, float) / np.linalg.norm(q)
        r = quaternion(pose_matrix(0, 0, 0, *q)[:3, :3])
        assert min(np.abs(r - q).max(), np.abs(r + q).max()) < 1e-9


def test_tum_file_keeps_nanosecond_timestamps_and_pose():
    T = pose_matrix(1, 2, 3, 0, 0, math.sin(0.2), math.cos(0.2))
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "t.txt")
        save_tum(p, [(1700000000000000001, T)])
        lines = open(p).read().split("\n")
    assert lines[0].startswith("#") and lines[1].split()[0] == "1700000000.000000001"
    assert np.allclose([float(v) for v in lines[1].split()[1:]], [1, 2, 3, 0, 0, math.sin(0.2), math.cos(0.2)], atol=1e-6)


if __name__ == "__main__":
    run_tests(globals())
