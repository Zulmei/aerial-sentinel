# Run: python3 tests/test_eval_fake_walk.py   (numpy + Pillow + the TUM sequence, see eval_helpers.tum_sequence; no GPU)
# Builds the 30-frame fake walk and runs every eval step on it with the recorded depth standing in for the depth model
# and the recorded poses standing in for cuVSLAM, so every result is known in advance.
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import run_tests, tum_sequence                                                   # noqa: E402
import mono_distance                                                                                # noqa: E402
from make_fake_walk import make_walk                                                                 # noqa: E402
from mono_camera_source import frames                                                                # noqa: E402
from pseudo_rgbd_replay import recorded_trajectory, run_map, walk_inputs                            # noqa: E402
from walk_reader import read_walk                                                                    # noqa: E402


class BuiltWalk:
    """The fake walk, built once for this file."""
    tmp = None

    @classmethod
    def path(cls):
        if cls.tmp is None:
            seq = tum_sequence()
            cls.tmp = tempfile.TemporaryDirectory()
            make_walk(seq, os.path.join(cls.tmp.name, "walk"))
        return os.path.join(cls.tmp.name, "walk")


class RecordedDepth:
    """Stands in for the depth model: returns the walk's own depth, in metres, in the order the frames are read."""

    def __init__(self, frames_):
        self.depths = iter([f.depth_mm / 1000.0 for f in frames_])

    def __call__(self, rgb):
        return next(self.depths)


def recorded_pose_tracker(walk):
    poses = dict(recorded_trajectory(walk))

    class Tracker:
        def __init__(self, K):
            pass

        def track(self, t_ns, rgb, depth):
            return (np.array(poses[t_ns]) if t_ns in poses else np.eye(4)), 0
    return Tracker


def test_fake_walk_has_30_frames_of_which_27_are_tracking():
    everything = list(read_walk(BuiltWalk.path(), tracking_only=False))
    tracking = list(read_walk(BuiltWalk.path()))
    assert len(everything) == 30 and len(tracking) == 27
    assert [f.n for f in everything if f.n not in {g.n for g in tracking}] == [1, 2, 15]
    t = [f.t_ns for f in everything]
    assert all(0.08 < (b - a) / 1e9 < 0.13 for a, b in zip(t, t[1:]))
    assert all(f.rgb.shape == (480, 640, 3) and f.depth_mm.shape == (480, 640) for f in everything)


def test_fake_walk_depth_is_tum_depth_in_millimetres():
    from PIL import Image
    from make_fake_walk import FIRST, nearest, read_list
    seq = tum_sequence()
    f = next(read_walk(BuiltWalk.path(), tracking_only=False))
    t = read_list(os.path.join(seq, "rgb.txt"))[0][FIRST]
    times, names = read_list(os.path.join(seq, "depth.txt"))
    tum = np.array(Image.open(os.path.join(seq, names[nearest(times, t, 0.01, "depth")][0]))) / 5.0
    assert np.abs(f.depth_mm - tum).max() <= 0.5


def test_fake_walk_people_are_at_plausible_distances_in_front_of_the_background():
    people = [p for f in read_walk(BuiltWalk.path()) for p in f.header["people"]]
    d = np.array([p["dist_m"] for p in people if p["dist_m"] is not None])
    assert len(people) == 54 and len(d) >= 45
    assert 0.5 < d.min() and d.max() < 4.5


def test_fake_walk_starts_at_the_origin_and_gravity_points_down():
    f = next(read_walk(BuiltWalk.path()))
    assert np.allclose(f.state["T_world"], np.eye(4), atol=1e-9)
    assert f.header["accel"][1] > 8.0 and abs(np.linalg.norm(f.header["accel"]) - 9.81) < 0.01


def test_distance_eval_with_perfect_depth_has_small_errors_and_flags_cut_off_people():
    walk = BuiltWalk.path()
    with tempfile.TemporaryDirectory() as out:
        rows, table, _ = mono_distance.run(walk, out, RecordedDepth(read_walk(walk)))
    assert len(rows) == 54 and sum(bool(r["edge"]) for r in rows) > 27
    assert all("L" in r["edge"] for r in rows if r["person"] == 1)
    total = [r for r in table if (r["boxes"], r["method"], r["kinect_range_m"]) == ("all", "depth", "total")][0]
    assert total["median_abs_err_m"] < 0.1


def test_replay_with_perfect_depth_returns_the_recorded_trajectory():
    walk = BuiltWalk.path()
    every = list(read_walk(walk, tracking_only=False))
    m, traj = run_map(walk_inputs(every, RecordedDepth(every)), recorded_pose_tracker(walk), paced=False)
    got, want = dict(traj), dict(recorded_trajectory(walk))
    assert len(traj) == 30 and m.st["lost"] == 0
    assert all(np.allclose(got[t], want[t], atol=1e-6) for t in want)


def test_camera_source_reads_the_walk_images_as_a_folder():
    out = list(frames(os.path.join(BuiltWalk.path(), "rgb"), lambda rgb: np.full(rgb.shape[:2], 2.0), 535.4))
    assert len(out) == 30 and out[0][0]["K"][2] == 535.4


if __name__ == "__main__":
    run_tests(globals())
