# Run: python3 tests/test_eval_walk_reader.py   (numpy + Pillow)
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import person, record, run_tests, write_walk   # noqa: E402
from walk_reader import read_walk                                   # noqa: E402


def test_yields_only_tracking_frames():
    with tempfile.TemporaryDirectory() as d:
        states = ["waiting", "tracking", "lost", "no depth view", "tracking"]
        write_walk(d, [record(i + 1, s) for i, s in enumerate(states)])
        assert [f.n for f in read_walk(d)] == [2, 5]
        assert [f.n for f in read_walk(d, tracking_only=False)] == [1, 2, 3, 4, 5]


def test_depth_and_person_distance_are_returned_as_recorded():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1, people=[person([100, 100, 200, 400], 2.052)])], depth_mm=2052)
        f = next(read_walk(d))
        assert f.depth_mm.dtype == np.uint16 and (f.depth_mm == 2052).all()
        assert f.header["people"][0]["dist_m"] == 2.052
        assert f.rgb.shape == (480, 640, 3) and f.rgb.dtype == np.uint8


def test_old_recordings_without_file_number_use_the_header_number():
    with tempfile.TemporaryDirectory() as d:
        r = record(7)
        del r["file"]
        write_walk(d, [r])
        assert [f.n for f in read_walk(d)] == [7]


def test_file_number_wins_over_the_nano_counter():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1, nano_n=900)])
        assert [f.n for f in read_walk(d)] == [1]


def test_frame_with_a_missing_image_is_skipped():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1), record(2)])
        os.remove(os.path.join(d, "depth", "000001.png"))
        assert [f.n for f in read_walk(d)] == [2]


def test_cut_off_last_line_is_ignored():
    with tempfile.TemporaryDirectory() as d:
        write_walk(d, [record(1), record(2)])
        with open(os.path.join(d, "frames.jsonl"), "a") as f:
            f.write('{"file": 3, "header": {"n"')
        assert [f.n for f in read_walk(d)] == [1, 2]


if __name__ == "__main__":
    run_tests(globals())
