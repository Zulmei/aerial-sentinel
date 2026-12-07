# Run: python3 tests/test_eval_mono_camera_source.py   (numpy + Pillow; the video test also needs OpenCV, else skipped)
import io
import os
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import run_tests                                        # noqa: E402
from kinect_link import unpack_frame                                        # noqa: E402
from kinect_map_state import MapState                                       # noqa: E402
from mono_camera_source import frames, to_message                          # noqa: E402


def flat_2m(rgb):
    return np.full(rgb.shape[:2], 2.0, np.float32)


def write_images(folder, names, size=(640, 480)):
    for i, n in enumerate(names):
        Image.fromarray(np.full((size[1], size[0], 3), 10 * (i + 1), np.uint8)).save(os.path.join(folder, n))


def test_folder_gives_kinect_style_frames_in_number_order():
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["f1.png", "f2.png", "f10.png"])
        out = list(frames(d, flat_2m, 525.0, fps=10))
    assert [int(rgb[0, 0, 0]) for _, rgb, _ in out] == [10, 20, 30]
    header, rgb, depth = out[0]
    assert header["K"] == [640, 480, 525.0, 525.0, 319.5, 239.5] and header["accel"] is None and header["people"] == []
    assert rgb.shape == (480, 640, 3) and rgb.dtype == np.uint8
    assert depth.dtype == np.uint16 and depth.shape == (480, 640) and (depth == 2000).all()
    assert [h["t_ns"] for h, _, _ in out] == [0, 100000000, 200000000] and [h["n"] for h, _, _ in out] == [1, 2, 3]


def test_wide_images_are_scaled_to_640_with_their_focal_length():
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["a.png"], (1280, 720))
        header, rgb, depth = next(frames(d, flat_2m, 1000.0))
    assert rgb.shape == (360, 640, 3) and depth.shape == (360, 640)
    assert header["K"] == [640, 360, 500.0, 500.0, 319.5, 179.5]


def test_detected_people_get_predicted_distances():
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["a.png"])
        header = next(frames(d, flat_2m, 525.0, detect=lambda rgb: [(270, 100, 370, 400, 0.8)]))[0]
    p = header["people"][0]
    assert p["score"] == 0.8 and p["dist_m"] == 2.0 and p["xyz_m"][2] == 2.0


def test_every_and_max_frames_thin_out_the_source_and_keep_its_timing():
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["%d.png" % i for i in range(9)])
        out = list(frames(d, flat_2m, 525.0, fps=30, every=3, max_frames=2))
    assert [h["t_ns"] for h, _, _ in out] == [0, 100000000]


def test_packed_message_is_what_the_map_node_unpacks():
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["a.png"])
        header, rgb, depth = next(frames(d, flat_2m, 525.0))
    h, jpeg, png = unpack_frame(to_message(header, rgb, depth))
    assert h["K"] == header["K"] and h["t_ns"] == header["t_ns"]
    assert np.array(Image.open(io.BytesIO(jpeg))).shape == (480, 640, 3)
    assert (np.array(Image.open(io.BytesIO(png))).astype(int) == depth).all()


def test_map_accepts_frames_from_a_folder():
    class Still:
        def __init__(self, K):
            pass

        def track(self, t_ns, rgb, depth):
            return np.eye(4), 0
    m = MapState(Still)
    with tempfile.TemporaryDirectory() as d:
        write_images(d, ["1.png", "2.png"])
        for f in frames(d, flat_2m, 525.0, detect=lambda rgb: [(270, 100, 370, 400, 0.8)]):
            m.on_frame(*f)
    s = m.snapshot()
    assert s["state"] == "tracking" and s["frames"] == 2 and len(s["dots"]) == 2


def test_video_file_is_timed_by_its_frame_rate():
    try:
        import cv2
    except ImportError:
        raise unittest.SkipTest("OpenCV not installed")
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "v.avi")
        w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 20.0, (640, 480))
        assert w.isOpened()
        for i in range(4):
            w.write(np.full((480, 640, 3), (0, 0, 200), np.uint8))       # red in OpenCV's BGR
        w.release()
        out = list(frames(path, flat_2m, 525.0))
    assert [h["t_ns"] for h, _, _ in out] == [0, 50000000, 100000000, 150000000]
    r, g, b = out[0][1][240, 320].astype(int)
    assert r > 150 and g < 60 and b < 60


if __name__ == "__main__":
    run_tests(globals())
