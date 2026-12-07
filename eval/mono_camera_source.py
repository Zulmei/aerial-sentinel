# mono_camera_source.py -- turns one ordinary camera into the Kinect map's frames: colour from a camera index, a video
# file or a folder of images, depth predicted from each image. Yields (header, rgb uint8 HxWx3, depth uint16 mm), the
# input of MapState.on_frame; to_message() packs the same frame as the bytes the Nano sends to kinect_map_node.py.
#   python eval/mono_camera_source.py <0 | video.mp4 | image folder> --fx <pixels> --out <folder> [--every 3]
# Runs the map offline over the source and writes traj_mono.txt (TUM format) and summary_mono.json.
# fx is the focal length in pixels at the source's own resolution, from a calibration. A wrong fx bends the map.
# There is no accelerometer, so MapState levels the map from the floor in the predicted depth. People appear only if a
# detector is passed to frames() (rgb -> [(x0, y0, x1, y1, score), ...]); the command line has none.
import argparse
import io
import json
import os
import re
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
from depth_predictor import to_mm                                                     # noqa: E402
from kinect_link import pack_frame                                                      # noqa: E402
from pseudo_rgbd_replay import gpu_name, run_map, save_tum, summarize, with_predicted_people   # noqa: E402
from walk_reader import load_rgb                                                        # noqa: E402

IMAGE_EXT = (".jpg", ".jpeg", ".png", ".bmp")
WIDTH = 640                     # images are scaled to the Kinect's width, keeping their shape


def folder_images(path, fps):
    names = [n for n in os.listdir(path) if n.lower().endswith(IMAGE_EXT)]
    names.sort(key=lambda n: [int(s) if s.isdigit() else s for s in re.split(r"(\d+)", n)])
    if not names:
        raise ValueError("no images in %s" % path)
    for i, n in enumerate(names):
        yield int(round(i * 1e9 / fps)), load_rgb(os.path.join(path, n))


def capture_images(source, fps):
    """Video file (timed by its frame rate; fps replaces it when given) or camera index (timed by the clock)."""
    import cv2
    live = source.isdigit()
    cap = cv2.VideoCapture(int(source) if live else source)
    try:
        if not cap.isOpened():
            raise IOError("cannot open camera or video %s" % source)
        rate = fps or cap.get(cv2.CAP_PROP_FPS)
        if not live and not rate > 0:
            raise ValueError("%s has no frame rate, pass --fps" % source)
        i = 0
        while True:
            ok, bgr = cap.read()
            if not ok:
                return
            yield time.time_ns() if live else int(round(i * 1e9 / rate)), cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            i += 1
    finally:
        cap.release()


def images(source, fps=None):
    """(t_ns, rgb) from a camera index, a video file or a folder of images (10 fps unless given)."""
    source = str(source)
    if os.path.isdir(source):
        return folder_images(source, fps or 10.0)
    return capture_images(source, fps)


def frames(source, predict, fx, fps=None, every=1, max_frames=None, detect=None):
    n = 0
    for i, (t_ns, rgb) in enumerate(images(source, fps)):
        if max_frames is not None and n >= max_frames:
            return
        if i % every:
            continue
        w0 = rgb.shape[1]
        if w0 != WIDTH:
            rgb = np.array(Image.fromarray(rgb).resize((WIDTH, int(round(rgb.shape[0] * WIDTH / w0))), Image.BILINEAR))
        h, f = rgb.shape[0], fx * WIDTH / float(w0)
        depth_m = predict(rgb)
        n += 1
        header = {"n": n, "t_ns": t_ns, "K": [WIDTH, h, f, f, (WIDTH - 1) / 2.0, (h - 1) / 2.0], "det_fps": 0.0,
                  "accel": None, "people": [{"box": [round(float(v), 1) for v in b[:4]], "score": round(float(b[4]), 3)}
                                            for b in (detect(rgb) if detect else [])]}
        yield with_predicted_people(header, depth_m), rgb, to_mm(depth_m)


def to_message(header, rgb, depth_mm):
    """The frame as one kinect_link message body (header JSON + JPEG + 16-bit PNG)."""
    j, p = io.BytesIO(), io.BytesIO()
    Image.fromarray(rgb).save(j, "JPEG", quality=90)
    Image.fromarray(depth_mm).save(p, "PNG", compress_level=1)
    return pack_frame(header, j.getvalue(), p.getvalue())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="camera index, video file or folder of images")
    ap.add_argument("--fx", type=float, required=True, help="focal length in pixels at the source's resolution")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, help="frame rate of a folder (default 10) or a video (default: from the file)")
    ap.add_argument("--every", type=int, default=1, help="use every Nth image (3 for a 30 fps video)")
    ap.add_argument("--max-frames", type=int, help="stop after this many frames (needed to end a live camera)")
    a = ap.parse_args()
    from depth_predictor import DepthPredictor
    from kinect_map_node import CuvslamTracker
    predict = DepthPredictor()
    m, traj = run_map(frames(a.source, predict, a.fx, a.fps, a.every, a.max_frames), CuvslamTracker)
    os.makedirs(a.out, exist_ok=True)
    save_tum(os.path.join(a.out, "traj_mono.txt"), traj)
    s = summarize(m, traj)
    with open(os.path.join(a.out, "summary_mono.json"), "w") as f:
        json.dump(dict(predict.info, slam_hardware=gpu_name(), fx=a.fx, **s), f, indent=1)
    print(json.dumps(s))


if __name__ == "__main__":
    main()
