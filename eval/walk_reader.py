# walk_reader.py -- reads a walk recorded by kinect_map_node.py (rgb/*.jpg, depth/*.png, frames.jsonl).
# Yields only the frames where the live map was tracking: in the others state.T_world and state.cam repeat the last
# good pose. Depth, dist_m and xyz_m are returned exactly as recorded: the Nano already applied the 1.026 depth
# correction, so nothing here or downstream may apply it again.
# Needs numpy and Pillow only.
import json
import os
import sys
from collections import namedtuple

import numpy as np
from PIL import Image

WalkFrame = namedtuple("WalkFrame", "n t_ns header state rgb depth_mm")   # rgb uint8 HxWx3, depth uint16 mm, 0 = none


def load_rgb(path):
    with Image.open(path) as im:
        return np.array(im.convert("RGB"))


def load_depth(path):
    with Image.open(path) as im:
        d = np.array(im)
    if d.ndim != 2 or d.dtype == np.uint8:
        raise ValueError("%s is not a 16-bit depth image" % path)
    return d.astype(np.uint16)


def read_records(walk):
    """The JSON records of frames.jsonl. A cut-off last line (recorder killed while writing) is ignored."""
    with open(os.path.join(walk, "frames.jsonl")) as f:
        lines = [s for s in f.read().split("\n") if s.strip()]
    for i, line in enumerate(lines):
        try:
            yield json.loads(line)
        except ValueError:
            if i != len(lines) - 1:
                raise
            print("walk_reader: last line of frames.jsonl is cut off, ignored", file=sys.stderr)


def read_walk(walk, tracking_only=True):
    """WalkFrame per recorded frame, in order. tracking_only=False also yields waiting / lost / no-depth frames,
    which a SLAM replay needs (it must see every image)."""
    for rec in read_records(walk):
        header, state = rec["header"], rec.get("state") or {}
        if tracking_only and state.get("state") != "tracking":
            continue
        n = rec.get("file", header["n"])          # older recordings: files named by the Nano's frame number
        rgb_path = os.path.join(walk, "rgb", "%06d.jpg" % n)
        depth_path = os.path.join(walk, "depth", "%06d.png" % n)
        if not (os.path.exists(rgb_path) and os.path.exists(depth_path)):
            print("walk_reader: images of frame %d missing, skipped" % n, file=sys.stderr)
            continue
        yield WalkFrame(n, header["t_ns"], header, state, load_rgb(rgb_path), load_depth(depth_path))
