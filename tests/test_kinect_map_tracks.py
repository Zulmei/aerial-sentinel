# Run: python3 tests/test_kinect_map_tracks.py   (plain asserts, numpy only; no camera, GPU or cuVSLAM)
# The test that reads a walk from disk also needs OpenCV and is skipped without it.
import json
import os
import sys
import tempfile
import threading
import types
import urllib.error
import urllib.request

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
try:
    import cv2
except ImportError:
    cv2 = None
    sys.modules["cv2"] = types.ModuleType("cv2")      # kinect_map_node imports it, but uses it only on images
import kinect_map_node  # noqa: E402
import kinect_map_tracks  # noqa: E402
from kinect_people_tracker import TrackedMapState  # noqa: E402

FRAME = 100000000      # 0.1 s in ns
K = [640, 480, 525.0, 525.0, 319.5, 239.5]
RGB = np.zeros((480, 640, 3), np.uint8)
DEPTH_OK = np.full((480, 640), 2000, np.uint16)
DEPTH_NONE = np.zeros((480, 640), np.uint16)
kinect_map_node.MapState = TrackedMapState             # what main() does
kinect_map_node.HTTP_PORT = 0                          # any free port


def hdr(k, people):
    return {"n": k, "t_ns": k * FRAME, "K": K, "accel": [0.0, 9.81, 0.0],
            "people": [{"box": [0, 0, 10, 10], "score": 0.9, "dist_m": p[2], "xyz_m": list(p)} for p in people]}


class StandingCamera:
    def __init__(self, K):
        pass

    def track(self, t_ns, rgb, depth):
        return np.eye(4), 0


def serve(node):
    srv = kinect_map_tracks.make_http(node)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, "http://127.0.0.1:%d" % srv.server_address[1]


def first_event(url):
    with urllib.request.urlopen(url + "/events", timeout=5) as r:
        return json.loads(r.readline()[len(b"data: "):])


def node_with_two_people():
    node = kinect_map_node.Node()
    node.map = TrackedMapState(StandingCamera)
    for k in range(1, 6):
        node.map.on_frame(hdr(k, [(1.0, 0, 3.0), (-1.0, 0, 3.0)]), RGB, DEPTH_OK)
    return node


def recorded_walk():
    """A live run of a walking camera that loses SLAM once, and its recording: (live map, [(entry, jpeg, depth)])."""
    poses = []
    for k in range(40):
        T = np.eye(4)
        T[2, 3] = 0.05 * k
        poses.append(None if k == 20 else T)

    class Camera:
        def __init__(self, K):
            pass

        def track(self, t_ns, rgb, depth):
            return poses.pop(0), 0
    live, frames = TrackedMapState(Camera), []
    for k in range(1, 46):
        depth = DEPTH_NONE if 10 <= k < 15 else DEPTH_OK          # 5 frames with the camera covered
        h = hdr(k, [(0.5, 0.0, 5.0 - 0.05 * k), (-1.0, 0.0, 6.0 - 0.05 * k)])
        live.on_frame(h, RGB, depth)
        snap = {key: live.snapshot()[key] for key in ("state", "cam", "level")}
        snap["T_world"] = live.last_W.tolist() if live.last_W is not None else None
        frames.append((json.loads(json.dumps({"file": k, "header": h, "state": snap})), b"jpeg", depth))
    assert live.snapshot()["lost"] == 1 and live.snapshot()["restarts"] == 1 and not poses
    return live, frames


def assert_same_map(a, b):
    a, b = a.snapshot(), b.snapshot()
    assert a["unique_count"] == b["unique_count"] == 2
    assert [p["id"] for p in a["tracks"]] == [p["id"] for p in b["tracks"]]
    for p, q in zip(a["tracks"], b["tracks"]):
        assert p["hits"] == q["hits"] and abs(p["x"] - q["x"]) < 1e-9 and abs(p["y"] - q["y"]) < 1e-9
    assert len(a["path"]) == len(b["path"])
    for p, q in zip(a["path"], b["path"]):
        assert (p is None and q is None) or np.allclose(p, q)


def test_start_script_serves_the_tracks_page_not_the_dots_page():
    srv, url = serve(node_with_two_people())
    page = urllib.request.urlopen(url + "/", timeout=5).read()
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    assert page == open(os.path.join(here, "kinect_map_tracks.html"), "rb").read()
    assert page != open(os.path.join(here, "kinect_map.html"), "rb").read()
    srv.shutdown()


def test_events_carry_one_track_per_person_and_the_unique_count():
    srv, url = serve(node_with_two_people())
    s = first_event(url)
    assert s["unique_count"] == 2 and sorted(p["id"] for p in s["tracks"]) == [1, 2]
    assert len(s["dots"]) == 10 and "link" in s                       # the original fields are still there
    srv.shutdown()


def test_unknown_address_is_still_404():
    srv, url = serve(node_with_two_people())
    try:
        urllib.request.urlopen(url + "/nothing", timeout=5)
        assert False, "expected 404"
    except urllib.error.HTTPError as e:
        assert e.code == 404
    srv.shutdown()


def test_page_uses_only_fields_the_node_sends():
    srv, url = serve(node_with_two_people())
    s = first_event(url)
    page = urllib.request.urlopen(url + "/", timeout=5).read().decode()
    for field in ("path", "cam", "tracks", "unique_count", "state", "fps_in", "slam_ms", "people_now", "dots",
                  "unplaced", "lost", "restarts", "loop_closures", "level", "link"):
        assert field in s and ("s." + field in page or "S." + field in page), field
    for field in ("id", "x", "y", "state", "unseen_s"):
        assert field in s["tracks"][0] and "p." + field in page, field
    srv.shutdown()


def test_start_script_builds_the_node_with_the_chosen_tracker_parameters():
    saved = kinect_map_node.MapState, kinect_map_node.make_http, kinect_map_node.main, sys.argv
    made = []
    try:
        kinect_map_node.main = lambda: made.append((kinect_map_node.Node(), kinect_map_node.make_http))
        sys.argv = ["kinect_map_tracks.py", "--gate-m", "0.4", "--birth-hits", "4"]
        kinect_map_tracks.main()
    finally:
        kinect_map_node.MapState, kinect_map_node.make_http, kinect_map_node.main, sys.argv = saved
    node, make_http = made[0]
    people = node.map.people
    assert isinstance(node.map, TrackedMapState) and make_http is kinect_map_tracks.make_http
    assert people.gate_m == 0.4 and people.birth_hits == 4 and people.birth_window == 5 and people.lost_ns == 2 * 10 ** 9


def test_replay_gives_the_same_people_and_path_as_the_live_run():
    live, frames = recorded_walk()
    node = kinect_map_tracks.ReplayNode()
    assert kinect_map_tracks.replay(node, frames, speed=0) == 2
    assert_same_map(live, node.map)
    assert node.latest_jpeg == b"jpeg" and node.latest_header["n"] == 45


def test_new_map_during_a_replay_clears_people_and_records_nothing():
    _, frames = recorded_walk()
    node = kinect_map_tracks.ReplayNode()
    kinect_map_tracks.replay(node, frames, speed=0)
    srv, url = serve(node)
    urllib.request.urlopen(urllib.request.Request(url + "/reset", method="POST"), timeout=5)
    s = first_event(url)
    assert s["unique_count"] == 0 and s["tracks"] == [] and node.rec.q.empty() and node.rec.dir is None
    srv.shutdown()


def test_replay_reads_a_walk_folder_and_skips_frames_without_images():
    if cv2 is None:
        return "skipped, needs OpenCV"
    live, frames = recorded_walk()
    with tempfile.TemporaryDirectory() as walk:
        os.makedirs(os.path.join(walk, "rgb"))
        os.makedirs(os.path.join(walk, "depth"))
        with open(os.path.join(walk, "frames.jsonl"), "w") as f:
            for rec, jpeg, depth in frames:
                f.write(json.dumps(rec) + "\n")
                open(os.path.join(walk, "rgb", "%06d.jpg" % rec["file"]), "wb").write(jpeg)
                cv2.imwrite(os.path.join(walk, "depth", "%06d.png" % rec["file"]), depth)
            f.write(json.dumps(dict(frames[-1][0], file=999)) + "\n")     # an entry whose images were not saved
        node = kinect_map_tracks.ReplayNode()
        read = list(kinect_map_tracks.read_walk(walk))
        assert len(read) == 45
        kinect_map_tracks.replay(node, read, speed=0)
        assert_same_map(live, node.map)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            print(fn() or "ok", name)
