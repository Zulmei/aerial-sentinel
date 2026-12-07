# Run: python3 tests/test_people_tracker.py   (plain asserts, numpy only; no camera, GPU or cuVSLAM)
import itertools
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kinect_people_tracker import PeopleTracker, TrackedMapState, hungarian  # noqa: E402

FRAME = 100000000      # 0.1 s in ns: the Nano delivers ~10 fps
K = [640, 480, 525.0, 525.0, 319.5, 239.5]
RGB = np.zeros((480, 640, 3), np.uint8)
DEPTH_OK = np.full((480, 640), 2000, np.uint16)
DEPTH_NONE = np.zeros((480, 640), np.uint16)


def feed(trk, frames, start=1):
    """One update per entry (a list of floor points) at 10 fps; returns the next frame number."""
    for k, points in enumerate(frames, start):
        trk.update(k * FRAME, points)
    return start + len(frames)


def ids(trk):
    return {p["id"]: p for p in trk.snapshot(trk.last_t)}


def map_state(poses=None):
    """TrackedMapState with a camera that stands still, or one that returns the given poses in turn (None = lost)."""
    poses = iter(poses) if poses is not None else itertools.repeat(np.eye(4))

    class Camera:
        def track(self, t_ns, rgb, depth):
            return next(poses), 0
    return TrackedMapState(lambda K: Camera())


def hdr(k, xyz=(0, 0, 2.0)):
    people = [{"box": [0, 0, 10, 10], "score": 0.9, "dist_m": xyz[2], "xyz_m": list(xyz)}] if xyz else []
    return {"n": k, "t_ns": k * FRAME, "K": K, "accel": [0.0, 9.81, 0.0], "people": people}


def test_person_standing_still_keeps_one_id():
    rng = np.random.RandomState(0)
    trk = PeopleTracker()
    feed(trk, [[(2 + rng.normal(0, 0.08), 1 + rng.normal(0, 0.08))] for _ in range(300)])
    assert trk.unique_count == 1 and list(ids(trk)) == [1]
    p = ids(trk)[1]
    assert abs(p["x"] - 2) < 0.15 and abs(p["y"] - 1) < 0.15 and p["state"] == "active"


def test_two_people_crossing_keep_their_ids():
    for seed in range(20):
        rng = np.random.RandomState(seed)
        trk = PeopleTracker()
        frames = []
        for k in range(60):                                   # walking towards each other, passing 0.3 m apart
            a, b = (-3 + 0.1 * k, 0.0), (3 - 0.1 * k, 0.3)
            pts = [tuple(np.add(p, rng.normal(0, 0.05, 2))) for p in (a, b)]
            frames.append(pts if rng.rand() < 0.5 else pts[::-1])   # the detector's order means nothing
        n = feed(trk, frames[:10])
        id_a = min(ids(trk).values(), key=lambda p: p["x"])["id"]
        id_b = max(ids(trk).values(), key=lambda p: p["x"])["id"]
        feed(trk, frames[10:], n)
        now = ids(trk)
        assert trk.unique_count == 2, seed
        assert now[id_a]["x"] > 2 and now[id_b]["x"] < -2, seed


def test_crossing_with_one_person_hidden_keeps_ids():
    trk = PeopleTracker()
    frames = []
    for k in range(60):
        a, b = (-3 + 0.1 * k, 0.0), (3 - 0.1 * k, 0.3)
        frames.append([a] if 28 <= k <= 32 else [a, b])       # b is behind a for 0.5 s
    feed(trk, frames)
    now = ids(trk)
    assert trk.unique_count == 2 and sorted(now) == [1, 2]
    assert now[1]["x"] > 2 and now[2]["x"] < -2


def test_person_back_within_reattach_time_keeps_id():
    trk = PeopleTracker()
    n = feed(trk, [[(2 + 0.1 * k, 0.0)] for k in range(20)])          # walks out of view at 1 m/s, last seen at 3.9
    n = feed(trk, [[]] * 200, n)                                       # 20 s unseen
    assert ids(trk)[1]["state"] == "lost"
    feed(trk, [[(4.0 - 0.1 * k, 0.1)] for k in range(20)], n)
    p = ids(trk)
    assert trk.unique_count == 1 and list(p) == [1]
    assert p[1]["state"] == "active" and abs(p[1]["x"] - 2.1) < 0.2


def test_person_back_after_reattach_time_gets_new_id():
    trk = PeopleTracker()
    n = feed(trk, [[(2.0, 0.0)]] * 10)
    n = feed(trk, [[]] * 310, n)                                       # 31 s unseen
    assert ids(trk) == {}
    feed(trk, [[(2.0, 0.0)]] * 10, n)
    assert list(ids(trk)) == [2] and trk.unique_count == 2


def test_track_is_lost_after_two_seconds_unseen():
    trk = PeopleTracker()
    n = feed(trk, [[(2.0, 0.0)]] * 10)
    n = feed(trk, [[]] * 20, n)
    assert ids(trk)[1]["state"] == "active"                            # exactly 2.0 s
    feed(trk, [[]], n)
    assert ids(trk)[1]["state"] == "lost" and trk.unique_count == 1


def test_single_false_detection_never_becomes_a_person():
    trk = PeopleTracker()
    feed(trk, [[(2.0, 0.0)] + ([(-1.0, 3.0)] if k == 20 else []) for k in range(100)])
    assert trk.unique_count == 1 and list(ids(trk)) == [1]
    assert len(trk.tracks) == 1                                        # the false one is forgotten, not just hidden


def test_birth_needs_three_hits_in_five_frames():
    P, none = [(2.0, 0.0)], []
    for frames, people in (([P, P], 0), ([P, none, P, none, P], 1), ([P, none, none, P, none, P], 0)):
        trk = PeopleTracker()
        feed(trk, frames)
        assert trk.unique_count == people, frames


def test_new_person_outside_the_gate_gets_own_id():
    for offset, people in ((0.6, 1), (0.8, 2)):
        trk = PeopleTracker()
        n = feed(trk, [[(2.0, 0.0)]] * 20)
        feed(trk, [[(2.0 + offset, 0.0)]] * 5, n)
        assert trk.unique_count == people, offset


def test_skipped_frames_do_not_create_duplicates():
    m = map_state()
    m.on_frame(hdr(1), RGB, DEPTH_OK)
    m.on_frame(hdr(2), RGB, DEPTH_OK)
    for k in (2, 2, 1, 2):                                             # repeated and old frames: MapState skips them
        m.on_frame(hdr(k), RGB, DEPTH_OK)
    s = m.snapshot()
    assert s["skipped"] == 4 and s["unique_count"] == 0 and s["tracks"] == []   # 2 real sightings, not 6
    assert len(m.people.tracks) == 1 and m.people.tracks[0].hits == 2
    m.on_frame(hdr(3), RGB, DEPTH_OK)
    s = m.snapshot()
    assert s["unique_count"] == 1 and len(s["tracks"]) == 1 and s["tracks"][0]["hits"] == 3


def test_frames_without_camera_pose_are_not_misses():
    m = map_state([np.eye(4), np.eye(4), None, np.eye(4)])
    m.on_frame(hdr(1), RGB, DEPTH_OK)
    m.on_frame(hdr(2), RGB, DEPTH_OK)
    m.on_frame(hdr(3), RGB, DEPTH_OK)                                  # SLAM lost
    for k in range(4, 10):
        m.on_frame(hdr(k), RGB, DEPTH_NONE)                            # no depth view
    m.on_frame(hdr(10), RGB, DEPTH_OK)
    s = m.snapshot()
    assert s["unplaced"] == 7 and s["unique_count"] == 1 and s["tracks"][0]["hits"] == 3


def test_standing_person_keeps_id_while_camera_walks():
    poses = []
    for k in range(50):
        T = np.eye(4)
        T[2, 3] = 0.05 * k
        poses.append(T)
    m = map_state(poses)
    for k in range(50):
        m.on_frame(hdr(k + 1, (0.5, 0.0, 4.0 - 0.05 * k)), RGB, DEPTH_OK)   # the camera walks up to them
    s = m.snapshot()
    assert s["unique_count"] == 1 and len(s["tracks"]) == 1
    p = s["tracks"][0]
    assert abs(p["x"] - 4) < 1e-6 and abs(p["y"] + 0.5) < 1e-6        # right of the camera = floor -y


def test_snapshot_keeps_mapstate_fields_and_reset_clears_people():
    m = map_state()
    assert m.snapshot()["tracks"] == [] and m.snapshot()["unique_count"] == 0
    for k in range(1, 6):
        m.on_frame(hdr(k), RGB, DEPTH_OK)
    s = json.loads(json.dumps(m.snapshot()))                           # /events sends it as JSON
    assert s["unique_count"] == 1 and s["tracks"][0]["id"] == 1
    assert s["state"] == "tracking" and len(s["dots"]) == 5 and len(s["path"]) == 5
    m.reset()
    s = m.snapshot()
    assert s["tracks"] == [] and s["unique_count"] == 0 and s["dots"] == []


def test_hungarian_matches_brute_force():
    rng = np.random.RandomState(1)
    for _ in range(200):
        n, m = rng.randint(1, 6, 2)
        cost = rng.rand(n, m)
        cost[rng.rand(n, m) < 0.3] = 1e6                               # pairs outside the gate
        pairs = hungarian(cost)
        assert len(pairs) == min(n, m) == len({r for r, _ in pairs}) == len({c for _, c in pairs})
        c = cost if n <= m else cost.T
        best = min(sum(c[i, j] for i, j in enumerate(p)) for p in itertools.permutations(range(c.shape[1]), c.shape[0]))
        assert abs(sum(cost[r, k] for r, k in pairs) - best) < 1e-6


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
