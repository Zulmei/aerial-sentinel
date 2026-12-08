# Run: python3 tests/test_kinect_people_tracks.py   (plain asserts, no numpy needed)
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kinect_people_tracks import PeopleTracks  # noqa: E402

S = 1000000000   # ns per second


def walk(tr, start, vel, secs, fps=10, t0=0):
    """Feed one person moving from start at vel (m/s) for secs; returns the last time stamp."""
    t = t0
    for i in range(int(secs * fps) + 1):
        t = t0 + int(i * S / fps)
        tr.update(t, [(start[0] + vel[0] * i / fps, start[1] + vel[1] * i / fps)])
    return t


def test_one_person_one_track():
    tr = PeopleTracks()
    t = walk(tr, (2, 0), (0, 0), 2)
    ps = tr.snapshot(t)
    assert len(ps) == 1 and ps[0]["live"] and abs(ps[0]["x"] - 2) < 0.01 and abs(ps[0]["y"]) < 0.01


def test_standing_still_is_not_moving():
    tr = PeopleTracks()
    t = 0
    for i in range(30):   # +-4 cm jitter, like the Kinect distance noise
        t = i * S // 10
        tr.update(t, [(2 + 0.04 * (-1) ** i, 0.03 * (-1) ** (i // 2))])
    assert tr.snapshot(t)[0]["moving"] is False


def test_walking_gives_direction():
    tr = PeopleTracks()
    t = walk(tr, (2, 0), (0, 0.8), 3)       # walking along +y (to the left on the map) at 0.8 m/s
    p = tr.snapshot(t)[0]
    assert p["moving"] is True
    assert abs(p["heading"] - math.pi / 2) < 0.2, p["heading"]
    assert 0.5 < p["speed"] < 1.1
    assert len(p["trail"]) >= 3


def test_two_people_keep_their_ids():
    tr = PeopleTracks()
    t = 0
    for i in range(20):
        t = i * S // 10
        a, b = (2, -1 + 0.05 * i), (3, 1.5)
        tr.update(t, [b, a] if i % 2 else [a, b])   # order from the detector changes
    ps = {p["id"]: p for p in tr.snapshot(t)}
    assert len(ps) == 2
    walker = [p for p in ps.values() if p["moving"]]
    assert len(walker) == 1 and abs(walker[0]["x"] - 2) < 0.1


def test_far_jump_is_a_new_person():
    tr = PeopleTracks()
    tr.update(0, [(2, 0)])
    tr.update(S // 10, [(5, 3)])
    assert len(tr.snapshot(S // 10)) == 2


def test_out_of_view_becomes_last_seen_then_disappears():
    tr = PeopleTracks()
    t = walk(tr, (2, 0), (0.5, 0), 2)
    p = tr.snapshot(t + 3 * S)[0]
    assert p["live"] is False and p["moving"] is False and p["age_s"] >= 3
    tr.update(t + 40 * S, [])
    assert tr.snapshot(t + 40 * S) == []


def test_comes_back_into_view_same_track():
    tr = PeopleTracks()
    t = walk(tr, (2, 0), (0, 0), 1)
    t2 = t + 4 * S                            # camera looked away for 4 s, person still there
    tr.update(t2, [(2.1, 0.1)])
    ps = tr.snapshot(t2)
    assert len(ps) == 1 and ps[0]["live"]


def test_reset_clears():
    tr = PeopleTracks()
    walk(tr, (2, 0), (0, 0), 1)
    tr.reset()
    assert tr.snapshot(S) == []


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
