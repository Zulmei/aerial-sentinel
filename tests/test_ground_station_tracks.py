# Run: python3 tests/test_ground_station_tracks.py   (plain asserts, needs matplotlib; no window, camera or map node)
import http.server
import io
import json
import os
import socket
import sys
import threading

os.environ["MPLBACKEND"] = "Agg"
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ground_station"))
import matplotlib.pyplot as plt  # noqa: E402
import tracks_bridge  # noqa: E402
from minimap_tracks import TrackContacts, draw  # noqa: E402


def snap(frames, tracks, cam=(0.0, 0.0), count=None):
    """A map node snapshot; tracks = (id, x, y, unseen_s) each."""
    return {"frames": frames, "cam": {"x": cam[0], "y": cam[1], "heading": 0.0},
            "unique_count": len(tracks) if count is None else count, "dots": [], "path": [],
            "tracks": [{"id": i, "x": x, "y": y, "vx": 0.0, "vy": 0.0, "state": "lost" if u > 2 else "active",
                        "hits": 9, "unseen_s": u} for i, x, y, u in tracks]}


def msg(tracks, cam=(0.0, 0.0), count=None, now=1000.0):
    return tracks_bridge.to_message(snap(1, tracks, cam, count), now)


def sent(snapshots, now=1000.0):
    out = []
    tracks_bridge.forward(snapshots, out.append, clock=lambda: now)
    return out


def test_message_has_ids_camera_position_and_when_each_person_was_last_seen():
    m = msg([(1, 2.0, 0.5, 0.0), (2, -1.0, 3.0, 12.5)], cam=(0.4, -0.2))
    assert m["user"] == {"x": 0.4, "y": -0.2} and m["unique_count"] == 2
    assert m["contacts"] == [{"id": 1, "x": 2.0, "y": 0.5, "timestamp": 1000.0},
                             {"id": 2, "x": -1.0, "y": 3.0, "timestamp": 987.5}]


def test_repeated_snapshots_of_a_stopped_camera_are_not_sent():
    a, b = snap(10, [(1, 2.0, 0.0, 0.0)]), snap(11, [(1, 2.1, 0.0, 0.0)])
    assert len(sent([a, b, b, b, b])) == 1
    assert sent([b, b, b]) == []                                       # already stopped when the bridge connects


def test_people_out_of_view_keep_being_sent_while_frames_arrive():
    out = sent([snap(10, [(1, 2.0, 0.0, u)]) for u in (0.0, 0.1, 0.2, 0.3)])   # no depth view: "frames" stands still
    assert [round(1000.0 - m["contacts"][0]["timestamp"], 1) for m in out] == [0.1, 0.2, 0.3]


def test_bridge_stops_with_a_hint_when_the_node_sends_no_tracks():
    s = snap(1, [])
    del s["tracks"]
    try:
        sent([s])
        assert False, "expected SystemExit"
    except SystemExit as e:
        assert "kinect_map_tracks.py" in str(e)


def test_event_stream_lines_are_parsed_and_blank_lines_ignored():
    stream = io.BytesIO(b'data: {"a": 1}\n\n: comment\n\ndata: {"a": 2}\n\n')
    assert list(tracks_bridge.read_events(stream)) == [{"a": 1}, {"a": 2}]


def test_minimap_keeps_one_contact_per_id_at_the_newest_position():
    tracks = TrackContacts()
    for k in range(50):
        tracks.update(msg([(1, 2.0 + 0.1 * k, 0.0, 0.0), (2, -1.0, 1.0, 0.1 * k)], now=1000.0 + 0.1 * k))
    people = dict(tracks.current(1005.0, 60))
    assert sorted(people) == [1, 2] and abs(people[1]["dx"] - 6.9) < 1e-9 and people[2]["dx"] == -1.0
    assert abs(people[2]["t"] - 1000.0) < 1e-6                         # last seen at the start


def test_contact_the_tracker_forgot_stays_put_on_the_map_while_the_user_walks():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 1.0, 0.0)]))
    tracks.update(msg([], cam=(2.0, 0.0), count=1))
    (i, c), = tracks.current(1001.0, 60)
    assert i == 1 and c["dx"] == 1.0 and c["dy"] == 1.0


def test_contacts_are_dropped_after_twice_the_fading_time():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 1.0, 0.0)]))
    assert len(tracks.current(1120.0, 60)) == 1 and tracks.current(1120.1, 60) == []


def test_new_map_clears_the_contacts_of_the_old_one():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 1.0, 0.0), (2, 0.0, 1.0, 0.0)]))
    tracks.update(msg([], count=0))
    assert tracks.current(1000.0, 60) == []
    tracks.update(msg([(1, -2.0, 0.0, 0.0)]))
    assert [i for i, _ in tracks.current(1000.0, 60)] == [1]


def test_broken_message_changes_nothing():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 1.0, 0.0)]))
    before = tracks.current(1000.0, 60)
    for bad in ([], {"contacts": []}, dict(msg([], count=0), contacts=[{"x": 1.0, "y": 1.0}])):
        try:
            tracks.update(bad)
            assert False, bad
        except (KeyError, TypeError, ValueError):
            pass
    assert tracks.current(1000.0, 60) == before and tracks.unique_count == 1


def test_drawing_labels_every_person_and_shows_the_unique_count():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 1.0, 0.0), (4, 0.0, -2.0, 5.0)], count=4))
    fig = plt.figure()
    ax = draw(fig, tracks, 1000.0)
    texts = [t.get_text() for t in ax.texts]
    assert "P1" in texts and "P4" in texts and sum(t.startswith("P") for t in texts) == 2
    assert "2 contacts" in ax.get_title() and "4 unique" in ax.get_title()
    draw(fig, TrackContacts(), 1000.0)                                 # nothing received yet
    plt.close(fig)


def test_dots_are_drawn_above_the_labels_of_people_standing_close():
    tracks = TrackContacts()
    tracks.update(msg([(1, 3.0, 0.3, 0.0), (2, 3.1, -0.2, 0.0)]))
    fig = plt.figure()
    ax = draw(fig, tracks, 1000.0)
    boxes = [t.get_zorder() for t in ax.texts if "o'clock" in t.get_text()]
    assert len(ax.collections) == len(boxes) == 2
    assert min(d.get_zorder() for d in ax.collections) > max(boxes)
    plt.close(fig)


def test_tracks_go_from_the_event_stream_over_udp_to_the_minimap():
    class Node(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            for k in range(5):
                self.wfile.write(b"data: " + json.dumps(snap(k, [(1, 2.0 + k, 0.0, 0.0)])).encode() + b"\n\n")
    srv = http.server.HTTPServer(("127.0.0.1", 0), Node)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", 0))
    udp.settimeout(5)
    argv, sys.argv = sys.argv, ["tracks_bridge.py", "--url", "http://127.0.0.1:%d/events" % srv.server_address[1],
                                "--port", str(udp.getsockname()[1])]
    try:
        threading.Thread(target=tracks_bridge.main, daemon=True).start()
        tracks = TrackContacts()
        for _ in range(4):                                             # 5 snapshots, the first only to compare with
            tracks.update(json.loads(udp.recv(65536).decode()))
    finally:
        sys.argv = argv
    assert list(tracks.by_id) == [1] and tracks.by_id[1]["x"] == 6.0
    srv.shutdown()
    udp.close()


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
