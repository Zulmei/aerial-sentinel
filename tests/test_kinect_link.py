# Run: python3 tests/test_kinect_link.py   (plain asserts, no pytest; Python 3.6+)
import os
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kinect_link import FrameSender, pack_frame, recv_msg, send_msg, unpack_frame  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def listen(port):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", port))
    s.listen(1)
    s.settimeout(5)
    return s


def test_pack_roundtrip():
    h, j, p = unpack_frame(pack_frame({"n": 7}, b"J" * 10, b"P" * 20))
    assert h["n"] == 7 and h["jpeg_len"] == 10 and h["png_len"] == 20
    assert j == b"J" * 10 and p == b"P" * 20


def test_send_recv_roundtrip():
    a, b = socket.socketpair()
    send_msg(a, b"hello")
    assert recv_msg(b) == b"hello"
    a.close(); b.close()


def test_recv_partial_raises():
    a, b = socket.socketpair()
    a.sendall(struct.pack(">I", 100) + b"x" * 10)
    a.close()
    try:
        recv_msg(b)
    except ConnectionError:
        pass
    else:
        raise AssertionError("partial message did not raise")
    b.close()


def test_sender_without_server():
    s = FrameSender("127.0.0.1", free_port(), retry_s=0.1)
    t0 = time.time()
    for i in range(3):
        s.put(b"x")
    assert time.time() - t0 < 0.05
    time.sleep(0.3)
    assert s.stats["connected"] is False and s.stats["sent"] == 0
    s.close()


def test_sender_newest_wins():
    port = free_port()
    s = FrameSender("127.0.0.1", port, retry_s=0.1)
    for d in (b"1", b"2", b"3"):
        s.put(d)
    srv = listen(port)
    c, _ = srv.accept()
    c.settimeout(5)
    assert recv_msg(c) == b"3"
    assert s.stats["dropped"] == 2
    s.close(); c.close(); srv.close()


def test_sender_reconnects():
    port = free_port()
    srv = listen(port)
    s = FrameSender("127.0.0.1", port, retry_s=0.1)
    s.put(b"a")
    c, _ = srv.accept(); c.settimeout(5)
    assert recv_msg(c) == b"a"
    c.close()
    # the sender only notices the drop when a send fails; keep putting until a new connection delivers
    got = None
    deadline = time.time() + 5
    srv.settimeout(0.2)
    while got is None and time.time() < deadline:
        s.put(b"b")
        try:
            c2, _ = srv.accept()
            c2.settimeout(5)
            got = recv_msg(c2)
            c2.close()
        except socket.timeout:
            pass
    assert got == b"b", got
    s.close(); srv.close()


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
