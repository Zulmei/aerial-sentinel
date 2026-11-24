# kinect_link.py -- Nano -> Brev frame link for the Kinect room map (Python 3.6+, used on the Nano and on Brev).
# Messages are length-prefixed (4-byte big-endian length, then the bytes), like NanoLink in people_detector_node.py.
# A frame message = 4-byte header length + header JSON + colour JPEG + depth PNG (pack_frame / unpack_frame).
# FrameSender keeps one connection open from a background thread; put() never blocks and keeps only the newest
# unsent frame, so a slow link drops frames instead of slowing the detector.
import json
import socket
import struct
import threading
import time


def send_msg(sock, data):
    sock.sendall(struct.pack(">I", len(data)) + data)


def recv_msg(sock):
    """One length-prefixed message; ConnectionError if the stream closes before it is complete."""
    def exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = sock.recv(min(n - len(buf), 1 << 20))
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        return bytes(buf)
    return exact(struct.unpack(">I", exact(4))[0])


def pack_frame(header, jpeg, png):
    h = dict(header)
    h["jpeg_len"], h["png_len"] = len(jpeg), len(png)
    hb = json.dumps(h).encode("utf-8")
    return struct.pack(">I", len(hb)) + hb + jpeg + png


def unpack_frame(data):
    n = struct.unpack(">I", data[:4])[0]
    h = json.loads(data[4:4 + n].decode("utf-8"))
    j0 = 4 + n
    j1 = j0 + h["jpeg_len"]
    return h, data[j0:j1], data[j1:j1 + h["png_len"]]


class FrameSender:
    def __init__(self, host, port, retry_s=2.0):
        self.addr, self.retry_s = (host, port), retry_s
        self.cv = threading.Condition()
        self.slot = None
        self.closed = False
        self.stats = {"sent": 0, "dropped": 0, "connected": False, "mbps": 0.0}
        self._bytes, self._t = 0, time.time()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def put(self, data):
        with self.cv:
            if self.slot is not None:
                self.stats["dropped"] += 1
            self.slot = data
            self.cv.notify()

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()

    def _connect(self):
        while not self.closed:
            try:
                s = socket.create_connection(self.addr, timeout=5)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(5)
                self.stats["connected"] = True
                return s
            except OSError:
                time.sleep(self.retry_s)
        return None

    def _run(self):
        sock = None
        while True:
            with self.cv:
                while self.slot is None and not self.closed:
                    self.cv.wait()
                if self.closed:
                    break
            if sock is None:
                sock = self._connect()     # the newest frame waits in the slot meanwhile
                if sock is None:
                    break
            with self.cv:
                data, self.slot = self.slot, None
            if data is None:
                continue
            try:
                send_msg(sock, data)
            except OSError:
                self.stats["connected"] = False
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None
                with self.cv:              # retry this frame unless a newer one arrived
                    if self.slot is None:
                        self.slot = data
                continue
            self.stats["sent"] += 1
            self._bytes += len(data) + 4
            now = time.time()
            if now - self._t >= 1.0:
                self.stats["mbps"] = round(self._bytes / (now - self._t) / 1e6, 2)
                self._bytes, self._t = 0, now
        if sock is not None:
            sock.close()
        self.stats["connected"] = False
