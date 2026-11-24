# nano_kinect_people.py -- handheld people finder on the Jetson Nano: Kinect v1 colour + depth -> YOLOv8 person boxes
# -> distance and 3D point per person, all on the Nano. Runs inside the dustynv/jetson-inference container
# (TensorRT + pycuda + cv2) with libfreenect mounted from the host; start it with nano_run_kinect.sh.
#
#   python3 nano_kinect_people.py [ENGINE] [--port 8240] [--min-score 0.35] [--scale 1.026]
#
# Output:
#   * stdout: one JSON line per frame  {"t":..., "fps":..., "people":[{"box":[x0,y0,x1,y1],"score":..,
#             "dist_m":.., "xyz_m":[x,y,z]}, ...]}   (x right, y down, z forward, camera frame, metres)
#   * MJPEG view on http://127.0.0.1:PORT/ (colour with boxes + distances | depth), Nano-local only;
#     from the Mac: ssh -N -L 8240:127.0.0.1:8240 a@<nano>  then open http://localhost:8240
#
# Distance = nearest solid depth cluster inside the person box (forward-looking camera): the box is shrunk to its
# central part (drop arms / background at the sides), depths are binned in 10 cm steps and the nearest bin holding
# >= CLUSTER_FRAC of the box's valid pixels (with its neighbours) wins; its median is the distance. Background
# behind the person is farther, so it never wins over the person; things in front (a chair back) can, if they
# cover most of the box. Kinect v1 reads ~2.5% short here (tape check 1 m / 2 m, 2026-11-24) -> * DEPTH_SCALE.
import argparse
import ctypes
import json
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2
import numpy as np
import freenect

from kinect_link import FrameSender, pack_frame
from nano_yolo import YoloPerson

# Kinect v1 colour camera (depth is registered to it by libfreenect), nominal intrinsics for 640x480
FX = FY = 525.0
CX, CY = 319.5, 239.5
MIN_D, MAX_D = 400, 6000        # mm, Kinect v1 usable range (it returns 0 when it can't measure)
BIN = 100                       # mm
CLUSTER_FRAC = 0.15             # nearest bin group with at least this share of the valid pixels
MIN_VALID = 30                  # pixels with depth needed inside the shrunk box
MIN_VALID_FRAC = 0.4            # ... and at least this share of it (less = person too close to measure)
MIN_BOX_H = 40                  # px, ignore tiny boxes (too far / partial)
WATCHDOG_S = 60                 # no frame for this long -> USB reset + exit (a start with 8 retries takes ~40 s)


def person_distance(depth, box):
    """(distance_mm, (u, v)) of the nearest solid cluster inside the central part of box, or (None, None)."""
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    # central 50% of the width, 15%..75% of the height (torso + head, no feet/floor)
    u0, u1 = int(x0 + 0.25 * w), int(x1 - 0.25 * w)
    v0, v1 = int(y0 + 0.15 * h), int(y0 + 0.75 * h)
    u0, v0 = max(u0, 0), max(v0, 0)
    u1, v1 = min(u1, depth.shape[1]), min(v1, depth.shape[0])
    if u1 <= u0 or v1 <= v0:
        return None, None
    patch = depth[v0:v1, u0:u1]
    vv, uu = np.nonzero((patch >= MIN_D) & (patch <= MAX_D))
    # Closer than the Kinect's ~0.5 m minimum the person reads as 0 (no depth) and only the background behind
    # them is left, which would give a far, wrong distance (walk test: 3.7-4.1 m for someone at ~0.45 m).
    if vv.size < MIN_VALID or vv.size < MIN_VALID_FRAC * patch.size:
        return None, None
    d = patch[vv, uu].astype(np.float32)
    hist = np.bincount(((d - MIN_D) // BIN).astype(int), minlength=(MAX_D - MIN_D) // BIN + 1)
    smooth = hist + np.r_[0, hist[:-1]] + np.r_[hist[1:], 0]          # bin + both neighbours
    ok = np.nonzero(smooth >= CLUSTER_FRAC * d.size)[0]
    b = ok[0] if ok.size else int(smooth.argmax())
    lo, hi = MIN_D + (b - 1) * BIN, MIN_D + (b + 2) * BIN
    sel = (d >= lo) & (d < hi)
    return float(np.median(d[sel])), (float(np.median(uu[sel]) + u0), float(np.median(vv[sel]) + v0))


def usb_reset_kinect():
    """USBDEVFS_RESET every Kinect (045e:02ae camera / 02b0 motor) device node. A Kinect whose stream was cut off
    (process killed, container restarted) stays wedged ('Failed to fetch const shift') until it is reset or
    replugged; the reset needs write access to the node (udev rule 0666, or --privileged in Docker)."""
    import fcntl
    import glob
    import os
    for p in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        d = os.path.dirname(p)
        try:
            if open(p).read().strip() != "045e" or open(d + "/idProduct").read().strip() not in ("02ae", "02b0"):
                continue
            node = "/dev/bus/usb/%03d/%03d" % (int(open(d + "/busnum").read()), int(open(d + "/devnum").read()))
            fd = os.open(node, os.O_WRONLY)
            try:
                fcntl.ioctl(fd, 0x5514, 0)  # USBDEVFS_RESET
            finally:
                os.close(fd)
            print("usb reset", node, file=sys.stderr, flush=True)
        except (OSError, ValueError) as e:
            print("usb reset failed", d, e, file=sys.stderr, flush=True)


class Grabber:
    """libfreenect sync capture with retries; after two failed opens it USB-resets the Kinect (see usb_reset_kinect)."""

    def get(self):
        for attempt in range(8):
            rgb = freenect.sync_get_video()
            depth = freenect.sync_get_depth(format=freenect.DEPTH_REGISTERED)
            if rgb is not None and depth is not None:
                return rgb[0], depth[0]
            freenect.sync_stop()
            # Plain reopening is what un-sticks it (libfreenect's camtest needed 3 tries, 2026-11-24); a USB reset on
            # every retry kept knocking it back into the stuck state, so reset only once, as the last resort.
            if attempt == 4:
                usb_reset_kinect()
            time.sleep(2.0)
        raise RuntimeError("Kinect not responding (is the 12 V adapter plugged in?)")


class Encoder:
    """JPEG/PNG-encodes frames for Brev in its own thread (cv2 releases the GIL), newest frame wins, so streaming
    costs the detector loop almost nothing (encoding in the loop: 10.5 -> 7.4 fps)."""

    def __init__(self, sender, scale):
        self.sender, self.scale = sender, scale
        self.cv = threading.Condition()
        self.item = None
        threading.Thread(target=self.run, daemon=True).start()

    def put(self, item):
        with self.cv:
            self.item = item
            self.cv.notify()

    def run(self):
        while True:
            with self.cv:
                while self.item is None:
                    self.cv.wait()
                (header, rgb, depth), self.item = self.item, None
            ok1, cj = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
            dmm = np.clip(depth.astype(np.float32) * self.scale, 0, 65535).astype(np.uint16)  # mm, corrected
            ok2, dp = cv2.imencode(".png", dmm, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if ok1 and ok2:
                self.sender.put(pack_frame(header, cj.tobytes(), dp.tobytes()))


class _Tilt(ctypes.Structure):  # freenect_raw_tilt_state (libfreenect.h)
    _fields_ = [("ax", ctypes.c_int16), ("ay", ctypes.c_int16), ("az", ctypes.c_int16),
                ("angle", ctypes.c_int8), ("status", ctypes.c_int)]


_accel_libs = []


def read_accel():
    """Gravity as measured by the Kinect head's accelerometer, in OPTICAL axes (x right, y down, z forward), m/s^2,
    or None. Probe 2026-11-24 (head tilted ~11 deg up): Kinect axes read (0.0, 10.2, 2.0): y = optical down, z =
    optical BACKWARD (camera pitched up -> gravity has -z in optical). x sign from handedness (check by rolling)."""
    try:
        if not _accel_libs:
            sync = ctypes.CDLL("libfreenect_sync.so")
            core = ctypes.CDLL("libfreenect.so")
            sync.freenect_sync_get_tilt_state.argtypes = [ctypes.POINTER(ctypes.POINTER(_Tilt)), ctypes.c_int]
            core.freenect_get_mks_accel.argtypes = [ctypes.POINTER(_Tilt)] + [ctypes.POINTER(ctypes.c_double)] * 3
            _accel_libs.extend([sync, core])
        sync, core = _accel_libs
        p = ctypes.POINTER(_Tilt)()
        if sync.freenect_sync_get_tilt_state(ctypes.byref(p), 0) != 0:
            return None
        x, y, z = ctypes.c_double(), ctypes.c_double(), ctypes.c_double()
        core.freenect_get_mks_accel(p, ctypes.byref(x), ctypes.byref(y), ctypes.byref(z))
        return [round(-x.value, 3), round(y.value, 3), round(-z.value, 3)]
    except OSError:
        return None


def colour_depth(depth):
    v = np.clip((depth.astype(np.float32) - MIN_D) / (4500 - MIN_D) * 255, 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(255 - v, cv2.COLORMAP_JET)
    img[depth == 0] = 0
    return img


def draw(rgb, depth, people, fps):
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    dimg = colour_depth(depth)
    for p in people:
        x0, y0, x1, y1 = [int(round(v)) for v in p["box"]]
        col = (0, 220, 0) if p["dist_m"] is not None else (0, 165, 255)
        label = ("%.2f m" % p["dist_m"]) if p["dist_m"] is not None else "too close / no depth"
        for im in (img, dimg):
            cv2.rectangle(im, (x0, y0), (x1, y1), col, 2)
            cv2.putText(im, label, (x0 + 3, max(y0 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        if p.get("uv"):
            cv2.circle(img, (int(p["uv"][0]), int(p["uv"][1])), 4, (0, 0, 255), -1)
    cv2.putText(img, "%d people  %.1f fps" % (len(people), fps), (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 2)
    return np.hstack([img, dimg])


class Shared:
    lock = threading.Lock()
    jpeg = None
    seq = 0


class MJPEG(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path not in ("/", "/stream"):
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last = -1
        try:
            while True:
                with Shared.lock:
                    jpeg, seq = Shared.jpeg, Shared.seq
                if jpeg is None or seq == last:
                    time.sleep(0.02)
                    continue
                last = seq
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                self.wfile.write(jpeg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *a):
        pass


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("engine", nargs="?", default="yolo/yolov8n_416x640.fp16.engine")
    ap.add_argument("--port", type=int, default=8240)
    ap.add_argument("--min-score", type=float, default=0.35)
    ap.add_argument("--scale", type=float, default=1.026, help="depth correction factor (tape check)")
    ap.add_argument("--quiet", action="store_true", help="no per-frame JSON on stdout")
    ap.add_argument("--brev", default="", help="HOST:PORT: also stream colour + depth + people to kinect_map_node.py "
                                               "(e.g. 127.0.0.1:8232 through nano_tunnel.sh)")
    a = ap.parse_args()

    det = YoloPerson(a.engine, min_score=a.min_score)
    srv = Server(("127.0.0.1", a.port), MJPEG)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print("view: http://127.0.0.1:%d/  engine %s" % (a.port, a.engine), file=sys.stderr, flush=True)

    def stop(*_):  # docker stop / restart: close the stream so the Kinect isn't left wedged
        freenect.sync_stop()
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    sender = None
    if a.brev:
        host, port = a.brev.rsplit(":", 1)
        sender = FrameSender(host, int(port))
        encoder = Encoder(sender, a.scale)
        print("streaming to Brev via %s" % a.brev, file=sys.stderr, flush=True)
    frame_no, accel, accel_t, stats_t = 0, None, 0.0, time.time()

    grab = Grabber()
    last_frame = [time.time()]

    def watchdog():
        # When the Kinect drops off USB mid-stream, libfreenect's sync calls can hang instead of failing, so the
        # Grabber's own retry/reset never runs. No frame for WATCHDOG_S -> USB reset + exit; Docker restarts us.
        while True:
            time.sleep(2)
            if time.time() - last_frame[0] > WATCHDOG_S:
                print("watchdog: no Kinect frame for %d s, resetting USB and restarting" % WATCHDOG_S,
                      file=sys.stderr, flush=True)
                usb_reset_kinect()
                os._exit(3)
    threading.Thread(target=watchdog, daemon=True).start()

    fps, t_last, n = 0.0, time.time(), 0
    while True:
        rgb, depth = grab.get()
        last_frame[0] = time.time()
        t_grab_ns = int(time.time() * 1e9)
        t0 = time.time()
        boxes = [b for b in det(rgb) if b[3] - b[1] >= MIN_BOX_H]
        t_det = time.time() - t0
        people = []
        for b in boxes:
            d, uv = person_distance(depth, b[:4])
            p = {"box": [round(v, 1) for v in b[:4]], "score": round(b[4], 3), "dist_m": None, "xyz_m": None}
            if d is not None:
                z = d * a.scale / 1000.0
                p["dist_m"] = round(z, 3)
                p["xyz_m"] = [round((uv[0] - CX) * z / FX, 3), round((uv[1] - CY) * z / FY, 3), round(z, 3)]
                p["uv"] = [round(uv[0], 1), round(uv[1], 1)]
            people.append(p)

        n += 1
        now = time.time()
        if now - t_last >= 1.0:
            fps, t_last, n = n / (now - t_last), now, 0
        if sender is not None:
            if now - accel_t >= 1.0:
                accel, accel_t = read_accel(), now
            frame_no += 1
            header = {"n": frame_no, "t_ns": t_grab_ns, "K": [640, 480, FX, FY, CX, CY], "det_fps": round(fps, 1),
                      "accel": accel,
                      "people": [{k: v for k, v in p.items() if k != "uv"} for p in people]}
            encoder.put((header, rgb, depth))
            if now - stats_t >= 5.0:
                print("brev link:", json.dumps(sender.stats), file=sys.stderr, flush=True)
                stats_t = now
        view = draw(rgb, depth, people, fps)
        ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 80])
        with Shared.lock:
            Shared.jpeg, Shared.seq = jpg.tobytes(), Shared.seq + 1
        if not a.quiet:
            print(json.dumps({"t": round(now, 3), "fps": round(fps, 1), "det_ms": round(t_det * 1000),
                              "people": [{k: v for k, v in p.items() if k != "uv"} for p in people]}), flush=True)


if __name__ == "__main__":
    main()
