# nano_detector.py -- the drone's onboard person detector, on the Jetson Nano companion computer.
# Connects to people_detector_node.py (DETECTOR=nano) on Brev, receives each camera frame as a JPEG, runs YOLOv8n
# (TensorRT FP16, nano_yolo.py) and sends back the person boxes; Brev does the depth check, distances and topics.
# Network: the Nano connects to its own 127.0.0.1:8231, which nano_tunnel.sh (on the Mac) forwards to Brev:
#   Nano 127.0.0.1:8231 --ssh -R--> Mac 127.0.0.1:8231 --ssh -L (Brev gateway)--> Brev 127.0.0.1:8231
# Runs inside dustynv/jetson-inference:r32.7.1 (Python 3.6); start it with nano_run_detector.sh, which keeps it running
# (and reconnecting) in the background, also after a reboot.
#   python3 nano_detector.py [engine] [host] [port]
import sys, os, json, socket, struct, time
import numpy as np, cv2
from nano_yolo import YoloPerson

ENGINE = sys.argv[1] if len(sys.argv) > 1 else "yolo/yolov8n_832x1280.fp16.engine"
HOST = sys.argv[2] if len(sys.argv) > 2 else "127.0.0.1"
PORT = int(sys.argv[3]) if len(sys.argv) > 3 else 8231
MIN_SCORE = 0.05   # send everything from this score; Brev applies its own cut-off (NANO_SCORE_MIN)


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def send_msg(sock, data):
    sock.sendall(struct.pack(">I", len(data)) + data)


def recv_msg(sock):
    def exact(n):
        buf = b""
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        return buf
    return exact(struct.unpack(">I", exact(4))[0])


def serve(sock, det, model):
    send_msg(sock, json.dumps({"model": model}).encode())
    n, t_log, ms_sum = 0, time.time(), 0.0
    while True:
        msg = recv_msg(sock)
        t0 = time.time()
        head, jpg = msg.split(b"\n", 1)
        req = json.loads(head.decode())
        img = cv2.cvtColor(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
        boxes = det(img)
        ms = 1000 * (time.time() - t0)
        send_msg(sock, json.dumps({"id": req["id"], "boxes": boxes, "ms": round(ms, 1)}).encode())
        n += 1; ms_sum += ms
        if time.time() - t_log > 10:
            log("%.1f frames/s, %.0f ms per frame, last frame %d boxes" % (n / (time.time() - t_log), ms_sum / n, len(boxes)))
            n, t_log, ms_sum = 0, time.time(), 0.0


def main():
    log("loading", ENGINE)
    det = YoloPerson(ENGINE, min_score=MIN_SCORE)
    det(np.zeros((400, 640, 3), np.uint8))          # warm-up
    model = os.path.basename(ENGINE).split(".")[0]
    log("ready:", model, "input %dx%d" % (det.ih, det.iw))
    wait = 1
    while True:
        try:
            sock = socket.create_connection((HOST, PORT), timeout=5)
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            log("connected to %s:%d" % (HOST, PORT)); wait = 1
            serve(sock, det, model)
        except (OSError, ConnectionError, ValueError) as e:
            log("link down (%s), retrying in %d s" % (e, wait))
            try:
                sock.close()
            except Exception:
                pass
            time.sleep(wait); wait = min(wait * 2, 10)


if __name__ == "__main__":
    main()
