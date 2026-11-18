# nano_yolo.py -- YOLOv8 person detector on a TensorRT engine, for the Jetson Nano (Python 3.6, TensorRT 8.2, pycuda).
# Shared by nano_detector.py (live) and nano_bench_yolo.py (offline benchmark), so both behave the same.
#   det = YoloPerson("yolo/yolov8n_832x1280.fp16.engine"); boxes = det(img_rgb_640x400)
#   -> [[x0, y0, x1, y1, score], ...] in image pixels, person class only, score >= min_score, after NMS
# Engines are built on the Nano from ultralytics ONNX exports (see RUNBOOK.md, "Jetson Nano"):
#   trtexec --onnx=yolov8n_832x1280.onnx --saveEngine=yolov8n_832x1280.fp16.engine --fp16 --workspace=1024
import numpy as np
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit  # noqa: F401  (creates the CUDA context)

PERSON = 0  # COCO-80 class index in YOLOv8


def letterbox(img, ih, iw):
    """Scale img to fit ih x iw keeping its aspect (nearest neighbour), pad with grey 114, centred, like ultralytics.
    Returns the 1x3xHxW float32 input and (scale, left pad, top pad) to map boxes back."""
    H, W = img.shape[:2]
    s = min(iw / W, ih / H)
    nw, nh = int(round(W * s)), int(round(H * s))
    if s != 1:
        ys = (np.arange(nh) / s).astype(int).clip(0, H - 1); xs = (np.arange(nw) / s).astype(int).clip(0, W - 1)
        img = img[ys][:, xs]
    top, left = (ih - nh) // 2, (iw - nw) // 2
    out = np.full((ih, iw, 3), 114, np.uint8)
    out[top:top + nh, left:left + nw] = img
    x = np.ascontiguousarray(out.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
    return x, s, left, top


def nms(b, s, thr):
    """Indices of the boxes b (N x 4, x0 y0 x1 y1) kept by greedy non-maximum suppression at IoU thr."""
    x0, y0, x1, y1 = b.T; area = (x1 - x0) * (y1 - y0)
    order = s.argsort()[::-1]; keep = []
    while order.size:
        i = order[0]; keep.append(int(i))
        xx0 = np.maximum(x0[i], x0[order[1:]]); yy0 = np.maximum(y0[i], y0[order[1:]])
        xx1 = np.minimum(x1[i], x1[order[1:]]); yy1 = np.minimum(y1[i], y1[order[1:]])
        inter = np.clip(xx1 - xx0, 0, None) * np.clip(yy1 - yy0, 0, None)
        order = order[1:][inter / (area[i] + area[order[1:]] - inter + 1e-6) < thr]
    return keep


class YoloPerson:
    def __init__(self, engine_path, min_score=0.05, iou=0.5):
        self.min_score, self.iou = min_score, iou
        with open(engine_path, "rb") as f:
            self.engine = trt.Runtime(trt.Logger(trt.Logger.WARNING)).deserialize_cuda_engine(f.read())
        self.ctx = self.engine.create_execution_context()
        self.host, self.dev = [], []
        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            h = cuda.pagelocked_empty(int(np.prod(shape)), np.float32)
            self.host.append((h, shape)); self.dev.append(cuda.mem_alloc(h.nbytes))
        _, _, self.ih, self.iw = self.host[0][1]
        self.stream = cuda.Stream()

    def infer(self, x):
        h, _ = self.host[0]; np.copyto(h, x.ravel())
        cuda.memcpy_htod_async(self.dev[0], h, self.stream)
        self.ctx.execute_async_v2([int(d) for d in self.dev], self.stream.handle)
        oh, oshape = self.host[1]
        cuda.memcpy_dtoh_async(oh, self.dev[1], self.stream); self.stream.synchronize()
        return oh.reshape(oshape)

    def __call__(self, img):
        x, s, left, top = letterbox(img, self.ih, self.iw)
        out = self.infer(x)[0]                    # (84, N): cx, cy, w, h, 80 class scores
        sc = out[4 + PERSON]; k = sc >= self.min_score
        cx, cy, bw, bh = out[0, k], out[1, k], out[2, k], out[3, k]; sc = sc[k]
        if not len(sc):
            return []
        b = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], 1)
        b = (b - [left, top, left, top]) / s      # back to image pixels
        return [[float(v) for v in b[j]] + [float(sc[j])] for j in nms(b, sc, self.iou)]
