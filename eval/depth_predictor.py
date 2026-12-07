# depth_predictor.py -- Depth Anything V2 Metric Indoor Small: RGB image -> metric depth in metres, aligned to the image.
# Always fp32: in fp16 the model returns NaN on some GPUs (seen on a GTX 1650).
# The other eval scripts accept any callable rgb -> float32 HxW metres in its place, so tests need no GPU.
import numpy as np

MODEL = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf"


def to_mm(depth_m):
    """Metres -> the pipeline's uint16 millimetres (0 = no depth). No 1.026 here: that corrects the Kinect only."""
    d = np.nan_to_num(np.asarray(depth_m, np.float64), nan=0.0, posinf=0.0, neginf=0.0)
    return np.clip(np.round(d * 1000.0), 0, 65535).astype(np.uint16)


class DepthPredictor:
    def __init__(self, device=None):
        import torch
        from transformers import AutoImageProcessor, AutoModelForDepthEstimation
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.proc = AutoImageProcessor.from_pretrained(MODEL)
        self.net = AutoModelForDepthEstimation.from_pretrained(MODEL).float().to(self.device).eval()
        self.info = {"depth_model": MODEL, "precision": "fp32",
                     "depth_hardware": torch.cuda.get_device_name(0) if self.device.startswith("cuda") else "CPU"}

    def __call__(self, rgb):
        torch = self.torch
        x = self.proc(images=rgb, return_tensors="pt")["pixel_values"].to(self.device, torch.float32)
        with torch.inference_mode():
            d = self.net(pixel_values=x).predicted_depth
            d = torch.nn.functional.interpolate(d[None], rgb.shape[:2], mode="bilinear", align_corners=False)[0, 0]
        d = d.cpu().numpy()
        if not np.isfinite(d).all():
            raise RuntimeError("the depth model returned NaN or inf")
        return d
