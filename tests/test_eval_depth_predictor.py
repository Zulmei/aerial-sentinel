# Run: python3 tests/test_eval_depth_predictor.py   (needs torch, transformers and the model; skipped without torch)
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import run_tests                 # noqa: E402


def test_model_runs_in_fp32_and_returns_finite_metres_at_image_size():
    try:
        import torch
        import transformers   # noqa: F401
    except ImportError:
        raise unittest.SkipTest("torch / transformers not installed")
    from depth_predictor import DepthPredictor
    p = DepthPredictor()
    assert all(w.dtype == torch.float32 for w in p.net.parameters())
    d = p(np.random.RandomState(0).randint(0, 255, (480, 640, 3), np.uint8))
    assert d.shape == (480, 640) and d.dtype == np.float32 and np.isfinite(d).all() and (d >= 0).all() and d.max() <= 20.5


if __name__ == "__main__":
    run_tests(globals())
