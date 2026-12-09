"""Frozen campus YOLO11n front view and distant-road crop detector."""
from __future__ import annotations

import hashlib
from contextlib import contextmanager, nullcontext
from pathlib import Path
from threading import Lock

import cv2
import numpy as np

from .yolo import Detection

WEIGHTS_SHA256 = "0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1"
WEIGHTS_URL = "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt"
# Crop and merge thresholds are all in 1280 × 720 reference pixels.
_CROP = (320, 96, 960, 456)
_CUDA_LOCK = Lock()


@contextmanager
def _fp32_cuda():
    """Use the benchmark's CUDA precision and restore the caller's backend flags."""
    import torch

    with _CUDA_LOCK:
        matmul = torch.backends.cuda.matmul
        cudnn = torch.backends.cudnn
        original = matmul.allow_tf32, cudnn.allow_tf32
        try:
            matmul.allow_tf32 = False
            cudnn.allow_tf32 = False
            yield
        finally:
            matmul.allow_tf32, cudnn.allow_tf32 = original


def _detections(result, scale: float) -> list[Detection]:
    rows = result.boxes.data.detach().cpu().tolist()
    return [
        Detection(int(cls), result.names[int(cls)], conf, x1/scale, y1/scale, x2/scale, y2/scale)
        for x1, y1, x2, y2, conf, cls in rows
    ]


def _duplicate(a: Detection, b: Detection) -> bool:
    intersection = (
        max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
        * max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    )
    area_a, area_b = a.width * a.height, b.width * b.height
    smaller = min(area_a, area_b)
    if smaller <= 0:
        return False
    iou = intersection / (area_a + area_b - intersection)
    return iou >= 0.30 or intersection / smaller >= 0.70


def _merge(whole: list[Detection], crop: list[Detection]) -> list[Detection]:
    left, top, right, bottom = _CROP
    kept = [d for d in whole if d.class_name == "person"]
    result = list(whole)
    for d in sorted(crop, key=lambda item: item.confidence, reverse=True):
        margin = min(d.x1, d.y1, right - left - d.x2, bottom - top - d.y2)
        if d.class_name != "person" or d.height >= 64 or margin <= 2:
            continue
        person = Detection(d.class_id, d.class_name, d.confidence,
                           d.x1 + left, d.y1 + top, d.x2 + left, d.y2 + top)
        if not any(_duplicate(person, previous) for previous in kept):
            kept.append(person)
            result.append(person)
    return result


class CampusDetector:
    """Load the released checkpoint once; return xyxy boxes in native image pixels."""

    def __init__(self, weights: str | Path = "yolo11n.pt",
                 device: str | None = None, imgsz: int | None = None):
        if imgsz is not None and imgsz not in (1280, 1920):
            raise ValueError("imgsz must be 1280 or 1920")
        path = Path(weights).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"Campus YOLO weights missing: {path}. Download {WEIGHTS_URL}")
        if hashlib.sha256(path.read_bytes()).hexdigest() != WEIGHTS_SHA256:
            raise ValueError(f"Unexpected campus YOLO checkpoint at {path}; required SHA256 {WEIGHTS_SHA256}")

        import torch
        from ultralytics import YOLO

        self.device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        self.imgsz = imgsz
        self.model = YOLO(str(path))

    def detect_objects(self, rgb: np.ndarray) -> list[Detection]:
        """Process one uint8 RGB frame as a two-view batch, preserving all full-view classes."""
        if not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8:
            raise TypeError("expected a uint8 RGB array")
        if rgb.shape not in ((720, 1280, 3), (1080, 1920, 3)):
            raise ValueError("expected a native 1280 x 720 or 1920 x 1080 RGB front view")
        height, width = rgb.shape[:2]
        scale = width / 1280
        left, top, right, bottom = (int(value * scale) for value in _CROP)
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        enlarged = cv2.resize(bgr[top:bottom, left:right], (width, height),
                              interpolation=cv2.INTER_LINEAR)
        with _fp32_cuda() if self.device != "cpu" else nullcontext():
            full_result, crop_result = self.model.predict(
                [bgr, enlarged], device=self.device, imgsz=self.imgsz or width,
                conf=0.25, iou=0.45, rect=True, half=False, verbose=False,
            )
        whole = _detections(full_result, scale)
        crop = _detections(crop_result, scale * 2)
        merged = _merge(whole, crop)
        if scale == 1:
            return merged
        return [Detection(d.class_id, d.class_name, d.confidence,
                          d.x1 * scale, d.y1 * scale, d.x2 * scale, d.y2 * scale) for d in merged]

    def detect(self, rgb: np.ndarray) -> list[dict]:
        """Return the recognition archive's JSON-compatible label, score and box fields."""
        return [
            {"label": d.class_name, "score": d.confidence, "box": [d.x1, d.y1, d.x2, d.y2]}
            for d in self.detect_objects(rgb)
        ]
