"""Detection back-ends shared by every platform (pure Python + OpenCV).

* ColorTargetDetector: deterministic HSV blob detector for the simulated red
  target. Zero downloads, CPU-only: the baseline AI workload / fallback.
* YoloDetector: optional lightweight YOLO (nano) via `ultralytics`, loaded ONLY
  from a local weights file (never auto-downloaded). Uses CUDA when available.
"""
import math
import time
from typing import List, Tuple

import cv2
import numpy as np

Det = Tuple[str, float, int, int, int, int]   # label, conf, x, y, w, h


class ColorTargetDetector:
    name = 'color'

    def __init__(self, label: str = 'red_target', min_area: int = 80):
        self.label = label
        self.min_area = min_area

    def detect(self, bgr: np.ndarray) -> List[Det]:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
        m2 = cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        img_area = float(bgr.shape[0] * bgr.shape[1])
        for c in contours:
            a = cv2.contourArea(c)
            if a < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            conf = float(min(1.0, 0.5 + 20.0 * a / img_area))
            out.append((self.label, conf, x, y, w, h))
        return out


class YoloDetector:
    name = 'yolo'

    def __init__(self, weights: str, conf: float = 0.4, imgsz: int = 320, device: str = ''):
        try:
            from ultralytics import YOLO  # noqa: imported lazily (optional dependency)
        except ImportError as e:
            raise RuntimeError('ultralytics not installed in the UARC venv') from e
        import os
        if not os.path.isfile(weights):
            raise RuntimeError(f'YOLO weights not found: {weights} (auto-download is disabled)')
        self.model = YOLO(weights)
        self.conf = conf
        self.imgsz = imgsz
        if not device:
            try:
                import torch
                device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
            except ImportError:
                device = 'cpu'
        self.device = device

    def detect(self, bgr: np.ndarray) -> List[Det]:
        r = self.model.predict(bgr, imgsz=self.imgsz, conf=self.conf, device=self.device,
                               verbose=False)[0]
        out = []
        names = r.names
        for b in r.boxes:
            x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
            out.append((names[int(b.cls)], float(b.conf), x1, y1, x2 - x1, y2 - y1))
        return out


def bearing_from_pixel(cx: float, width: int, hfov: float) -> float:
    """Horizontal bearing (rad, + = left) of pixel column cx for a pinhole camera."""
    f = (width / 2.0) / math.tan(hfov / 2.0)
    return math.atan2((width / 2.0) - cx, f)


def timed(fn, *a):
    t0 = time.perf_counter()
    r = fn(*a)
    return r, (time.perf_counter() - t0) * 1000.0
