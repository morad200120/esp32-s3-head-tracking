"""detection.py — preprocessing + YuNet face detection.

Preprocessing order is chosen for cost: downscale FIRST (INTER_AREA), then
rotate, then — only if the frame is 2-D gray — expand to 3 channels once,
because YuNet's ONNX graph requires 3-channel input. A 3-channel frame (MJPG
from a mono sensor already arrives gray-replicated) is passed through as is:
no BGR->GRAY->BGR round trip anywhere.

All detections are returned in NORMALISED coordinates [0,1] of the processed
(rotated) image, so tracking and control are independent of the resolution.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import cv2
import numpy as np

from .config import DetectionConfig


@dataclass(frozen=True)
class Detection:
    x: float        # top-left, normalised
    y: float
    w: float
    h: float
    nose_x: float
    nose_y: float
    score: float

    @property
    def cx(self) -> float:
        return self.x + self.w / 2

    @property
    def cy(self) -> float:
        return self.y + self.h / 2


def preprocess(image: np.ndarray, target_width: int, rotate_180: bool) -> np.ndarray:
    """Return a contiguous 3-channel uint8 image of width <= target_width."""
    h, w = image.shape[:2]
    if w > target_width:
        new_h = max(1, round(h * target_width / w))
        image = cv2.resize(image, (target_width, new_h), interpolation=cv2.INTER_AREA)
    if rotate_180:
        image = cv2.rotate(image, cv2.ROTATE_180)
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 4:
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return np.ascontiguousarray(image)


class Detector(Protocol):
    def detect(self, image: np.ndarray) -> list[Detection]: ...


class YuNetDetector:
    def __init__(self, cfg: DetectionConfig, model_path: Path) -> None:
        if not model_path.exists():
            raise FileNotFoundError(f"YuNet model not found: {model_path}")
        self._cfg = cfg
        self._path = str(model_path)
        self._det = None
        self._size: tuple[int, int] | None = None

    def detect(self, image: np.ndarray) -> list[Detection]:
        h, w = image.shape[:2]
        if self._det is None:
            self._det = cv2.FaceDetectorYN.create(
                self._path, "", (w, h), self._cfg.score_threshold,
                self._cfg.nms_threshold, self._cfg.top_k)
            self._size = (w, h)
        elif self._size != (w, h):
            self._det.setInputSize((w, h))
            self._size = (w, h)
        _, faces = self._det.detect(image)
        if faces is None:
            return []
        out = []
        for r in faces:
            # YuNet row: x, y, w, h, 5 landmarks (eyes, NOSE, mouth corners), score
            det = Detection(float(r[0]) / w, float(r[1]) / h, float(r[2]) / w,
                            float(r[3]) / h, float(r[8]) / w, float(r[9]) / h,
                            float(r[14]))
            if det.h >= self._cfg.min_face_h and det.w > 0:
                out.append(det)
        return out
