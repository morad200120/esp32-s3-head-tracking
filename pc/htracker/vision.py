"""vision.py — il rilevamento: YuNet (OpenCV) con le sue facce.

Sostituisce BlazeFace "short range", che a 640x480 perde la faccia sotto il
12% di altezza frame: YuNet arriva al ~5% e costa ~6 ms a frame invece di ~2.
"""

from dataclasses import dataclass

import cv2

from . import config


@dataclass(frozen=True)
class Face:
    """Una faccia rilevata: il box e la punta del NASO (il box pulsa col
    sorriso, il naso no: e' lui il riferimento)."""
    x: int
    y: int
    w: int
    h: int
    nose_x: float
    nose_y: float
    score: float

    def contains(self, px: float, py: float) -> bool:
        """Il punto (es. un clic del mouse) sta dentro questa faccia?"""
        return self.x <= px <= self.x + self.w and self.y <= py <= self.y + self.h


class FaceDetector:
    """Involucro minimale attorno a cv2.FaceDetectorYN."""

    def __init__(self) -> None:
        self._det = None   # creato al primo frame: serve la dimensione esatta

    def detect(self, frame) -> list[Face]:
        h, w = frame.shape[:2]
        if self._det is None:
            self._det = cv2.FaceDetectorYN.create(
                str(config.MODEL), "", (w, h),
                config.MIN_CONF, 0.3, 5000)
        _, faces = self._det.detect(frame)
        if faces is None:
            return []
        # Colonne YuNet: x, y, w, h, 5 punti (occhi, NASO, bocca), score.
        return [Face(int(r[0]), int(r[1]), int(r[2]), int(r[3]),
                     float(r[8]), float(r[9]), float(r[14]))
                for r in faces]

    @staticmethod
    def gates(tracking: bool) -> tuple[float, float]:
        """Cancelli dinamici (isteresi di rilevamento): per acquisire servono
        piu' fiducia e piu' faccia che per mantenere."""
        if tracking:
            return config.MIN_CONF, config.MIN_FACE_H
        return config.ACQ_CONF, config.ACQ_FACE_H


def scale_face(face: Face, kx: float, ky: float) -> Face:
    """Riporta una faccia alle coordinate del frame intero, dopo che il
    rilevamento e' avvenuto sul downscale (vedi config.DET_MAX_W)."""
    return Face(round(face.x * kx), round(face.y * ky),
                round(face.w * kx), round(face.h * ky),
                face.nose_x * kx, face.nose_y * ky, face.score)
