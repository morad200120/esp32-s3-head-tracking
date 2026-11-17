"""camera.py — apertura della webcam e misura vera degli fps.

La combinazione giusta per la IMX678 e' stata MISURATA con tools/camera_probe.py:
MSMF + MJPG + richiesta esplicita di 60 fps = 59 reali. Senza la richiesta
di FPS Windows neogzia 30; DSHOW non apre questa camera per indice.
"""

import time

import cv2

from . import config


def open_camera(index: int, width: int, height: int) -> cv2.VideoCapture:
    """Apre la camera, rimette l'esposizione AUTOMATICA e stampa il formato
    REALLY negoziato."""
    cap = cv2.VideoCapture(index, cv2.CAP_MSMF)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 60)
    if not cap.isOpened():
        raise RuntimeError(f"webcam {index} non si apre: prova un altro --camera")

    ok, frame = cap.read()
    if not ok or frame is None:
        cap.release()
        raise RuntimeError(
            "la camera non consegra frame: e' gia' in uso da un'altra app "
            "(un tracker aperto? OBS?). Chiudila e rilancia.")

    # La camera UVC RICORDA l'esposizione manuale nel firmware (trappola
    # scoprata il 2026-11-18: immagine bruciata, 29 fps, fantasmi sul
    # soffitto). A ogni apertura si ribadisce: automatica.
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3.0)   # 3 = automatica

    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    nome = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))
    print(f"camera: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x"
          f"{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} {nome} "
          f"@ {cap.get(cv2.CAP_PROP_FPS):.0f} fps richiesti, esposizione auto")
    return cap


class FrameStats:
    """Conta letture, frame DISTINTI (miniatura: la camera puo' ripetere lo
    stesso frame con esposizione lunga — le letture mentono) e luminosita'."""

    def __init__(self) -> None:
        self.fps = 0.0
        self.distinct = 0.0
        self.lum = 255.0
        self._frames = 0
        self._distinct = 0
        self._thumb = None
        self._t0 = time.time()

    def mark(self, frame) -> None:
        thumb = cv2.resize(frame, (64, 48), interpolation=cv2.INTER_AREA)
        if self._thumb is None or not (thumb == self._thumb).all():
            self._distinct += 1
        self._thumb = thumb
        self._frames += 1

        now = time.time()
        if now - self._t0 >= 1.0:
            self.fps = self._frames / (now - self._t0)
            self.distinct = self._distinct / (now - self._t0)
            self._frames = 0
            self._distinct = 0
            self._t0 = now
            self.lum = float(frame.mean())

    @property
    def fps_low(self) -> bool:
        return self.distinct > 0 and self.distinct < config.FPS_MIN

    @property
    def dark(self) -> bool:
        return self.lum < config.LUM_MIN
