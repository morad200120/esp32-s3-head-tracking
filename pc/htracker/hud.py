"""hud.py — il disegno in finestra. Regola: sul volto SOLO geometria
(punto, cerchi, linea); tutti i numeri impilati in basso a sinistra.
"""

import cv2

from . import config

COL_TRACKED = (0, 255, 0)       # verde: la faccia seguita / naso centrato
COL_OTHER = (0, 200, 255)       # arancione tenue: le altre facce / verifica
COL_OFF = (0, 0, 255)           # rosso: naso fuori dalla zona morta
COL_TEXT = (255, 255, 0)        # giallo: i numeri
COL_CENTER = (90, 90, 90)       # la croce del centro
COL_DEADBAND = (200, 200, 200)  # il cerchio della zona morta
COL_WARN_FPS = (0, 0, 255)
COL_WARN_LUM = (0, 165, 255)


def draw_center_guide(frame) -> None:
    """La croce del centro e il cerchio della zona morta (il bersaglio)."""
    h, w = frame.shape[:2]
    cv2.line(frame, (w // 2, 0), (w // 2, h), COL_CENTER, 1)
    cv2.line(frame, (0, h // 2), (w, h // 2), COL_CENTER, 1)
    cv2.circle(frame, (w // 2, h // 2),
               int(config.DEADBAND * w / 2), COL_DEADBAND, 1)


def draw_face(frame, face, tracked: bool) -> None:
    cv2.rectangle(frame, (face.x, face.y),
                  (face.x + face.w, face.y + face.h),
                  COL_TRACKED if tracked else COL_OTHER,
                  2 if tracked else 1)


def draw_nose(frame, nose_px, inside_deadband: bool) -> None:
    """Il punto sul naso e la linea al centro: il 'quanto manca'."""
    col = COL_TRACKED if inside_deadband else COL_OFF
    h, w = frame.shape[:2]
    cv2.circle(frame, nose_px, 4, col, -1)
    cv2.circle(frame, nose_px, 8, col, 1)
    cv2.line(frame, (w // 2, h // 2), nose_px, col, 1)


def draw_stack(frame, lines: list[tuple[str, tuple]]) -> None:
    """La pila di informazioni in basso a sinistra: [(testo, colore), ...]
    nell'ordine dall'alto in basso. Spaziatura generosa: niente sovrapposizioni
    ne' testo che esce dal bordo quando la finestra viene scalata."""
    h = frame.shape[0]
    for i, (txt, col) in enumerate(lines):
        y = h - 46 - 26 * (len(lines) - 1 - i)
        cv2.putText(frame, txt, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)


def draw_status(frame, stats, top_text: str = "") -> None:
    """Gli fps veri (sempre) e gli avvisi (solo quando servono)."""
    if stats.fps_low:
        cv2.putText(frame,
                    f"FPS BASSI ({stats.distinct:.0f} distinti): luce, carico PC o camera",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COL_WARN_FPS, 2)
    if stats.dark:
        cv2.putText(frame, f"TROPPO SCURO (lum {stats.lum:.0f}): serve piu' luce",
                    (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COL_WARN_LUM, 2)
    if top_text:
        cv2.putText(frame, top_text, (10, 86),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, COL_OTHER, 2)
    cv2.putText(frame, f"{stats.distinct:.0f} fps", (10, frame.shape[0] - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, COL_TEXT, 2)
