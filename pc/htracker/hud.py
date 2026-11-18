"""hud.py — il disegno in finestra, stile strumentazione.

Regole: sul volto SOLO geometria (punto, cerchi, linea); i NUMERI vivono nel
pannello translucido in basso, con barre di errore a zero centrale. Gli avvisi
stanno in alto e compaiono solo quando c'e' qualcosa che non va.
"""

import cv2

from . import config

COL_TRACKED = (0, 255, 0)       # verde: la faccia seguita / asse centrato
COL_OTHER = (0, 200, 255)       # arancione tenue: le altre facce / verifica
COL_OFF = (0, 0, 255)           # rosso: naso fuori dalla zona morta
COL_TEXT = (230, 230, 230)      # quasi bianco: i numeri del pannello
COL_ACCENT = (255, 255, 0)      # giallo: valori attivi (fps, e)
COL_CENTER = (90, 90, 90)
COL_DEADBAND = (200, 200, 200)
COL_PANEL = (30, 30, 30)
COL_PANEL_EDGE = (80, 80, 80)
COL_WARN_FPS = (0, 0, 255)
COL_WARN_LUM = (0, 165, 255)

PANEL_H = 96                    # altezza del pannello metriche, in px


def draw_cross(frame) -> None:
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
    cv2.circle(frame, nose_px, 3, col, -1)
    cv2.circle(frame, nose_px, 9, col, 1)
    cv2.line(frame, (w // 2, h // 2), nose_px, col, 1)


def _panel_bg(frame) -> None:
    """Il fondo translucido del pannello metriche (in basso, tutta la larghezza)."""
    h, w = frame.shape[:2]
    top = h - PANEL_H
    roi = frame[top:h, :]
    dark = roi.copy()
    dark[:] = COL_PANEL
    cv2.addWeighted(dark, 0.6, roi, 0.4, 0, roi)
    cv2.line(frame, (0, top), (w, top), COL_PANEL_EDGE, 1)


def _error_bar(frame, x: int, y: int, width: int, value: float,
               label: str, inside: bool) -> None:
    """Barra di errore a zero centrale: il classico indicatore di strumento.
    value in [-1,1]: a sinistra negativo, a destra positivo, tacca = zero."""
    cv2.rectangle(frame, (x, y - 8), (x + width, y + 8), (70, 70, 70), 1)
    mid = x + width // 2
    cv2.line(frame, (mid, y - 8), (mid, y + 8), (110, 110, 110), 1)
    span = int(min(abs(value), 1.0) * width / 2)
    if span > 0:
        x1, x2 = (mid, mid + span) if value >= 0 else (mid - span, mid)
        cv2.rectangle(frame, (x1, y - 6), (x2, y + 6),
                      COL_TRACKED if inside else COL_OTHER, -1)
    cv2.putText(frame, label, (x, y - 14), cv2.FONT_HERSHEY_SIMPLEX,
                0.55, COL_TEXT, 1)


def _txt(frame, x: int, y: int, s: str, col=COL_TEXT, size=0.55) -> None:
    cv2.putText(frame, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, col, 1)


def draw_footer(frame, stats, dx: float, dy: float, dist_px: float,
                err_mod: float, conf: float, n_faces: int,
                face_seen: bool) -> None:
    """Il pannello metriche: barre dx/dy, distanza/errore, fiducia, fps."""
    h, w = frame.shape[:2]
    _panel_bg(frame)
    base = h - PANEL_H

    # sinistra: le barre di errore
    _error_bar(frame, 24, base + 34, 300, dx, f"dx {dx:+.2f}",
               abs(dx) < config.DEADBAND)
    _error_bar(frame, 24, base + 74, 300, dy, f"dy {dy:+.2f}",
               abs(dy) < config.DEADBAND)

    # centro: le metriche del naso
    inside = err_mod < config.DEADBAND
    _txt(frame, 370, base + 38, f"dist {dist_px:4.0f} px")
    _txt(frame, 370, base + 62, f"e    {err_mod:4.2f}",
         COL_TRACKED if inside else COL_ACCENT)
    _txt(frame, 370, base + 84,
         f"conf {conf:.2f}" if face_seen else "conf  --")

    # destra: il sistema
    _txt(frame, w - 150, base + 38, f"{stats.distinct:2.0f} fps", COL_ACCENT)
    _txt(frame, w - 150, base + 62, f"{w}x{h}")
    _txt(frame, w - 150, base + 84, f"facce {n_faces}")


def draw_alerts(frame, stats, top_text: str = "", armed: bool = True) -> None:
    """In alto: avvisi (se servono), stato aggancio, e ARM/DISARM ben visibile."""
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
    # Stato ARM/DISARM: bordo colorato + scritta in alto a destra
    h, w = frame.shape[:2]
    col = COL_TRACKED if armed else COL_OFF
    spessore = 2 if armed else 6
    cv2.rectangle(frame, (0, 0), (w - 1, h - 1), col, spessore)
    label = "ARMED" if armed else "DISARMED"
    (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)
    cv2.putText(frame, label, (w - tw - 16, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
