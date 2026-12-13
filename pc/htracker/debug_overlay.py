"""debug_overlay.py — drawing on the display copy (never on the inference image).

Normal mode: centre cross, target box + nose line, status bar.
Debug mode adds: raw detections, every track with ID / state / score, velocity
arrow, motion history, coasting predictions, per-stage timings and link stats.
"""

from __future__ import annotations

import cv2
import numpy as np

from .pipeline import Result
from .tracking import TrackState

GREEN = (0, 220, 0)
ORANGE = (0, 170, 255)
RED = (0, 0, 255)
GRAY = (150, 150, 150)
WHITE = (235, 235, 235)
YELLOW = (0, 230, 230)
STATE_COL = {
    TrackState.TENTATIVE: (200, 200, 0),
    TrackState.CONFIRMED: ORANGE,
    TrackState.LOST: (0, 100, 255),
    TrackState.HIBERNATED: (120, 120, 120),
}
FONT = cv2.FONT_HERSHEY_SIMPLEX


def _txt(img, s: str, org, col=WHITE, scale=0.5, thick=1) -> None:
    cv2.putText(img, s, org, FONT, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, s, org, FONT, scale, col, thick, cv2.LINE_AA)


def render(result: Result, width: int, debug: bool, status: dict, stage_lines: list[str],
           armed_ui: bool, history: bool = True) -> np.ndarray:
    src = result.image
    scale = width / src.shape[1]
    img = cv2.resize(src, (width, round(src.shape[0] * scale)),
                     interpolation=cv2.INTER_LINEAR) if scale != 1 else src.copy()
    h, w = img.shape[:2]

    def px(x: float, y: float) -> tuple[int, int]:
        return int(x * w), int(y * h)

    cv2.line(img, (w // 2, 0), (w // 2, h), (80, 80, 80), 1)
    cv2.line(img, (0, h // 2), (w, h // 2), (80, 80, 80), 1)

    if debug:
        for d in result.detections:
            cv2.rectangle(img, px(d.x, d.y), px(d.x + d.w, d.y + d.h), GRAY, 1)
            _txt(img, f"{d.score:.2f}", px(d.x, d.y + d.h + 0.03), GRAY, 0.4)

    for t in result.tracks:
        is_target = t.id == result.target_id
        if not debug and not is_target and t.state != TrackState.CONFIRMED:
            continue
        x, y, bw, bh = t.box
        col = GREEN if is_target else STATE_COL.get(t.state, GRAY)
        thick = 3 if is_target else 1
        cv2.rectangle(img, px(x, y), px(x + bw, y + bh), col, thick)
        label = f"#{t.label if t.label is not None else '?'}"
        if debug:
            label += f" {t.state.value[:4]} {t.score:.2f} id{t.id}"
            vx, vy = t.velocity
            c0 = px(x + bw / 2, y + bh / 2)
            cv2.arrowedLine(img, c0, px(x + bw / 2 + vx * 0.25, y + bh / 2 + vy * 0.25),
                            YELLOW, 1, tipLength=0.3)
            if history and len(t.history) > 1:
                pts = np.array([px(a, b) for a, b in t.history], np.int32)
                cv2.polylines(img, [pts], False, col, 1)
        _txt(img, label, px(x, y - 0.01), col, 0.5)
        if is_target:
            n = px(*t.nose)
            cv2.circle(img, n, 4, col if t.matched else RED, -1)
            cv2.line(img, (w // 2, h // 2), n, col, 1)

    # status bar
    link = ("video-only" if status.get("disabled") else
            "OLD FIRMWARE" if status.get("old_firmware") else
            "ESP " + status.get("esp_state", "-") if status.get("alive") else
            "link DOWN" if not status.get("connected") else "no STATUS")
    esp_armed = status.get("esp_armed", False)
    armed_txt = "ARMED" if esp_armed else ("ARMING..." if armed_ui else "DISARMED")
    col = GREEN if esp_armed else RED
    cv2.rectangle(img, (0, 0), (w - 1, h - 1), col, 2 if esp_armed else 5)
    (tw, _), _ = cv2.getTextSize(armed_txt, FONT, 0.8, 2)
    _txt(img, armed_txt, (w - tw - 12, 30), col, 0.8, 2)
    _txt(img, link, (10, 24), WHITE if status.get("alive") else ORANGE, 0.55)
    if result.error is not None:
        _txt(img, f"dx {result.error[0]:+.3f}  dy {result.error[1]:+.3f}", (10, 46), WHITE)
    elif result.target_id is not None:
        name = next((f"#{t.label}" for t in result.tracks if t.id == result.target_id), "")
        _txt(img, f"target {name} not visible (ESP holds)", (10, 46), ORANGE)
    else:
        _txt(img, "no target", (10, 46), ORANGE)
    if result.kicking:
        _txt(img, "KICK", (10, 68), YELLOW, 0.6, 2)

    lines = stage_lines if debug else stage_lines[:1]
    for i, line in enumerate(lines):
        _txt(img, line, (10, h - 12 - 18 * (len(lines) - 1 - i)), WHITE, 0.45)
    return img
