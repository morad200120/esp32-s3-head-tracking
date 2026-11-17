"""filtering.py — la stabilizzazione del punto-naso (anti-jitter).

Due passi in serie (l'ordine conta):
  1. MEDIANA mobile sulle misure grezze: i salti isolati del keypoint
     (1-2 px di rumore) spariscano prima di entrare nel filtro;
  2. filtro ADATTIVO alla velocita' (One-Euro semplificato): a riposo liscia
     forte (punto fermo, niente micro-comandi), in movimento segue subito.

Espone anche la velocita' dell'errore (per l'anticipo di face_tracker).
"""

import time
from collections import deque

from . import config


class NoseStabilizer:
    def __init__(self) -> None:
        self._hist_x: deque[float] = deque(maxlen=config.MEDIAN_N)
        self._hist_y: deque[float] = deque(maxlen=config.MEDIAN_N)
        self.smooth_x = 0.0
        self.smooth_y = 0.0
        self._prev_t: float | None = None
        self._prev_sx = 0.0
        self._prev_sy = 0.0

    def reset(self) -> None:
        """Alla perdita della faccia: storia e derivata non valgono piu'."""
        self._hist_x.clear()
        self._hist_y.clear()
        self._prev_t = None

    def update(self, dx_raw: float, dy_raw: float) -> tuple[float, float, float, float]:
        """Una misura nuova -> (smooth_dx, smooth_dy, vx, vy).

        Le velocita' valgono 0 dopo una pausa (>0,2 s): la derivata di un
        buco non ha senso.
        """
        self._hist_x.append(dx_raw)
        self._hist_y.append(dy_raw)
        sx = sorted(self._hist_x)[len(self._hist_x) // 2]
        sy = sorted(self._hist_y)[len(self._hist_y) // 2]

        t_now = time.perf_counter()
        if self._prev_t is not None and 0.0 < t_now - self._prev_t < 0.2:
            dt = t_now - self._prev_t
            # alpha cresce con la velocita': fermo = liscio, veloce = reattivo
            speed = ((sx - self._prev_sx) ** 2 + (sy - self._prev_sy) ** 2) ** 0.5 / dt
        else:
            dt = 0.0
            speed = 0.0
        alpha = config.FILT_MIN + (config.FILT_MAX - config.FILT_MIN) \
            * speed / (speed + config.FILT_SPEED)
        self.smooth_x += alpha * (sx - self.smooth_x)
        self.smooth_y += alpha * (sy - self.smooth_y)

        if dt > 0.0:
            vx = (self.smooth_x - self._prev_sx) / dt
            vy = (self.smooth_y - self._prev_sy) / dt
        else:
            vx = vy = 0.0
        self._prev_t, self._prev_sx, self._prev_sy = \
            t_now, self.smooth_x, self.smooth_y
        return self.smooth_x, self.smooth_y, vx, vy


def apply_lead(smooth_x: float, smooth_y: float,
               vx: float, vy: float) -> tuple[float, float]:
    """Anticipo: comanda dove l'errore SARA' (LEAD_S piu' la sua velocita').
    Attivo SOLO nel centraggio fine (LEAD_ZONE): a errore grande la velocita'
    e' per lo' piu' la testa che sta arrivando, e estrapolarla fa sorpassare.
    """
    if (smooth_x ** 2 + smooth_y ** 2) ** 0.5 < config.LEAD_ZONE:
        return (max(-1.0, min(1.0, smooth_x + config.LEAD_S * vx)),
                max(-1.0, min(1.0, smooth_y + config.LEAD_S * vy)))
    return max(-1.0, min(1.0, smooth_x)), max(-1.0, min(1.0, smooth_y))
