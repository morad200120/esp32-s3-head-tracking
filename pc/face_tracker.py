#!/usr/bin/env python3
"""Face tracker lato PC — l'entry point che compone i moduli di htracker/.

Vede la faccia con la webcam (YuNet), misura lo scarto normalizzato dx, dy in
[-1, 1] del NASO rispetto al centro dell'immagine, lo stabilizza (mediana +
filtro adattivo) e lo manda all'ESP32 come righe "D <dx> <dy>". Il PC NON
decide gli angoli: misura soltanto (architettura del progetto).

Uso:
    python face_tracker.py                  # solo video, senza ESP32
    python face_tracker.py --port COM7      # completo: invia all'ESP32
    python face_tracker.py --camera 0       # scegli la webcam
    python face_tracker.py --log g.csv      # registra per tools/analizza_calci.py

Tasti: Q esci · X/Y calcio di prova · TAB scorri le facce · CLIC seleziona ·
F schermo intero.
La qualita' del video dipende dalla RISOLUZIONE DI CATTURA (--width/--height,
default 1280x720): la finestra la scala, non la migliora.
Chiudi il monitor ESP-IDF prima di usare --port (la COM non si condivide).
"""

import argparse
import time

import cv2
import serial

from htracker import config
from htracker.camera import FrameStats, open_camera
from htracker.filtering import NoseStabilizer, apply_lead
from htracker.hud import draw_alerts, draw_cross, draw_face, draw_footer, draw_nose
from htracker.serial_link import EspLink
from htracker.vision import Face, FaceDetector

WINDOW = "head tracking - Q per uscire"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Head tracking — lato PC")
    parser.add_argument("--port", default=None,
                        help="COM dell'ESP32 (es. COM7); senza = solo video")
    parser.add_argument("--camera", type=int, default=1,
                        help="indice webcam (default 1 = IMX678)")
    parser.add_argument("--width", type=int, default=1280,
                        help="risoluzione di CATTURA (la finestra la scala con F): "
                             "640x480, 1280x720 (default), 1920x1080")
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--log", default=None, metavar="FILE.csv",
                        help="registra per analizza_calci.py")
    return parser.parse_args()


def pick_face(faces: list[Face], last_nose_px, clicks: list, cycle: bool) -> Face | None:
    """Le regole di selezione: continuita' (o la piu' grande all'aggancio),
    poi i comandi umani — clic dentro una faccia, o TAB per scorrerle."""
    if not faces:
        return None
    if last_nose_px is not None:
        best = min(faces, key=lambda f: (f.nose_x - last_nose_px[0]) ** 2
                                   + (f.nose_y - last_nose_px[1]) ** 2)
    else:
        best = max(faces, key=lambda f: f.w * f.h)

    while clicks:                      # il clic: comando esplicito, vince lui
        cx, cy = clicks.pop(0)
        for f in faces:
            if f.contains(cx, cy):
                print(f"selezione: faccia a ({f.nose_x:.0f},{f.nose_y:.0f})")
                return f
    if cycle and len(faces) > 1:       # TAB: la faccia dopo quella corrente
        idx = faces.index(best)
        nxt = faces[(idx + 1) % len(faces)]
        print(f"TAB: faccia a ({nxt.nose_x:.0f},{nxt.nose_y:.0f})")
        return nxt
    return best


def main() -> None:
    args = parse_args()
    log_f = open(args.log, "w", encoding="utf-8") if args.log else None
    if log_f:
        log_f.write("t_s,face,raw_dx,raw_dy,sent_dx,sent_dy,kick\n")

    link = None
    if args.port:
        try:
            link = EspLink(args.port)
        except serial.SerialException as exc:
            print(f"ERRORE: seriale {args.port} non apribile ({exc}).")
            print("Causa tipica: il monitor ESP-IDF e' ancora aperto.")
            print("Continuo in modalita' VIDEO-ONLY (nessun invio all'ESP32).")

    cap = open_camera(args.camera, args.width, args.height)
    detector = FaceDetector()
    stab = NoseStabilizer()
    stats = FrameStats()

    clicks: list[tuple[int, int]] = []   # clic pendenti dalla finestra
    fullscreen = False
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)   # ridimensionabile: F = intero
    cv2.setMouseCallback(
        WINDOW, lambda e, x, y, f, p: clicks.append((x, y))
        if e == cv2.EVENT_LBUTTONDOWN else None)

    last_nose = None     # (px) il naso seguito: da' la continuita'
    lost_since = None    # da quando la faccia manca (per la grazia)
    seen = 0             # frame consecutivi con faccia (prova di acquisizione)
    # valori per il pannello: sopravvivono al frame senza faccia
    hud_dx = hud_dy = hud_dist = hud_err = 0.0
    hud_conf = 0.0
    kick_until = 0.0
    kick_axis = "x"
    last_send = 0.0
    last_log = 0.0
    t_start = time.perf_counter()

    while True:
        ok, frame = cap.read()
        if not ok:
            print("webcam chiusa")
            break
        if config.ROTATE_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        h, w = frame.shape[:2]
        stats.mark(frame)
        draw_cross(frame)

        # --- rilevamento e cancelli dinamici ---
        faces = detector.detect(frame)
        min_conf, min_h = detector.gates(tracking=last_nose is not None)
        cand = [f for f in faces if f.score >= min_conf and f.h >= min_h * h]

        top_text = ""
        tracked = None
        if cand:
            chosen = pick_face(cand, last_nose, clicks, cycle=False)
            for f in cand:
                draw_face(frame, f, f is chosen)

            if last_nose is None:
                seen += 1
                if seen < config.ACQ_FRAMES:
                    top_text = f"verifica {seen}/{config.ACQ_FRAMES}"
                else:
                    tracked = chosen
            else:
                tracked = chosen
        else:
            seen = 0

        if tracked is None:
            if not cand:
                top_text = top_text or "no face"
                # GRAZIA: la selezione sopravvive mezzo secondo agli sfarfallii
                # di un frame (fiducia che cala per un istante). Senza, TAB e
                # CLIC morivano al primo singhiozzo e la regola "la piu'
                # grande" riportava la selezione sulla faccia originale.
                t_lost = time.perf_counter()
                if lost_since is None:
                    lost_since = t_lost
                if t_lost - lost_since > config.LOST_GRACE_S:
                    last_nose = None       # persa davvero: si riparte dalla piu' grande
                    stab.reset()
                if log_f:
                    log_f.write(f"{t_lost - t_start:.4f},0,,,,,\n")
        else:
            lost_since = None
            last_nose = (tracked.nose_x, tracked.nose_y)
            face = tracked
            dx_raw = 2.0 * face.nose_x / w - 1.0
            dy_raw = 2.0 * face.nose_y / h - 1.0

            # --- stabilizzazione e anticipo ---
            sx, sy, vx, vy = stab.update(dx_raw, dy_raw)
            lx, ly = apply_lead(sx, sy, vx, vy)
            dx = lx if abs(lx) > config.DEADBAND else 0.0
            dy = ly if abs(ly) > config.DEADBAND else 0.0

            # --- calcio di prova ---
            t_now = time.perf_counter()
            kicking = t_now < kick_until
            if kicking:
                if kick_axis == "x":
                    dx = max(-1.0, min(1.0, dx + config.KICK_AMP))
                else:
                    dy = max(-1.0, min(1.0, dy + config.KICK_AMP))

            if log_f:
                log_f.write(f"{t_now - t_start:.4f},1,{dx_raw:.4f},{dy_raw:.4f},"
                            f"{dx:.4f},{dy:.4f},{(kick_axis if kicking else '')}\n")

            # --- HUD del naso seguito ---
            nose_px = int(face.nose_x), int(face.nose_y)
            err_mod = (sx ** 2 + sy ** 2) ** 0.5
            draw_nose(frame, nose_px, err_mod < config.DEADBAND)
            hud_dx, hud_dy = dx, dy
            hud_err = err_mod
            hud_conf = face.score
            hud_dist = ((face.nose_x - w / 2) ** 2
                        + (face.nose_y - h / 2) ** 2) ** 0.5

            # --- invio ---
            if link and (t_now - last_send) >= 1.0 / config.SEND_HZ:
                if t_now - last_log >= 1.0:   # battito: una riga al secondo
                    last_log = t_now
                    print(f"D {dx:+.3f} {dy:+.3f} (conf {face.score:.2f})")
                last_send = t_now
                link.send_error(dx, dy)

        if link:
            for line in link.read_lines():
                if line.startswith(("E", "S")):
                    print(line)

        # --- pannello metriche: sempre presente, con i valori correnti ---
        draw_footer(frame, stats,
                    dx=hud_dx, dy=hud_dy, dist_px=hud_dist, err_mod=hud_err,
                    conf=hud_conf, n_faces=len(cand) if cand else 0,
                    face_seen=hud_conf > 0.0)
        draw_alerts(frame, stats, top_text)
        cv2.imshow(WINDOW, frame)

        key = cv2.pollKey() & 0xFF
        if key == ord("q"):
            break
        if key == ord("f"):                         # F: schermo intero
            fullscreen = not fullscreen
            cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                  cv2.WINDOW_FULLSCREEN if fullscreen
                                  else cv2.WINDOW_NORMAL)
        if key == 9 and cand:                       # TAB: scorri le facce
            nxt = pick_face(cand, last_nose, [], cycle=True)
            if nxt is not None:
                last_nose = (nxt.nose_x, nxt.nose_y)   # comando umano: segue
                seen = config.ACQ_FRAMES                # subito, senza prova
        if key in (ord("x"), ord("y")):
            kick_axis = chr(key)
            kick_until = time.perf_counter() + config.KICK_S
            print(f"calcio {kick_axis} ({config.KICK_AMP:+.2f} "
                  f"per {config.KICK_S:.1f} s) — stai fermo")

    cap.release()
    cv2.destroyAllWindows()
    if link:
        link.close()
    if log_f:
        log_f.close()


if __name__ == "__main__":
    main()
