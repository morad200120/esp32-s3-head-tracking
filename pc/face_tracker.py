#!/usr/bin/env python3
"""Face tracker lato PC — T4+T5 del progetto head tracking.

Vede la faccia con la webcam (MediaPipe Tasks API, modello BlazeFace corto
raggio), misura lo scarto normalizzato dx, dy in [-1, 1] rispetto al centro
dell'immagine, e lo manda all'ESP32 sulla seriale come righe "D <dx> <dy>".
L'ESP risponde con echi "E ..." e righe di stato "S ...", stampate qui.

Il PC NON decide gli angoli: misura soltanto (architettura del progetto).

Uso:
    python face_tracker.py                  # solo video: prova T4 senza ESP32
    python face_tracker.py --port COM7      # completo: invia anche all'ESP32
    python face_tracker.py --camera 1       # scegli la webcam (default 0)
Chiudi il monitor ESP-IDF prima di usare --port (la COM non si condivide).
"""

import argparse
import time
from pathlib import Path

import cv2
import serial
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

SEND_HZ = 50          # ritmo dell'invio all'ESP32: = ritmo del loop di controllo
                      # (meno ritardo possibile: il ritardo causa l'overshoot)
RUOTA_180 = True      # camera montata a testa in giu': l'immagine si raddrutta
                      # PRIMA del rilevamento, cosi' video e dx/dy restano coerenti
MIN_CONF = 0.7        # sotto questa fiducia il rilevamento non conta (0.6 lasciava
                      # passare falsi positivi: pugni, oggetti tondeggianti)
MIN_FACE_H = 0.06     # frazione minima di ALTEZZA frame per una faccia credibile:
                      # una faccia da scrivania la supera, un pugno lontano no
SMOOTH = 0.5          # EMA sullo scarto: piu' basso = meno ritardo = meno overshoot
DEADBAND = 0.06       # scarti sotto questa soglia = 0 (il firmware ha la sua, 0.05)
LEAD_S = 0.06         # secondi di anticipo: l'errore misurato e' in ritardo
                      # (camera+rilevamento+seriale+servo; ~50-100 ms e' una STIMA,
                      # non misurata), si comanda dove il naso SARA'.
                      # Alzare se sfora ancora, abbassare se vibra.
NOSE_INDEX = 2        # nei 6 keypoint di FaceDetector, il naso e' l'indice 2
MODEL = Path(__file__).resolve().parent / "blaze_face_short_range.tflite"


def main() -> None:
    parser = argparse.ArgumentParser(description="Head tracking — lato PC")
    parser.add_argument("--port", default=None, help="COM dell'ESP32 (es. COM7); senza = solo video")
    parser.add_argument("--camera", type=int, default=1, help="indice webcam (default 1 = IMX678)")
    parser.add_argument("--width", type=int, default=640,
                        help="larghezza frame; coppie valide della camera: "
                             "640x480, 1280x720, 1920x1080, 2560x1440, 3840x2160")
    parser.add_argument("--height", type=int, default=480, help="altezza frame (default 480)")
    parser.add_argument("--log", default=None, metavar="FILE.csv",
                        help="registra per ogni frame t, errore grezzo, filtrato e inviato "
                             "(per misurare overshoot e assestamento dopo un gradino)")
    args = parser.parse_args()

    log_f = open(args.log, "w", encoding="utf-8") if args.log else None
    if log_f:
        log_f.write("t_s,face,raw_dx,raw_dy,sent_dx,sent_dy\n")
    t_start = time.perf_counter()

    if not MODEL.exists():
        print(f"manca il modello {MODEL.name} accanto allo script")
        return

    ser = None
    if args.port:
        try:
            ser = serial.Serial(args.port, 115200, timeout=0.01)
            print(f"seriale aperta su {args.port} — chiudi con Q nella finestra video")
        except serial.SerialException as exc:
            print(f"ERRORE: seriale {args.port} non apribile ({exc}).")
            print("Causa tipica: il monitor ESP-IDF e' ancora aperto su quella porta.")
            print("Continuo in modalita' VIDEO-ONLY (nessun invio all'ESP32).")

    detector = mp_vision.FaceDetector.create_from_options(
        mp_vision.FaceDetectorOptions(
            base_options=mp_python.BaseOptions(model_asset_path=str(MODEL)),
            min_detection_confidence=MIN_CONF,
            running_mode=mp_vision.RunningMode.VIDEO,
        ))

    # MSMF + MJPG + richiesta esplicita FPS 60: la combinazione misurata a
    # ~59 fps con la IMX678 (sonda camera_probe.py). SENZA il set FPS 60,
    # Windows negozia 30; DSHOW invece non apre la camera per indice.
    cap = cv2.VideoCapture(args.camera, cv2.CAP_MSMF)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, 60)
    if not cap.isOpened():
        print(f"webcam {args.camera} non si apre: prova --camera 1")
        return

    # formato REALMENTE negoziato (non quello richiesto): se non e' MJPG
    # o la risoluzione e' scappata, e' da qui che si vede
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    print(f"camera: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x"
          f"{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} "
          f"{''.join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))} "
          f"@ {cap.get(cv2.CAP_PROP_FPS):.0f} fps richiesti")

    last_send = 0.0
    last_log = 0.0
    last_nose = None     # ultimo naso visto (px): da' continuita' al tracciamento
    smooth_dx = 0.0
    smooth_dy = 0.0
    prev_t = None        # istante dell'ultima misura valida: serve a LEAD_S
    prev_sx = 0.0
    prev_sy = 0.0
    frames = 0
    fps_t0 = time.time()
    fps = 0.0
    ms_read = 0.0     # strumentazione: ms di lettura frame e di rilevamento,
    ms_det = 0.0      # per capire chi tiene basso il fps
    ts_ms = 0         # timestamp crescente per la modalità VIDEO

    while True:
        t0 = time.perf_counter()
        ok, frame = cap.read()
        ms_read = (time.perf_counter() - t0) * 1000.0
        if not ok:
            print("webcam chiusa")
            break

        if RUOTA_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)   # raddrutta prima del
                                                         # rilevamento: dx e dy
                                                         # restano coerenti col video

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        t1 = time.perf_counter()
        ts_ms += 1
        result = detector.detect_for_video(
            mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts_ms)
        ms_det = (time.perf_counter() - t1) * 1000.0

        h, w = frame.shape[:2]
        cv2.line(frame, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
        cv2.line(frame, (0, h // 2), (w, h // 2), (90, 90, 90), 1)

        if result.detections:
            # Continuita' prima di tutto: se c'e' un naso tracciato, resta sulla
            # detection piu' vicina ad esso (uccide i salti verso falsi positivi
            # appariscenti); altrimenti parte dalla faccia piu' grande.
            cand = []
            for d in result.detections:
                bb = d.bounding_box
                if bb.height < MIN_FACE_H * h:
                    continue          # filtro anti-falsi-positivi (pugni lontani)
                if d.keypoints and len(d.keypoints) > NOSE_INDEX:
                    kp = d.keypoints[NOSE_INDEX]           # la punta del naso
                    nx = kp.x * w if kp.x <= 2.0 else kp.x
                    ny = kp.y * h if kp.y <= 2.0 else kp.y
                else:
                    nx = bb.origin_x + bb.width / 2.0
                    ny = bb.origin_y + bb.height / 2.0
                cand.append((nx, ny, bb, d))

            if not cand:
                cv2.putText(frame, "solo box piccoli: scartati", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
            else:
                if last_nose is not None:
                    nx, ny, bb, det = min(
                        cand, key=lambda c: (c[0] - last_nose[0]) ** 2
                        + (c[1] - last_nose[1]) ** 2)
                else:
                    nx, ny, bb, det = max(
                        cand, key=lambda c: c[2].width * c[2].height)
                last_nose = (nx, ny)
                score = det.categories[0].score if det.categories else 0.0

                # Scarto dal NASO (non dal centro del box: il box pulsa, il naso no)
                dx_raw = 2.0 * nx / w - 1.0        # -1..1, >0 = naso a destra
                dy_raw = 2.0 * ny / h - 1.0
                smooth_dx = SMOOTH * smooth_dx + (1.0 - SMOOTH) * dx_raw
                smooth_dy = SMOOTH * smooth_dy + (1.0 - SMOOTH) * dy_raw

                # Anticipo: velocita' dell'errore tra due misure consecutive.
                # Se l'errore sta calando (la testa sta arrivando) il comando
                # si riduce PRIMA di arrivare: e' cio' che evita lo sforamento.
                # Dopo una pausa (> 0.2 s) la derivata non ha senso: si azzera.
                t_now = time.perf_counter()
                if prev_t is not None and 0.0 < t_now - prev_t < 0.2:
                    dt = t_now - prev_t
                    vx = (smooth_dx - prev_sx) / dt
                    vy = (smooth_dy - prev_sy) / dt
                else:
                    vx = vy = 0.0
                prev_t, prev_sx, prev_sy = t_now, smooth_dx, smooth_dy
                lead_dx = max(-1.0, min(1.0, smooth_dx + LEAD_S * vx))
                lead_dy = max(-1.0, min(1.0, smooth_dy + LEAD_S * vy))
                dx = 0.0 if abs(lead_dx) < DEADBAND else lead_dx
                dy = 0.0 if abs(lead_dy) < DEADBAND else lead_dy

                if log_f:
                    log_f.write(f"{t_now - t_start:.4f},1,{dx_raw:.4f},{dy_raw:.4f},"
                                f"{dx:.4f},{dy:.4f}\n")

                cv2.rectangle(frame, (bb.origin_x, bb.origin_y),
                              (bb.origin_x + bb.width, bb.origin_y + bb.height),
                              (0, 255, 0), 1)
                cv2.circle(frame, (int(nx), int(ny)), 7, (0, 0, 255), 2)
                cv2.putText(frame, f"dx {dx:+.2f} dy {dy:+.2f} conf {score:.2f}",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

                now = time.time()
                if ser and (now - last_send) >= 1.0 / SEND_HZ:
                    # una riga al secondo nel terminale: prova del battito
                    # senza inondare la console
                    if now - last_log >= 1.0:
                        last_log = now
                        print(f"D {dx:+.3f} {dy:+.3f} (conf {score:.2f}, "
                              f"h {bb.height}px)")
                    last_send = now
                    ser.write(f"D {dx:.3f} {dy:.3f}\n".encode())
                    ser.flush()  # forza l'invio immediato
        else:
            last_nose = None
            prev_t = None     # alla riacquisizione niente derivata sporca
            if log_f:
                log_f.write(f"{time.perf_counter() - t_start:.4f},0,,,,\n")
            cv2.putText(frame, "no face", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # echi e stato dall'ESP32: li dreniamo e stampiamo
        if ser:
            while ser.in_waiting:
                line = ser.readline().decode(errors="ignore").strip()
                # "X" = diagnostica 1 Hz del firmware: senza, con la COM occupata
                # dal Python non c'e' modo di vederla
                if line.startswith(("E", "S", "X")):
                    print(line)

        frames += 1
        now = time.time()
        if now - fps_t0 >= 1.0:
            fps = frames / (now - fps_t0)
            frames = 0
            fps_t0 = now
        cv2.putText(frame, f"{fps:.0f} fps  cam {ms_read:.0f}ms  det {ms_det:.0f}ms",
                    (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

        cv2.imshow("head tracking - Q per uscire", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    if ser:
        ser.close()
    if log_f:
        log_f.close()


if __name__ == "__main__":
    main()
