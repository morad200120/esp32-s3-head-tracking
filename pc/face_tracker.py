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

SEND_HZ = 50          # ritmo dell'invio all'ESP32: 50 = il ritmo del suo loop
                      # di controllo; piu' in la' il loop non ha bocca per di piu'
RUOTA_180 = True      # camera montata a testa in giu': l'immagine si raddrutta
                      # PRIMA del rilevamento, cosi' video e dx/dy restano coerenti
MIN_CONF = 0.7        # sotto questa fiducia il rilevamento non conta (0.6 lasciava
                      # passare falsi positivi: pugni, oggetti tondeggianti)
MIN_FACE_H = 0.06     # frazione minima di ALTEZZA frame per una faccia credibile:
                      # una faccia da scrivania la supera, un pugno lontano no
MODEL = Path(__file__).resolve().parent / "blaze_face_short_range.tflite"


def main() -> None:
    parser = argparse.ArgumentParser(description="Head tracking — lato PC")
    parser.add_argument("--port", default=None, help="COM dell'ESP32 (es. COM7); senza = solo video")
    parser.add_argument("--camera", type=int, default=0, help="indice webcam (default 0)")
    parser.add_argument("--width", type=int, default=640,
                        help="larghezza frame; coppie valide della camera: "
                             "640x480, 1280x720, 1920x1080, 2560x1440, 3840x2160")
    parser.add_argument("--height", type=int, default=480, help="altezza frame (default 480)")
    args = parser.parse_args()

    if not MODEL.exists():
        print(f"manca il modello {MODEL.name} accanto allo script")
        return

    ser = None
    if args.port:
        ser = serial.Serial(args.port, 115200, timeout=0.01)
        print(f"seriale aperta su {args.port} — chiudi con Q nella finestra video")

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
            # a parita' di rilevamento, la faccia piu' grande e' la piu' vicina
            best = max(result.detections,
                       key=lambda d: d.bounding_box.width * d.bounding_box.height)
            bb = best.bounding_box                # coordinate in PIXEL
            score = best.categories[0].score if best.categories else 0.0

            # Filtro anti-falsi-positivi: pugni e oggetti lontani danno box
            # piccoli; una faccia da distanza scrivania no.
            if bb.height < MIN_FACE_H * h:
                cv2.rectangle(frame, (bb.origin_x, bb.origin_y),
                              (bb.origin_x + bb.width, bb.origin_y + bb.height),
                              (0, 200, 255), 1)
                cv2.putText(frame, "box piccolo: scartato", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
            else:
                cx = (bb.origin_x + bb.width / 2.0) / w      # 0..1
                cy = (bb.origin_y + bb.height / 2.0) / h
                dx = 2.0 * cx - 1.0                    # -1..1, >0 = faccia a destra
                dy = 2.0 * cy - 1.0                    # >0 = faccia in basso nell'immagine

                cv2.rectangle(frame, (bb.origin_x, bb.origin_y),
                              (bb.origin_x + bb.width, bb.origin_y + bb.height),
                              (0, 255, 0), 2)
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
        else:
            cv2.putText(frame, "no face", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # echi e stato dall'ESP32: li dreniamo e stampiamo
        if ser:
            while ser.in_waiting:
                line = ser.readline().decode(errors="ignore").strip()
                if line.startswith(("E", "S")):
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


if __name__ == "__main__":
    main()
