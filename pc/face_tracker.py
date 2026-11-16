#!/usr/bin/env python3
"""Face tracker lato PC — T4+T5 del progetto head tracking.

Vede la faccia con la webcam (MediaPipe), misura lo scarto normalizzato
dx, dy in [-1, 1] rispetto al centro dell'immagine, e lo manda all'ESP32
sulla seriale come righe "D <dx> <dy>". L'ESP risponde con echi "E ..." e
righe di stato "S ...", che qui vengono stampate.

Il PC NON decide gli angoli: misura soltanto (architettura del progetto).

Uso:
    python face_tracker.py                  # solo video: prova T4 senza ESP32
    python face_tracker.py --port COM7      # completo: invia anche all'ESP32
    python face_tracker.py --camera 1       # scegli la webcam (default 0)
Chiudi il monitor ESP-IDF prima di usare --port (la COM non si condivide).
"""

import argparse
import time

import cv2
import serial
import mediapipe as mp

SEND_HZ = 30          # ritmo dell'invio all'ESP32 (il loop di controllo gira a 50)


def main() -> None:
    parser = argparse.ArgumentParser(description="Head tracking — lato PC")
    parser.add_argument("--port", default=None, help="COM dell'ESP32 (es. COM7); senza = solo video")
    parser.add_argument("--camera", type=int, default=0, help="indice webcam (default 0)")
    parser.add_argument("--width", type=int, default=640)
    args = parser.parse_args()

    ser = None
    if args.port:
        ser = serial.Serial(args.port, 115200, timeout=0.01)
        print(f"seriale aperta su {args.port} — chiudi con Q nella finestra video")

    # model_selection=0: corta distanza (< 2 m) — il caso scrivania.
    detector = mp.solutions.face_detection.FaceDetection(
        model_selection=0, min_detection_confidence=0.6)

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    if not cap.isOpened():
        print(f"webcam {args.camera} non si apre: prova --camera 1")
        return

    last_send = 0.0
    frames = 0
    fps_t0 = time.time()
    fps = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("webcam chiusa")
            break

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = detector.process(rgb)

        h, w = frame.shape[:2]
        cv2.line(frame, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
        cv2.line(frame, (0, h // 2), (w, h // 2), (90, 90, 90), 1)

        if result.detections:
            # a parita' di fiducia, la faccia piu' grande e' quella piu' vicina
            best = max(result.detections,
                       key=lambda d: d.location_data.relative_bounding_box.width
                       * d.location_data.relative_bounding_box.height)
            box = best.location_data.relative_bounding_box
            cx = box.xmin + box.width / 2.0        # 0..1
            cy = box.ymin + box.height / 2.0
            dx = 2.0 * cx - 1.0                    # -1..1, >0 = faccia a destra
            dy = 2.0 * cy - 1.0                    # >0 = faccia in basso nell'immagine

            p1 = (int(box.xmin * w), int(box.ymin * h))
            p2 = (int((box.xmin + box.width) * w), int((box.ymin + box.height) * h))
            cv2.rectangle(frame, p1, p2, (0, 255, 0), 2)
            cv2.putText(frame, f"dx {dx:+.2f} dy {dy:+.2f}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            if ser and (time.time() - last_send) >= 1.0 / SEND_HZ:
                last_send = time.time()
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
        cv2.putText(frame, f"{fps:.0f} fps", (w - 90, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("head tracking — Q per uscire", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    if ser:
        ser.close()


if __name__ == "__main__":
    main()
