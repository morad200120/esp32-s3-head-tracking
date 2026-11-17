#!/usr/bin/env python3
"""Face tracker lato PC — T4+T5 del progetto head tracking.

Vede la faccia con la webcam (YuNet di OpenCV, cv2.FaceDetectorYN), misura
lo scarto normalizzato dx, dy in [-1, 1] del NASO rispetto al centro
dell'immagine, e lo manda all'ESP32 sulla seriale come righe "D <dx> <dy>".
L'ESP stampa righe di stato "S ..." e diagnostica "X ..." a 1 Hz, che qui
vengono lette e mostrate NELLA FINESTRA (stato TRK/HOLD e posizioni).

Il punto del naso e' stabilizzato in due passi (anti-jitter):
  1. MEDIANA mobile sulle ultime misure grezze: i salti isolati del
     keypoint (1-2 px di rumore) spariscano prima di entrare nel filtro;
  2. filtro ADATTIVO alla velocita' (One-Euro semplificato): a riposo liscia
     forte (punto fermo, niente micro-comandi), in movimento segue subito.
Il PC NON decide gli angoli: misura soltanto (architettura del progetto).

Uso:
    python face_tracker.py                  # solo video: prova T4 senza ESP32
    python face_tracker.py --port COM7      # completo: invia anche all'ESP32
    python face_tracker.py --camera 0       # scegli la webcam (default 1 = IMX678)
    python face_tracker.py --log g.csv      # registra per analizza_calci.py
Tasti: Q esci · X calcio di prova su dx · Y calcio su dy · TAB scorre le facce.
CLIC su una faccia = selezionala come bersaglio (bypassa la verifica: comando
umano esplicito). Tutte le facce hanno il rettangolo; quella seguita e' verde.
Chiudi il monitor ESP-IDF prima di usare --port (la COM non si condivide).
"""

import argparse
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import cv2
import serial

SEND_HZ = 120         # tetto all'invio: sopra i 60 fps della camera = si invia a OGNI
                      # frame (prima 50: con frame ogni 16.7 ms il filtro a 20 ms ne
                      # scartava uno su tre, comandi a 33 ms e movimento a scatti)
RUOTA_180 = True      # camera montata a testa in giu': l'immagine si raddrutta
                      # PRIMA del rilevamento, cosi' video e dx/dy restano coerenti
MIN_CONF = 0.5        # fiducia minima YuNet. Misurato su frame veri: a 0.5 e 0.7
                      # trova la faccia fino a ~7% di altezza frame; piu' basso
                      # = piu' falsi positivi
MIN_FACE_H = 0.04     # frazione minima di ALTEZZA frame per una faccia credibile
                      # (~19 px su 480): YuNet la trova ancora ~2 volte su 3
ACQ_FRAMES = 4        # frame CONSECUTIVI per acquisire il bersaglio: i fantasmi
                      # di YuNet (pattern della stanza durante lo sweep) durano
                      # un istante, una faccia vera resta inquadra
ACQ_CONF = 0.7        # isteresi di fiducia: per ACQUISIRE serve piu' che per
ACQ_FACE_H = 0.07     # MANTENERE — e anche una faccia piu' grande (~34 px)
LEAD_S = 0.06         # ANTICIPO, SOLO per il centraggio fine (vedi LEAD_ZONE):
                      # a errore grande estrapolare la velocita' significa
                      # ordinare di arrivare OLTRE il bersaglio -> sorpasso e
                      # faccia fuori campo nei movimenti veloci.
LEAD_ZONE = 0.25      # sotto questo errore l'anticipo agisce; sopra, mai
DEADBAND = 0.012      # zona morta MOSTRATA a video (quella che comanda e'
                      # kDeadband nel firmware, stesso valore): dentro il cerchio
                      # la testa si considera centrata
FPS_MIN = 55          # sotto questo la finestra avvisa (la camera da' 60)
KICK_AMP = 0.25       # ampiezza del calcio di prova (errore finto, ~10 gradi di FOV)
KICK_S = 0.2          # durata del calcio
LUM_MIN = 25          # luminosita' media 0-255 sotto cui la finestra avvisa

# --- stabilizzazione del naso (anti-jitter) ---
MEDIAN_N = 5          # mediana sulle ultime 5 misure grezze: ammazza i salti
                      # isolati del keypoint prima del filtro
FILT_MIN = 0.04       # alpha del filtro a RIPOSO: piccolo = punto ben fermo
FILT_MAX = 0.55       # alpha in MOVIMENTO veloce: grande = reattivo
FILT_SPEED = 0.25     # velocita' (unita'/s) a meta' strada tra i due alpha

# YuNet (OpenCV, 227 KB). Sostituisce BlazeFace "short range", che con la camera
# a 640x480 perde la faccia sotto ~12% di altezza frame (~60 px): misurato,
# YuNet arriva al ~5%. Costa ~6 ms a frame invece di ~2.
MODEL = Path(__file__).resolve().parent / "face_detection_yunet_2023mar.onnx"
# Colonne di una riga YuNet: x, y, w, h, (5 punti x,y: occhi, NASO, bocca), score.
# Il naso e' alle colonne 8-9 e la fiducia alla 14.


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
        log_f.write("t_s,face,raw_dx,raw_dy,sent_dx,sent_dy,kick\n")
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

    # Dimensione frame fissata a quella negoziata dalla camera dopo l'apertura:
    # YuNet vuole la dimensione d'ingresso dichiarata in anticipo.
    detector = None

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
    kick_until = 0.0      # fino a quando dura il calcio di prova (perf_counter)
    kick_axis = "x"
    rx_buf = b""          # byte ricevuti dall'ESP32 non ancora chiusi da '\n'
    last_log = 0.0
    last_nose = None     # ultimo naso visto (px): da' continuita' al tracciamento
    smooth_dx = 0.0
    smooth_dy = 0.0
    prev_t = None        # istante dell'ultima misura valida: serve a LEAD_S
    prev_sx = 0.0
    prev_sy = 0.0
    hist_x = deque(maxlen=MEDIAN_N)   # ultime misure GREZZE per la mediana
    hist_y = deque(maxlen=MEDIAN_N)
    seen_frames = 0                   # frame consecutivi con faccia (acquisizione)
    ui_click = []                     # clic pendenti [(x, y)] dalla finestra
    cicla = False                     # TAB: passa alla faccia successiva
    frames = 0
    distinct = 0          # frame diversi dal precedente (vedi miniatura nel ciclo)
    prev_thumb = None
    fps_real = 0.0
    fps_t0 = time.time()
    fps = 0.0
    lum = 255.0       # finche' non c'e' la prima misura non si avvisa
    ms_read = 0.0     # strumentazione: ms di lettura frame e di rilevamento,
    ms_det = 0.0      # per capire chi tiene basso il fps

    cv2.namedWindow("head tracking - Q per uscire")
    cv2.setMouseCallback("head tracking - Q per uscire",
                         lambda e, x, y, f, p: ui_click.append((x, y))
                         if e == cv2.EVENT_LBUTTONDOWN else None)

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

        t1 = time.perf_counter()
        h, w = frame.shape[:2]
        # Frame distinto dal precedente? Miniatura 64x48 presa PRIMA di disegnare
        # sul frame: se la camera ripete lo stesso frame, le letture/s mentono.
        thumb = cv2.resize(frame, (64, 48), interpolation=cv2.INTER_AREA)
        if prev_thumb is None or not (thumb == prev_thumb).all():
            distinct += 1
        prev_thumb = thumb
        if detector is None:
            detector = cv2.FaceDetectorYN.create(str(MODEL), "", (w, h), MIN_CONF, 0.3, 5000)
        _, faces = detector.detect(frame)
        # Forma comune che usa il resto del ciclo: box, naso in pixel, fiducia
        detections = []
        for r in (faces if faces is not None else []):
            box = SimpleNamespace(origin_x=int(r[0]), origin_y=int(r[1]),
                                  width=int(r[2]), height=int(r[3]))
            detections.append(SimpleNamespace(
                bounding_box=box,
                nose=(float(r[8]), float(r[9])),
                score=float(r[14])))
        result = SimpleNamespace(detections=detections)
        ms_det = (time.perf_counter() - t1) * 1000.0

        cv2.line(frame, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
        cv2.line(frame, (0, h // 2), (w, h // 2), (90, 90, 90), 1)

        if result.detections:
            # Cancelli DINAMICI: per acquisire il bersaglio servono piu' fiducia
            # e piu' faccia che per mantenerlo (isteresi di rilevamento).
            min_h = ACQ_FACE_H if last_nose is None else MIN_FACE_H
            min_conf = ACQ_CONF if last_nose is None else MIN_CONF
            cand = []
            for d in result.detections:
                bb = d.bounding_box
                if bb.height < min_h * h or d.score < min_conf:
                    continue
                nx, ny = d.nose       # punta del naso, gia' in pixel
                cand.append((nx, ny, bb, d))

            if not cand:
                seen_frames = 0
                cv2.putText(frame, "no face", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            else:
                if last_nose is not None:
                    nx, ny, bb, det = min(
                        cand, key=lambda c: (c[0] - last_nose[0]) ** 2
                        + (c[1] - last_nose[1]) ** 2)
                else:
                    nx, ny, bb, det = max(
                        cand, key=lambda c: c[2].width * c[2].height)

                # SELEZIONE UMANA: clic su una faccia (bypassa la verifica:
                # e' un comando esplicito) oppure TAB per scorrerle.
                while ui_click:
                    cx, cy = ui_click.pop(0)
                    for ax, ay, abb, _ in cand:
                        if (abb.origin_x <= cx <= abb.origin_x + abb.width
                                and abb.origin_y <= cy <= abb.origin_y + abb.height):
                            nx, ny, bb, det = ax, ay, abb, _
                            last_nose = (ax, ay)
                            print(f"selezione: faccia a ({ax:.0f},{ay:.0f})")
                            break
                if cicla:
                    cicla = False
                    if len(cand) > 1:
                        if last_nose is None:
                            base = 0
                        else:
                            diste = [(c[0] - last_nose[0]) ** 2
                                     + (c[1] - last_nose[1]) ** 2 for c in cand]
                            base = diste.index(min(diste))
                        nx, ny, bb, det = cand[(base + 1) % len(cand)]
                        last_nose = (nx, ny)
                        print(f"TAB: faccia a ({nx:.0f},{ny:.0f})")

                # tutte le facce: rettangolo tenue; quella seguita verra'
                # ridisegnata verde e spessa piu' sotto
                for ax, ay, abb, _ in cand:
                    cv2.rectangle(frame, (abb.origin_x, abb.origin_y),
                                  (abb.origin_x + abb.width,
                                   abb.origin_y + abb.height),
                                  (0, 200, 255), 1)

                # ACQUISIZIONE: senza un naso gia' tracciato, il bersaglio va
                # confermato per ACQ_FRAMES frame consecutivi. I fantasmi di
                # YuNet non sopravvivono; la faccia vera passa in ~70 ms.
                if last_nose is None:
                    seen_frames += 1
                    if seen_frames < ACQ_FRAMES:
                        cv2.rectangle(frame, (bb.origin_x, bb.origin_y),
                                      (bb.origin_x + bb.width, bb.origin_y + bb.height),
                                      (0, 200, 255), 1)
                        cv2.putText(frame, f"verifica {seen_frames}/{ACQ_FRAMES}",
                                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                    (0, 200, 255), 2)
                        cv2.imshow("head tracking - Q per uscire", frame)
                        if cv2.pollKey() & 0xFF == ord("q"):
                            break
                        continue
                last_nose = (nx, ny)
                score = det.score

                # --- stabilizzazione, passo 1: MEDIANA sulle grezze ---
                dx_raw = 2.0 * nx / w - 1.0        # -1..1, >0 = naso a destra
                dy_raw = 2.0 * ny / h - 1.0
                hist_x.append(dx_raw)
                hist_y.append(dy_raw)
                sx = sorted(hist_x)[len(hist_x) // 2]
                sy = sorted(hist_y)[len(hist_y) // 2]

                # --- passo 2: filtro ADATTIVO alla velocita' (1-euro) ---
                # A riposo alpha ~ FILT_MIN: il punto sta fermo e il jitter non
                # diventa comando. In movimento alpha cresce: reattivita'.
                t_now = time.perf_counter()
                if prev_t is not None and 0.0 < t_now - prev_t < 0.2:
                    dt = t_now - prev_t
                    speed = ((sx - prev_sx) ** 2 + (sy - prev_sy) ** 2) ** 0.5 / dt
                else:
                    dt = 0.0
                    speed = 0.0
                alpha = FILT_MIN + (FILT_MAX - FILT_MIN) * speed / (speed + FILT_SPEED)
                smooth_dx += alpha * (sx - smooth_dx)
                smooth_dy += alpha * (sy - smooth_dy)

                # Anticipo: velocita' dell'errore tra due misure consecutive.
                # Se l'errore sta calando (la testa sta arrivando) il comando
                # si riduce PRIMA di arrivare: e' cio' che evita lo sforamento.
                if dt > 0.0:
                    vx = (smooth_dx - prev_sx) / dt
                    vy = (smooth_dy - prev_sy) / dt
                else:
                    vx = vy = 0.0
                prev_t, prev_sx, prev_sy = t_now, smooth_dx, smooth_dy
                # Anticipo attivo solo nel centraggio fine: in caccia grossa
                # (errore oltre LEAD_ZONE) la velocita' e' per lo' piu' la testa
                # che sta arrivando: estrapolarla = sorpasso garantito.
                if (smooth_dx ** 2 + smooth_dy ** 2) ** 0.5 < LEAD_ZONE:
                    lead_dx = max(-1.0, min(1.0, smooth_dx + LEAD_S * vx))
                    lead_dy = max(-1.0, min(1.0, smooth_dy + LEAD_S * vy))
                else:
                    lead_dx = max(-1.0, min(1.0, smooth_dx))
                    lead_dy = max(-1.0, min(1.0, smooth_dy))
                dx = lead_dx if abs(lead_dx) > DEADBAND else 0.0
                dy = lead_dy if abs(lead_dy) > DEADBAND else 0.0

                # CALCIO di prova (tasti x / y): per KICK_S secondi si somma
                # un errore finto a un asse. La testa si sposta di qualche grado e
                # poi l'anello la riporta sul naso: un gradino identico a ogni
                # prova, senza che la persona si muova. Nel log la colonna "kick"
                # lo segna, cosi' l'analisi sa quando e' partito.
                kick_on = time.perf_counter() < kick_until
                if kick_on:
                    if kick_axis == "x":
                        dx = max(-1.0, min(1.0, dx + KICK_AMP))
                    else:
                        dy = max(-1.0, min(1.0, dy + KICK_AMP))

                if log_f:
                    log_f.write(f"{t_now - t_start:.4f},1,{dx_raw:.4f},{dy_raw:.4f},"
                                f"{dx:.4f},{dy:.4f},{(kick_axis if kick_on else '')}\n")

                # --- HUD: cerchio della zona morta + punto colorato + linea al centro ---
                dentro = (smooth_dx ** 2 + smooth_dy ** 2) ** 0.5 < DEADBAND
                r_db = int(DEADBAND * w / 2)
                cv2.circle(frame, (w // 2, h // 2), r_db, (200, 200, 200), 1)
                colore_naso = (0, 255, 0) if dentro else (0, 0, 255)
                px_nose = int(nx), int(ny)
                cv2.circle(frame, px_nose, 4, colore_naso, -1)
                cv2.circle(frame, px_nose, 8, colore_naso, 1)

                # Linea naso->centro: SOLO geometria sulla faccia. Tutti i
                # numeri vivono impilati in basso a sinistra (angolo fisso),
                # mai sopra il volto.
                cv2.line(frame, (w // 2, h // 2), px_nose, colore_naso, 1)
                dist_px = ((nx - w / 2) ** 2 + (ny - h / 2) ** 2) ** 0.5
                err_mod = (smooth_dx ** 2 + smooth_dy ** 2) ** 0.5

                cv2.rectangle(frame, (bb.origin_x, bb.origin_y),
                              (bb.origin_x + bb.width, bb.origin_y + bb.height),
                              (0, 255, 0), 1)
                # i numeri in basso a sinistra, impilati: mai sul volto
                cv2.putText(frame, f"dx {dx:+.2f} dy {dy:+.2f} conf {score:.2f}",
                            (10, h - 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
                cv2.putText(frame, f"d {dist_px:.0f}px  e {err_mod:.2f}",
                            (10, h - 34), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colore_naso, 1)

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
            seen_frames = 0   # fantasma interrotto: la prova ricomincia
            prev_t = None     # alla riacquisizione niente derivata sporca
            hist_x.clear()    # e nemmeno mediana/filtro con storia vecchia
            hist_y.clear()
            if log_f:
                log_f.write(f"{time.perf_counter() - t_start:.4f},0,,,,,\n")
            cv2.putText(frame, "no face", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # echi e stato dall'ESP32: lettura NON bloccante; in console solo E/S.
        if ser:
            n = ser.in_waiting
            if n:
                rx_buf += ser.read(n)
                *righe, rx_buf = rx_buf.split(b"\n")
                for raw in righe:
                    line = raw.decode(errors="ignore").strip()
                    if line.startswith(("E", "S")):
                        print(line)
                rx_buf = rx_buf[-512:]     # un frammento senza newline non cresce all'infinito

        frames += 1
        now = time.time()
        if now - fps_t0 >= 1.0:
            fps = frames / (now - fps_t0)
            fps_real = distinct / (now - fps_t0)
            frames = 0
            distinct = 0
            fps_t0 = now
            lum = float(frame.mean())      # 1 volta al secondo: costo trascurabile
        cv2.putText(frame, f"{fps_real:.0f} fps",
                    (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        # Avvisi in finestra: con esposizione fissa gli fps dipendono dalla luce
        # e dal carico del PC, non dalla camera. Meglio vederlo che indovinarlo.
        # Si guardano i frame DISTINTI: la camera puo' consegnare 60 letture/s
        # ripetendo lo stesso frame (misurato con esposizione lunga).
        if fps_real and fps_real < FPS_MIN:
            cv2.putText(frame, f"FPS BASSI ({fps_real:.0f} distinti): luce, carico PC o camera", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        if lum < LUM_MIN:
            cv2.putText(frame, f"TROPPO SCURO (lum {lum:.0f}): serve piu' luce", (10, 58),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)

        cv2.imshow("head tracking - Q per uscire", frame)
        # pollKey non attende: waitKey(1) occupava ~6 ms a ciclo (misurato)
        key = cv2.pollKey() & 0xFF
        if key == ord("q"):
            break
        if key == 9:                             # TAB: scorri le facce
            cicla = True
        if key in (ord("x"), ord("y")):          # calcio di prova, vedi sopra
            kick_axis = chr(key)
            kick_until = time.perf_counter() + KICK_S
            print(f"calcio {kick_axis} ({KICK_AMP:+.2f} per {KICK_S:.1f} s) — stai fermo")

    cap.release()
    cv2.destroyAllWindows()
    if ser:
        ser.close()
    if log_f:
        log_f.close()


if __name__ == "__main__":
    main()
