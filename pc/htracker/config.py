"""config.py — TUTTE le tarature del tracker, in un posto solo.

Ogni valore ha la sua storia: i commenti dicono cosa muove e da dove viene
il numero. Cambia una cosa alla volta e guarda cosa succede in finestra.
"""

from pathlib import Path

# --- invio all'ESP32 ---
SEND_HZ = 120        # tetto all'invio: sopra i 60 fps della camera = si invia
                     # a OGNI frame (a 50: il filtro a 20 ms scartava un frame
                     # ogni tre e il movimento veniva a scatti)

# --- camera e video ---
ROTATE_180 = True    # camera montata a testa in giu': si raddrutta PRIMA del
                     # rilevamento, cosi' video e dx/dy restano coerenti
DET_MAX_W = 1280     # il RILEVAMENTO lavora al massimo a questa larghezza: il
                     # video si mostra a piena risoluzione (1080p), il naso si
                     # misura sul downscale — per un errore normalizzato basta
                     # e avanza, e il tracking resta quello tarato a 720p
FPS_MIN = 55         # sotto (frame distinti) la finestra avvisa: la camera da' 60
LUM_MIN = 25         # luminosita' media 0-255 sotto cui la finestra avvisa

# --- rilevamento (YuNet) ---
MODEL = Path(__file__).resolve().parent.parent / "face_detection_yunet_2023mar.onnx"
MIN_CONF = 0.5       # fiducia minima per MANTENERE il lock (0.5 e 0.7 trovano
                     # la faccia fino a ~7% di altezza frame; meno = piu' fantasmi)
MIN_FACE_H = 0.04    # altezza minima per MANTENERE (~19 px su 480)

# --- acquisizione del bersaglio (isteresi di rilevamento) ---
ACQ_FRAMES = 4       # frame CONSECUTIVI per acquisire: i fantasmi di YuNet
                     # durano un istante, una faccia vera resta (~70 ms)
ACQ_CONF = 0.7       # per ACQUISIRE serve piu' fiducia che per mantenere
ACQ_FACE_H = 0.07    # e una faccia piu' grande (~34 px): fuori cerca, vicino tiene

# --- stabilizzazione del naso (anti-jitter) ---
MEDIAN_N = 5         # mediana sulle ultime misure grezze: ammazza i salti
                     # isolati del keypoint prima del filtro
FILT_MIN = 0.04      # alpha del filtro a RIPOSO: piccolo = punto fermo
FILT_MAX = 0.55      # alpha in MOVIMENTO: grande = reattivo
FILT_SPEED = 0.25    # velocita' (unita'/s) a meta' strada tra i due alpha

# --- centraggio ---
DEADBAND = 0.012     # zona morta mostrata e applicata all'invio (~0,5 gradi):
                     # dentro, l'errore inviato vale zero
LEAD_S = 0.06        # ANTICIPO, SOLO per il centraggio fine: a errore grande
                     # estrapolare la velocita' = ordinare di arrivare oltre
LEAD_ZONE = 0.25     # sotto questo errore l'anticipo agisce; sopra, mai

# --- calci di prova (taratura misurabile) ---
KICK_AMP = 0.25      # ampiezza del calcio (errore finto, ~10 gradi di FOV)
KICK_S = 0.2         # durata del calcio, secondi
