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
# Risoluzione consigliata: 1280x720 — misurati 59 fps e, dettaglio che conta,
# il rumore NORMALIZZATO del naso si dimezza (1 px su 1280 vale la' meta' che
# su 640): punto piu' fermo E video piu' bello insieme.
ROTATE_180 = True    # camera montata a testa in giu': si raddrutta PRIMA del
                     # rilevamento, cosi' video e dx/dy restano coerenti
FPS_MIN = 55         # sotto (frame distinti) la finestra avvisa: la camera da' 60
LUM_MIN = 25         # luminosita' media 0-255 sotto cui la finestra avvisa

# --- rilevamento (YuNet) ---
# In un .exe (PyInstaller) i file dati vivono in sys._MEIPASS.
import sys as _sys
if getattr(_sys, "frozen", False):
    MODEL = Path(_sys._MEIPASS) / "face_detection_yunet_2023mar.onnx"
else:
    MODEL = Path(__file__).resolve().parent.parent / "face_detection_yunet_2023mar.onnx"
MIN_CONF = 0.5       # fiducia minima per MANTENERE il lock (0.5 e 0.7 trovano
                     # la faccia fino a ~7% di altezza frame; meno = piu' fantasmi)
MIN_FACE_H = 0.04    # altezza minima per MANTENERE (~19 px su 480)

# --- acquisizione del bersaglio (isteresi di rilevamento) ---
ACQ_FRAMES = 4       # frame CONSECUTIVI per acquisire: i fantasmi di YuNet
                     # durano un istante, una faccia vera resta (~70 ms)
ACQ_CONF = 0.7       # per ACQUISIRE serve piu' fiducia che per mantenere
ACQ_FACE_H = 0.07    # e una faccia piu' grande (~34 px): fuori cerca, vicino tiene
LOST_GRACE_S = 0.5   # grazia alla perdita: la selezione (anche scelta con TAB
                     # o CLIC) sopravvive mezzo secondo di sfarfallii; solo
                     # dopo si torna alla regola della faccia piu' grande

# --- stabilizzazione del naso (anti-jitter) ---
MEDIAN_N = 7         # mediana sulle ultime misure grezze: ammazza i salti
                     # isolati del keypoint prima del filtro (7: piu' solida
                     # di 5, costa ~2 frame di ritardo in piu')
FILT_MIN = 0.02      # alpha del filtro a RIPOSO: piccolo = punto fermo
                     # (abbassato da 0.04: il tremolio residuo segnalato)
FILT_MAX = 0.55      # alpha in MOVIMENTO: grande = reattivo
FILT_SPEED = 0.15    # velocita' (unita'/s) a meta' strada: piu' bassa =
                     # serve piu' velocita' reale prima di aprirsi

# --- centraggio ---
DEADBAND = 0.012     # zona morta mostrata e applicata all'invio (~0,5 gradi):
                     # dentro, l'errore inviato vale zero
LEAD_S = 0.06        # ANTICIPO, SOLO per il centraggio fine: a errore grande
                     # estrapolare la velocita' = ordinare di arrivare oltre
LEAD_ZONE = 0.25     # sotto questo errore l'anticipo agisce; sopra, mai

# --- calci di prova (taratura misurabile) ---
KICK_AMP = 0.25      # ampiezza del calcio (errore finto, ~10 gradi di FOV)
KICK_S = 0.2         # durata del calcio, secondi
