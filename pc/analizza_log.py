#!/usr/bin/env python3
"""Analizza il CSV di face_tracker.py --log: risposta al gradino.

Per ogni asse trova i "gradini" (il naso salta di colpo lontano dal centro:
|raw| supera SOGLIA dopo essere stato sotto SOGLIA_BASSA) e misura, finche' la
testa insegue:
  - picco:       errore massimo raggiunto subito dopo il salto
  - overshoot:   quanto l'errore cambia segno oltre lo zero (testa passata oltre)
  - assestamento: secondi dall'inizio del gradino a |raw| < BANDA e restarci

Uso:  python analizza_log.py log.csv
"""

import csv
import sys

SOGLIA = 0.30        # |errore| che conta come "gradino"
SOGLIA_BASSA = 0.15  # prima del gradino l'errore doveva essere sotto questo
BANDA = 0.08         # "centrato" = |errore| sotto questa soglia
RESTA_S = 0.30       # ...e restarci almeno per tanto
FINESTRA_S = 3.0     # quanto guardare dopo l'inizio del gradino


def carica(path):
    righe = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["face"] == "1":
                righe.append((float(r["t_s"]), float(r["raw_dx"]), float(r["raw_dy"])))
    return righe


def gradini(serie, idx):
    """Indici (nella serie) dove l'asse salta oltre SOGLIA partendo da vicino al centro."""
    out = []
    pronto = True
    for i, riga in enumerate(serie):
        v = abs(riga[idx])
        if pronto and v >= SOGLIA:
            out.append(i)
            pronto = False
        elif v < SOGLIA_BASSA:
            pronto = True
    return out


def analizza_gradino(serie, i0, idx):
    t0, v0 = serie[i0][0], serie[i0][idx]
    segno0 = 1 if v0 > 0 else -1
    picco = abs(v0)
    oltre = 0.0            # massimo errore dal lato opposto = overshoot
    t_centrato = None
    t_dentro = None
    for r in serie[i0:]:
        t, v = r[0], r[idx]
        if t - t0 > FINESTRA_S:
            break
        picco = max(picco, abs(v))
        if v * segno0 < 0:
            oltre = max(oltre, abs(v))
        if abs(v) < BANDA:
            if t_dentro is None:
                t_dentro = t
            if t - t_dentro >= RESTA_S and t_centrato is None:
                t_centrato = t_dentro - t0
        else:
            t_dentro = None
    return picco, oltre, t_centrato


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return
    serie = carica(sys.argv[1])
    if len(serie) < 10:
        print("troppo pochi campioni con faccia")
        return
    durata = serie[-1][0] - serie[0][0]
    print(f"{len(serie)} campioni con faccia in {durata:.1f} s "
          f"(~{len(serie) / durata:.0f} Hz)\n")
    for nome, idx in (("pan  (dx)", 1), ("tilt (dy)", 2)):
        gs = gradini(serie, idx)
        print(f"{nome}: {len(gs)} gradini")
        for k, i0 in enumerate(gs, 1):
            picco, oltre, ass = analizza_gradino(serie, i0, idx)
            ass_s = f"{ass:.2f} s" if ass is not None else "non si assesta"
            print(f"  #{k}  t={serie[i0][0]:6.2f}s  picco {picco:.2f}  "
                  f"overshoot {oltre:.2f}  assestamento {ass_s}")
        print()
    print("overshoot: errore dal lato opposto (0.10 ~ 4 gradi di sorpasso a FOV 85).")
    print("Se l'overshoot e' alto e l'assestamento lungo: abbassare i guadagni;")
    print("se l'assestamento e' lungo senza overshoot: alzarli.")


if __name__ == "__main__":
    main()
