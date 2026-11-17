#!/usr/bin/env python3
"""Analizza il CSV di face_tracker.py --log dopo i CALCI di prova (tasti x / y).

Il calcio somma per 0,2 s un errore finto a un asse: la testa si sposta e poi
l'anello la riporta sul naso, che resta fermo. Nel log la colonna "kick" vale
"x" o "y" mentre il calcio e' attivo. Qui si misura, per ogni calcio, l'errore
REALE visto dalla camera (raw_dx / raw_dy):
  - spostamento: picco dell'errore dopo il calcio (quanto si e' mossa la testa)
  - sorpasso:    quanto l'errore passa dal lato opposto (testa oltre il naso)
  - assestamento: secondi dalla FINE del calcio a |errore| < BANDA e restarci
  - riposo:      errore medio nel secondo prima del calcio (precisione a riposo)

Uso:  python analizza_calci.py log.csv
"""

import csv
import sys

import numpy as np

BANDA = 0.05         # "centrato" = |errore| sotto questa soglia (~2 gradi)
RESTA_S = 0.30       # ...e restarci almeno per tanto
FINESTRA_S = 3.0     # quanto guardare dopo la fine del calcio


def carica(path):
    t, rx, ry, kick = [], [], [], []
    for r in csv.DictReader(open(path, newline="", encoding="utf-8")):
        if r["face"] != "1":
            continue
        t.append(float(r["t_s"]))
        rx.append(float(r["raw_dx"]))
        ry.append(float(r["raw_dy"]))
        kick.append(r.get("kick", ""))
    return np.array(t), np.array(rx), np.array(ry), np.array(kick)


def calci(kick, asse):
    """(inizio, fine) degli indici con kick == asse, uno per calcio."""
    out, i = [], 0
    while i < len(kick):
        if kick[i] == asse:
            j = i
            while j + 1 < len(kick) and kick[j + 1] == asse:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def analizza(t, e, i0, i1):
    riposo = e[(t >= t[i0] - 1.0) & (t < t[i0])]
    base = float(np.mean(riposo)) if len(riposo) > 5 else float("nan")
    seg = (t >= t[i1]) & (t <= t[i1] + FINESTRA_S)
    ts, es = t[seg], e[seg] - (base if base == base else 0.0)
    if len(es) < 5:
        return None
    k = int(np.argmax(np.abs(es)))
    picco = es[k]
    lato = 1 if picco > 0 else -1
    opposto = float(np.max(-lato * es[k:])) if k < len(es) else 0.0
    dentro = None
    ass = None
    for tt, v in zip(ts[k:], es[k:]):
        if abs(v) < BANDA:
            dentro = tt if dentro is None else dentro
            if tt - dentro >= RESTA_S:
                ass = dentro - t[i1]
                break
        else:
            dentro = None
    return base, abs(picco), max(opposto, 0.0), ass


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return
    t, rx, ry, kick = carica(sys.argv[1])
    if len(t) < 20:
        print("troppo pochi campioni con faccia")
        return
    for asse, nome, e, deg in (("x", "pan  (dx)", rx, 42.5), ("y", "tilt (dy)", ry, 31.9)):
        cs = calci(kick, asse)
        print(f"{nome}: {len(cs)} calci")
        res = [analizza(t, e, i0, i1) for i0, i1 in cs]
        res = [r for r in res if r]
        for n, (base, picco, opp, ass) in enumerate(res, 1):
            a = f"{ass:.2f} s" if ass is not None else "non si assesta"
            print(f"  #{n}  spostamento {picco:.2f} ({picco * deg:4.1f} gradi)  "
                  f"sorpasso {opp:.2f} ({opp * deg:4.1f} gradi)  assestamento {a}")
        if res:
            pk = np.median([r[1] for r in res])
            ov = np.median([r[2] for r in res])
            ok = [r[3] for r in res if r[3] is not None]
            print(f"  mediana: spostamento {pk:.2f}, sorpasso {ov:.2f} = {100 * ov / pk if pk else 0:.0f}% dello spostamento, "
                  f"assestamento {np.median(ok):.2f} s ({len(ok)}/{len(res)} si assestano)" if ok else
                  f"  mediana: spostamento {pk:.2f}, sorpasso {ov:.2f}; nessun calcio si assesta")
        print()
    print("sorpasso alto = guadagno troppo alto; assestamento lungo senza sorpasso = alzarlo.")


if __name__ == "__main__":
    main()
