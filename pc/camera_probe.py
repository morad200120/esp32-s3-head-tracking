#!/usr/bin/env python3
"""Sonda camera: prova backend x formato x risoluzione e riporta fps e formato
REALMENTE negoziati. Serve a scegliere la combo giusta per face_tracker."""

import time

import cv2


def probe(label, backend, fourcc, w, h, n=60):
    if backend is None:
        cap = cv2.VideoCapture(0)
    else:
        cap = cv2.VideoCapture(0, backend)
    if not cap.isOpened():
        print(f"{label:28}: NON SI APRE (camera occupata?)")
        return
    if fourcc is not None:
        cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)

    for _ in range(10):        # scarta i primi frame (avvio/decompressione)
        cap.read()

    t0 = time.perf_counter()
    letti = 0
    while letti < n:
        ok, _ = cap.read()
        if not ok:
            break
        letti += 1
    dt = time.perf_counter() - t0

    f = int(cap.get(cv2.CAP_PROP_FOURCC))
    nome = "".join(chr((f >> (8 * i)) & 0xFF) for i in range(4)).strip()
    rw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    rh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = letti / dt if dt > 0 else 0.0
    print(f"{label:28}: {fps:5.1f} fps | negoziato {nome or '?':4} {rw}x{rh}")
    cap.release()


MJPG = cv2.VideoWriter_fourcc(*"MJPG")
YUY2 = cv2.VideoWriter_fourcc(*"YUY2")

probe("DSHOW MJPG 640x480", cv2.CAP_DSHOW, MJPG, 640, 480)
time.sleep(0.5)
probe("DSHOW YUY2 640x480", cv2.CAP_DSHOW, YUY2, 640, 480)
time.sleep(0.5)
probe("DSHOW default 640x480", cv2.CAP_DSHOW, None, 640, 480)
time.sleep(0.5)
probe("MSMF default 640x480", None, None, 640, 480)
time.sleep(0.5)
probe("DSHOW MJPG 1280x720", cv2.CAP_DSHOW, MJPG, 1280, 720)
