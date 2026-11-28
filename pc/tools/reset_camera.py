#!/usr/bin/env python3
"""Rimette la camera in auto-esposizione. Scritto per la IMX678 (indice 1, MSMF):
per la OV9281 adatta indice e backend; il nuovo tracker imposta esposizione da config.yaml."""

import cv2
import time

cap = cv2.VideoCapture(1, cv2.CAP_MSMF)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)

print("Resetto la camera alle impostazioni di default...")
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)  # 3 = automatica
cap.set(cv2.CAP_PROP_BRIGHTNESS, 128)   # default
cap.set(cv2.CAP_PROP_GAIN, 0)           # default
cap.set(cv2.CAP_PROP_CONTRAST, 0)       # default

# Leggi qualche frame per dare tempo alla camera di applicare le impostazioni
for _ in range(30):
    cap.read()
    time.sleep(0.05)

print(f"Impostazioni attuali:")
print(f"  AUTO_EXPOSURE: {cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)}")
print(f"  EXPOSURE: {cap.get(cv2.CAP_PROP_EXPOSURE)}")
print(f"  BRIGHTNESS: {cap.get(cv2.CAP_PROP_BRIGHTNESS)}")
print(f"  GAIN: {cap.get(cv2.CAP_PROP_GAIN)}")
print(f"  CONTRAST: {cap.get(cv2.CAP_PROP_CONTRAST)}")

cap.release()
print("\nFatto. Ora puoi lanciare face_tracker.py con auto-esposizione.")
