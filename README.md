# esp32-s3-head-tracking

Testa motorizzata pan-tilt (ESP32-S3 + PCA9685 + 2× servo MG996R) che inquadra e
segue una faccia con la telecamera. Progetto a scopo didattico: embedded, computer
vision e controllo in loop chiuso, un passo alla volta.

**Stato**: il sistema è completo e funzionante — la testa trova, segue e ricentra
la faccia; se la perde, la cerca. Demo del 2026-11-22.

## Struttura

```
main/                       firmware ESP-IDF (composition root)
├── tracker.hpp/.cpp        HeadTracker: legge di controllo + stati TRK/HOLD/SEARCH
├── console.hpp/.cpp        REPL su UART: comandi D/C/S (uomo e Python)
components/pca9685/         la libreria del chip (riusabile altrove)
├── controller/             driver I2C→PWM (PCAController)
└── servo/                  classe Servo: calibrazione, gradi→µs, slew
pc/                         il lato PC (percezione)
├── face_tracker.py         entry point: misura dx,dy del naso e lo invia
├── htracker/               i moduli: config (tarature), camera, vision (YuNet),
│                           filtering (mediana + 1-euro), serial_link, hud
├── tools/                  strumenti di misura: analizza_calci, camera_probe...
└── requirements.txt
meccanica/                  CAD e stampati della torretta (collegamenti inclusi)
docs/
├── progetto.md             il quadro completo: obiettivi, architettura, roadmap
├── diario.md               diario di tappa (imparato / pattern / rifarei)
└── diagrammi/              schematiche in D2 (architettura, collegamenti, stack)
```

## Protocollo (PC ↔ ESP32, 115200, righe ASCII)

- PC → ESP: `D <dx> <dy>` (errore normalizzato [-1,1] del naso) · `C` (centro)
- ESP → PC: `E ...` eco · `S <pan> <tilt> TRK|HOLD|SEARCH` al cambio · `X ...` diagnostica 1 Hz

## Tappe

- T0–T1 ✅ toolchain, scan I2C
- T2 ✅ primo movimento (respiro del servo)
- T3 ✅ classe `Servo` + calibrazione al banco (pan 550–2450 µs, tilt 1000–2000)
- T4 ✅ face detection (YuNet ~59 fps, naso stabilizzato)
- T5 ✅ ponte seriale (REPL su UART)
- T6 ✅ circuito chiuso (legge incrementale, guadagno adattivo, isteresi)
- T7 ✅ robustezza (SEARCH, anti-fantasmi, regia a più facce: clic/TAB)
- T8 🔧 parziale (HUD, log e analisi fatti; NVS e WiFi da fare)

## Toolchain

ESP-IDF v6.1 · Python 3.12+ (venv in `pc/venv`).

```
idf.py build                          # compila il firmware
idf.py -p COM7 flash monitor          # flash + monitor (esci con Ctrl+])
cd pc && python face_tracker.py --camera 0 --port COM7   # la demo
```
