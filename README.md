# esp32-s3-head-tracking

Testa motorizzata pan-tilt (ESP32-S3 + PCA9685 + 2× servo MG996R) che inquadra e
segue una faccia con la telecamera. Progetto a scopo didattico: embedded, computer
vision e controllo in loop chiuso, un passo alla volta.

**Stato**: il sistema è completo e funzionante — la testa trova, segue e ricentra
la faccia; se la perde, la cerca. Demo del 2026-11-22.

## Struttura

```
main/                       firmware ESP-IDF (composition root)
├── tracker.hpp/.cpp        HeadTracker: legge di controllo + stati, watchdog link
├── link.hpp/.cpp           UART: frame binari, ACK, STATUS 10 Hz
├── protocol.hpp/.cpp       codec frame + CRC16 (testato anche su host)
components/pca9685/         la libreria del chip (riusabile altrove)
├── controller/             driver I2C→PWM (PCAController)
└── servo/                  classe Servo: calibrazione, gradi→µs, slew
pc/                         il lato PC (percezione)
├── face_tracker.py         entry point (= main.py)
├── benchmark.py            FPS/latenza per stadio, probe camera, test incroci
├── config.yaml             TUTTE le tarature (camera, tracking, seriale...)
├── htracker/               camera, detection, tracking, target, filtering,
│                           esp32_protocol, servo_controller, pipeline, app, sim
├── tests/                  pytest (unitari + simulazione senza hardware)
└── tools/                  analizza_calci, analizza_log, reset_camera
meccanica/                  CAD e stampati della torretta (collegamenti inclusi)
docs/
├── progetto.md             il quadro completo: obiettivi, architettura, roadmap
├── diario.md               diario di tappa (imparato / pattern / rifarei)
└── diagrammi/              schematiche in D2 (architettura, collegamenti, stack)
```

## Protocollo (PC ↔ ESP32, 115200, frame binari con CRC)

Vedi [docs/protocollo.md](docs/protocollo.md). Rebuild OV9281 (audit, architettura,
benchmark, validazione, changelog): [docs/rebuild.md](docs/rebuild.md).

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
idf.py -p COM7 flash                  # niente monitor: la UART porta frame binari
cd pc && python face_tracker.py --port COM7          # la demo (config in config.yaml)
cd pc && python face_tracker.py --sim --debug        # senza camera ne' ESP32
cd pc && python -m pytest                            # test
```

Eseguibili da portare su un altro PC (niente da installare): `.\build-release.ps1` compila
`release\face_tracker.exe` (legge il `config.yaml` che ha accanto) e `release\flash.exe`
(istruzioni in `release\LEGGI-MI.txt`). Dopo `idf.py build`: `.\build-release.ps1 -UpdateFirmware`.
