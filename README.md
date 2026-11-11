# esp32-s3-head-tracking

Testa motorizzata pan-tilt (ESP32-S3 + PCA9685 + 2× servo MG996R) che inquadra e
segue una faccia con la telecamera. Progetto a scopo didattico: embedded, computer
vision e controllo in loop chiuso, un passo alla volta.

## Struttura

- `main/` — firmware ESP-IDF (entry point)
- `components/pca9685/` — la libreria del chip: `controller/` (driver I2C→PWM) + `servo/` (classe `Servo`)
- `docs/progetto.md` — **il quadro completo**: obiettivi, architettura, roadmap a tappe, metodo di lavoro
- `docs/diario.md` — diario di tappa (cosa imparato / pattern riusabile / cosa rifarei)
- `docs/diagrammi/` — schematiche in D2 (architettura, collegamenti, firmware-stack)

## Stato

- T0 ✅ toolchain (build, flash, monitor)
- T1 ✅ scan del bus I2C (device 0x40 trovato)
- T2 🔧 in corso — driver completo (`init`, `begin`, `set_pulse_us`); resta il respiro del servo, poi la prova su scheda

## Toolchain

ESP-IDF v6.1.

```
idf.py build                     # compila
idf.py -p COM3 flash monitor     # flash + monitor seriale (esci con Ctrl+])
```
