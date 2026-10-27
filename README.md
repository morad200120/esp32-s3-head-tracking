# esp32-s3-head-tracking

Testa motorizzata pan-tilt (ESP32-S3 + PCA9685 + 2× servo MG996R) che inquadra e
segue una faccia con la telecamera. Progetto a scopo didattico: embedded, computer
vision e controllo in loop chiuso, un passo alla volta.

## Struttura

- `main/` — firmware ESP-IDF (entry point)
- `components/pca9685-controller/` — driver del PCA9685 (I2C → PWM per i servi)
- `docs/progetto.md` — **il quadro completo**: obiettivi, architettura, roadmap a tappe, metodo di lavoro
- `docs/diario.md` — diario di tappa (cosa imparato / pattern riusabile / cosa rifarei)
- `docs/diagrammi/` — schematiche in D2 (architettura, collegamenti, firmware-stack)

## Stato

- T0 ✅ toolchain (build, flash, monitor)
- T1 ✅ scan del bus I2C (device 0x40 trovato)
- T2 🔧 in corso — driver `PCAController` con `init()` e `begin()`; restano `set_pulse_us` e il respiro del servo

## Toolchain

ESP-IDF v6.1.

```
idf.py build                     # compila
idf.py -p COM3 flash monitor     # flash + monitor seriale (esci con Ctrl+])
```
