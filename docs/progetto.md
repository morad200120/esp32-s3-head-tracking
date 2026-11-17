# Progetto: Head Tracking Motorizzato — Il quadro di riferimento

*Aggiornato al 2026-11-17 · T2–T7 SUPERATE — il sistema segue la faccia; resta T8 (NVS, WiFi) e le rifiniture*

---

## 1. Obiettivo finale (cos'è "fatto")

Una testa motorizzata pan-tilt che **inquadra e segue la faccia di una persona** seduta alla
scrivania (0,5–1,5 m), con movimento fluido, dolce, senza oscillazioni isteriche, e che si
comporta con grazia quando la faccia sparisce (si ferma, poi cerca).

**Demo di accettazione finale:** ti siedi, accendi, la testa ti trova e ti segue mentre ti
muovi; spegni la luce o esci dall'inquadratura e la testa si ferma tranquilla, poi cerca
lentamente. Nessun graffio meccanico, nessun reset dell'ESP32, nessun scatto violento.

## 2. Obiettivi di apprendimento (il perché vero del progetto)

1. **Embedded**: programmare un microcontroltore reale (ESP32-S3, ESP-IDF), bus I2C, PWM.
2. **Computer vision**: rilevare una faccia in un flusso video e trasformarla in un errore di
   posizionamento.
3. **Sistemi di controllo**: chiudere un loop feedback (percezione → errore → attozione) e
   tararlo, con zona morta e limiti di velocità.
4. **Progettare un protocollo** PC ↔ microcontrollore, semplice e debuggabile.

## 3. Dotazione e vincoli

| Cosa | Stato |
|---|---|
| Meccanica pan-tilt stampata 3D (base 120 mm, cuscinetto 6805Z, staffa) | **montata** |
| 2× servo MG996R (pan + tilt) | **montati e respiranti** — pan/base = CH0, tilt/fotocamera = CH15 (accertati 2026-11-16) |
| Scheda ESP32-S3: **DevKit classica** (console su UART) | in uso — T2 verificata su questa |
| ~~DevKitC originaria~~ (USB nativa morta, brownout, flash non deterministica) | ❌ rottamata 2026-10-31 |
| goouuu ESP32-S3-CAM di riserva (camera OV2640 a bordo) | 💤 accantonata — opzione camera per T4 |
| PCA9685 (I2C **0x40**), SDA=GPIO8, SCL=GPIO9 | cablato |
| Telecamera USB **arrivata** (IMX678, 4K/60 MJPG, USB3-C, HFOV 85°) | ✅ 2026-11-16 |
| Alimentatore da banco 30 V / 5 A | impostare **6,0 V**, limite **3 A** |
| PC: Windows, Python 3.14 (per il progetto si usa **3.12** via pyenv), GPU AMD | ok |
| Config prestazioni (240 MHz, -O2, QIO@80 MHz, flash 16 MB, cache doppie, tick 1000 Hz) | ✅ via `sdkconfig.defaults` |
| Cassetta dell'assistente: rtk · mermaid · context7 · codegraph · context-mode · memory-MCP | ✅ (2026-10-24) |
| Repo GitHub **morad200120/esp32-s3-head-tracking** (privata) | ✅ creata e sincronizzata |

Vincoli di sicurezza permanenti: servi solo da alimentatore esterno (mai USB), GND comune,
impulsi conservatori 1000–2000 µs finché non calibrati, movimento sempre lento su meccanica
sconosciuta.

## 4. Architettura (decisa, con motivazioni)

```
┌──────────────── PC — Python ────────────────┐         ┌───── ESP32-S3 (C++/ESP-IDF) ─────┐
│ camera USB → OpenCV → MediaPipe face det.   │  USB    │ parse righe → loop di controllo   │
│ calcola ERRORE normalizzato dx, dy ∈ [−1,1] │ ──────► │ a 50 Hz → angolo → PCA9685 (I2C)  │
│ NON decide gli angoli: misura lo scarto     │ seriale │ → PWM 50 Hz → MG996R pan & tilt   │
└─────────────────────────────────────────────┘ ASCII   └───────────────────────────────────┘
```

Decisioni già prese (e alternative scartate):
- **PC = percezione, ESP32 = movimento.** Scartato tutto-sull'ESP32 (IMX662 non supportato da
  ESP-WHO, meno potenza). Scartato tutto-sul-PC (loop di comando a ritmo irregolare → scatti).
- **Rilevatore: MediaPipe Face Detection (BlazeFace), CPU.** Scartati Haar (falsi positivi) e
  YOLO (overkill). Upgrade futuro possibile.
- **Trasporto: USB CDC (COM3), righe ASCII testuali.** Scartati WiFi/BT (complessità di
  pairing, nessun guadagno a 30 msg/s). Il protocollo resta valido se un giorno si passa a UDP.
- **PWM servI: PCA9685 a 50 Hz, campo 1000–2000 µs fino a calibrazione.** Scartato LEDC
  diretto dell'ESP32 (il PCA9685 è già cablato, timing in hardware esterno, 16 canali).
- **Campo d'azione del firmware:** il loop di controllo vive sull'ESP32 (P + deadband + slew
  limit); il PC spia soltanto l'errore. Se il PC tace → timeout → hold.

## 5. Roadmap a tappe (con criterio di superamento)

| # | Tappa | È superata quando… | Stato |
|---|---|---|---|
| T0 | Toolchain: build, flash, monitor seriale | `idf.py -p COM3 flash monitor` mostra i log | ✅ fatto |
| T1 | **I2C: scan del bus** | il log elenca `0x40` (+ probabilmente `0x70`) | ✅ superata |
| T2 | Primo movimento servo | il servo CH0 "respira" 1400–1600 µs piano piano | ✅ superata 2026-11-11 |
| T3 | Classe `Servo` + calibrazione | min/center/max di pan e tilt salvati; soft limit e slew limiter funzionanti | ✅ superata 2026-11-17 — calibrata al banco: pan 550-2450, tilt 1000-2000 |
| T4 | Occhi: face detection su PC | finestra col rettangolo sulla faccia, FPS a schermo | ✅ superata 2026-11-17 — YuNet ~59 fps, naso stabilizzato |
| T5 | Ponte seriale PC→ESP32 | l'ESP32 riceve `dx,dy` e fa eco; il PC stampa l'eco | ✅ superata 2026-11-16 — righe D/C, REPL su UART |
| T6 | Circuito chiuso | la testa segue la faccia; taratura di Kp, deadband, slew | ✅ superata 2026-11-17 — legge incrementale, guadagno adattivo tappato, isteresi; calci come metodo di misura |
| T7 | Robustezza | faccia persa → hold → lento sweep; più facce → la più grande | ✅ superata 2026-11-17 — TRK/HOLD/SEARCH + isteresi di rilevamento anti-fantasmi |
| T8 | Rifiniture | HUD, log per taratura, (opzionale) WiFi | 🔧 parziale — HUD essenziale + log/analisi fatti; NVS e WiFi da fare |

Nota: T4 può partire solo quando arriva la camera; T1–T3 e T5–T6 non dipendono da essa.

## 6. Metodo di lavoro (patto tra maestro e allievo — aggiornato 2026-10-25)

**Il patto invertito**: *prima provi tu, poi spiego io.* Ogni consegna si apre con il tuo
tentativo, anche imperfetto; le domande valide sono chirurgiche («non so dichiarare il
buffer»), non generali («come si fa?»). L'assistente non previene gli errori: un errore
davanti al compilatore o alla scheda fissa la conoscenza più di dieci spiegazioni.

**Le cinque mosse** (a ogni consegna):
1. **Piano nei commenti** — il programma in italiano come commenti, prima di qualunque codice.
2. **Un gesto per volta, poi compila** — mai più di una cosa incerta prima della verifica;
   il compilatore è il primo insegnante.
3. **Ruba il vocabolario** — firma della funzione (Go to Definition) → esempio ufficiale → docs.
4. **Regola dei 15 minuti** — bloccato? Scrivi la domanda: spesso si risponde da sola.
5. **Diario di 3 righe** — cosa ho imparato / pattern riusabile / cosa rifarei, in `docs/diario.md`.

Il resto del patto, invariato:
- Il codice lo scrivi tu; l'assistente dà concetti, metodo e decisioni tecniche motivate
  (con le alternative scartate). Mai codice pronto.
- Micro-passi con effetto osservabile (un log, un movimento).
- Criteri di accettazione per tappa: colonna «superata quando» + domande di verifica +
  **diario compilato**.
- Complicare è vietato: due file e una sorpresa valgono più di un framework.
- Insegnamento: un concetto per volta, con analogie concrete (meccanica, elettronica,
  vita reale) — MAI dal mondo web (revoca esplicita dell'utente, 2026-11-12).
- Stile del codice (2026-11-12): identificatori e messaggi in **inglese**; commenti in
  **italiano**, solo dove spiegano il perché (trappole, contratti, unità) — mai narrativa
  dell'ovvio.

## 7. Stato del codice (2026-11-18 — refactor finale)

Sistema completo: la testa trova, segue e ricentra la faccia; se la perde, la cerca.
Layout definitivo (vedi README.md per la mappa completa):

- `main/` — **composition root**: `main.cpp` (calibrazioni, canali, slew, wiring),
  `tracker.hpp/.cpp` (**HeadTracker**: legge incrementale con guadagno adattivo
  tappato a ~235°/s, zona morta con isteresi per asse, macchina TRK/HOLD/SEARCH),
  `console.hpp/.cpp` (REPL su UART, comandi D/C/S).
- `components/pca9685/` — la libreria del chip, in due strati: `controller/`
  (`PCAController`: bus I2C 0x40@100 kHz, prescaler 121 = 50 Hz, impulsi a 5 byte)
  e `servo/` (`Servo`: calibrazione a due tratti, gradi→µs, slew in µs con passo
  minimo 10 µs sopra la deadband dell'MG996R).
- `pc/` — percezione: `face_tracker.py` (entry) + package `htracker/`
  (`config.py` con TUTTE le tarature commentate, `camera`, `vision` YuNet,
  `filtering` mediana+1-euro, `serial_link`, `hud`) + `tools/` (analizza_calci,
  camera_probe, analizza_log, reset_camera) + modello `face_detection_yunet.onnx`.
- `meccanica/` — CAD SolidCraft, STEP di riferimento, piatti Bambu, collegamenti
  ai modelli. `sdkconfig.defaults` — prestazioni + console UART.
- Calibrazioni **misurate al banco**: pan 550/1500/2450, tilt 1000/1500/2000 µs
  (ronzio a 500/2500 su entrambi, centri confermati). Canali: pan = CH0 (base),
  tilt = CH15 (staffa fotocamera).
- Archivio vivo in git history: REPL di calibrazione `29b4fb0`, scan multi-pin
  `4535bbb`, probe caccia al centro `b5fe8bf`.
- Rimane (T8): NVS per persistere le calibrazioni, WiFi opzionale, e il gradino
  hardware vero — servi digitali — quando il budget lo permetterà.
- Diagrammi: come prima, sorgenti `.d2` in `docs/diagrammi/` renderizzati con
  `& "C:\Program Files\d2\d2.exe" --layout=tala <file>.d2 <file>.svg` (D2 0.9.0).
