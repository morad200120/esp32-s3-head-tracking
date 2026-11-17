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

## 7. Stato del codice (2026-10-24)

- `main/main.cpp` — **il respiro di T2** (verificato su scheda 2026-11-11): init + begin + log,
  partenza dal centro, CH0 che oscilla piano 1400↔1600 µs. In testa il piano di tappa.
  Nota storica: il codice dello scan I2C di T1 non fu mai committato e si è perso — lezione
  «commit piccoli e frequenti», ormai in pratica (vedi diario).
- `components/pca9685/` — **la libreria costruita attorno al chip**, in due strati:
  `controller/` — driver completo: classe `PCAController` con `init()`
  (bus I2C + device 0x40 a 100 kHz), `begin()` (SLEEP → prescaler 121 → RESTART, PWM a
  50 Hz) e `set_pulse_us(canale, µs)` (count = µs×4096÷20000, transazione da 5 byte).
  La classe `Servo` di T3 nasce nella sottocartella `servo/`, come facciata sopra il
  driver. CMakeLists unico alla radice della componente.
- Strumenti diagnostici preservati in history: REPL di calibrazione (`29b4fb0`, da
  riadattare alla console UART) e scan I2C multi-pin (`4535bbb`).
- `sdkconfig.defaults` — le impostazioni prestazionali vivono QUI (modifiche a mano al
  `sdkconfig` vengono respinte da kconfig); backup del vecchio in `sdkconfig.pre-maxperf.bak`
  (presente su disco, ignorato da git).
- `docs/` — `progetto.md` (questo documento), `diario.md` e `diagrammi/` con le tre schematiche in **D2**
  (sorgenti `.d2` + `.svg` renderizzate con il layout TALA): **`architettura`** (flusso PC→ESP32→servi con portate),
  **`collegamenti`** (cablaggio completo: I2C, alimentazione, condensatore, GND comune,
  servi alimentati dai connettori della board — assorbe lo storico schema
  `collegamenti_mg996r_pca9685`, più in repo) e **`firmware-stack`** (i livelli interni
  del firmware: chi possiede cosa, handle in prestito vs privati).
- Ricrea/aggiorna le schematiche editando i `.d2` in `diagrammi/` e renderizzandoli con
  `& "C:\Program Files\d2\d2.exe" --layout=tala <file>.d2 <file>.svg` (D2 v0.9.0 installato
  via winget il 2026-10-25, TALA incluso). I `.d2` sono l'unica fonte: le versioni Mermaid
  (`.mmd`) sono state scartate il 2026-10-25 (layout illeggibile, scelta dell'utente), così
  come le copie sperimentali Eraser/VectorCraft. Note tecniche d2 v0.9.0: i block string
  `|md` sono rotti — usare etichette tra virgolette con `\n`; i riferimenti agli archi verso
  nodi dentro contenitori richiedono il percorso completo (`pc.err`, non `err`); nelle
  `sql_table` la fascia titolo usa `fill`+`font-color`, le righe usano lo `stroke` come sfondo
  (metterlo tenue per il testo scuro); i glifi ∈/⬜/❌ mancano nel font integrato.
- **Tappa 3, consegna attiva**: primo gesto = il **call-site** — in `main.cpp`, in commenti
  italiani, il "come vorrei usare" la classe `Servo` (costruzione con driver+canale,
  calibrazione, `write`). La classe nasce per adempiere quel desiderio; poi: calibrazione
  reale (tool REPL riadattato a UART), soft limit, slew limiter, persistenza in NVS.
