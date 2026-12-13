# Rebuild OV9281 — audit, architettura, uso, validazione, changelog

*2026-11-29 · branch `rebuild/ov9281-tracker`*

## 1. Audit del codice precedente (sintesi)

### Calo FPS dopo IMX678 → OV9281 (ipotesi, da confermare con `benchmark.py`)
1. **Esposizione automatica forzata** a ogni apertura (`AUTO_EXPOSURE=3.0`, convenzione
   V4L2, semantica incerta su MSMF). Con poca luce l'esposizione supera il periodo del
   frame: la camera *ripete* frame (letture ≠ frame distinti).
2. **Modalità tarate per la IMX678**: MSMF + MJPG 1280×720@60. La OV9281 è 1280×800
   nativa e spesso USB2: se la modalità non esiste Windows ripiega in silenzio (YUY2 su
   USB2 = 10–30 fps) o scala; il log stampava gli fps *richiesti*, non quelli reali.
3. **Pipeline seriale in un solo thread**: lettura → rotate → YuNet sul frame **intero**
   → HUD → `imshow` → flush seriale. Misurato su questo PC: YuNet ~27 ms a 1280×720
   contro ~7,7 ms a 640×400 → da solo limitava a ~37 fps.
4. Buffer driver che accumula ritardo quando il loop è più lento della camera.
5. Indice camera di default = 1 (la IMX678) e soglie FPS/luminosità della vecchia camera.

Nessuna conversione colore ripetuta, ma rotate/resize/confronti lavoravano a piena
risoluzione su 3 canali.

### Scambio tra facce
1. **Associazione senza gate**: il bersaglio era "la faccia più vicina all'ultimo naso",
   anche dall'altra parte dell'immagine. Un solo frame senza detection del bersaglio e
   il lock passava all'altra persona. *Causa principale* — riprodotta in simulazione:
   ~530 cambi di persona in 100 s di incroci (`benchmark.py tracking`, policy legacy).
2. Il periodo di tolleranza scattava solo se in scena non c'era **nessuna** faccia.
3. Soglie più basse in tracking: i fantasmi potevano rubare il lock.
4. Il filtro (mediana) non veniva azzerato al cambio di faccia: mescolava due persone.
5. Il contatore di acquisizione contava frame con *una* faccia qualsiasi.
6. TAB seguiva l'ordine della lista YuNet (per score, instabile).
7. Nessuna predizione del moto.
8. Codice morto (`pick_face`).
Il codice **non** conteneva riconoscimento facciale: lo "scambio di identità" era uno
scambio di bersaglio.

### ESP32 e protocollo
- `A` era un **toggle**: PC ed ESP potevano credere stati opposti (rischio).
- `strtof("nan")` superava i clamp → `cmd_pan_ = NaN` → `(int)NaN` (UB) verso il servo.
- Nessun CRC/sequenza: una riga corrotta veniva eseguita.
- Scrittura seriale bloccante nel loop video; nessuna riconnessione; eccezione = crash.
- PC morto mentre armato → HOLD → **SEARCH autonomo dopo 4 s**.
- `on_halt()` (task console) toccava i servo mentre `tick()` (task controllo) girava.
- Ingresso in SEARCH senza allineare `search_pos_`; uscita con `cmd_tilt_` obsoleto.
- Errori I2C ignorati; fallimento di `pca.init` ignorato.
- Doppia deadband (0,012 rigida PC + 0,015 morbida ESP); eco REPL a 60 Hz.

### Qualità
Nessun test; dipendenze non fissate; config in `.py`; eseguibili e binari in git.

## 2. Piano applicato

| | Cosa | Perché |
|---|---|---|
| Mantenuto | PC misura / ESP muove; YuNet; legge P incrementale + deadband morbida + slew 40 µs/tick (validati coi calci); calibrazioni; driver PCA9685; formato CSV dei calci | funzionano e sono misurati |
| Riscritto | tutto `pc/htracker/`; `main/console.cpp` → `main/link.cpp` + `main/protocol.cpp`; `main/tracker.*` | cause profonde dei bug |
| Rimosso | REPL ASCII, toggle ARM, `hud.py`/`vision.py`/`serial_link.py`, `tools/camera_probe.py` (→ `benchmark.py probe`) | sostituiti |
| Non fatto (per scelta) | riconoscimento di persone note (SFace + database) | richiesto: solo ID di tracking stabili |

## 3. Architettura

```
 ┌────────────┐ LatestSlot ┌─────────────────────────────────────┐ LatestSlot ┌──────────────┐
 │ T1 capture │──(drop old)─►│ T2 inference                        │──(drop old)─►│ main: UI     │
 │ cap.read() │            │ downscale→rotate→(gray→3ch una volta) │            │ overlay,     │
 │ timestamp  │            │ → YuNet → tracker → lock → filtro    │            │ tasti, mouse │
 └────────────┘            └──────────────┬──────────────────────┘            └──────────────┘
                                          │ submit_error() non bloccante
                                          ▼
                             ┌───────────────────────────┐   UART 115200, frame CRC
                             │ T3 serial (ServoController)│◄─────────────────────────► ESP32
                             │ ACK/retry, heartbeat,      │   ERROR 60 Hz, STATUS 10 Hz
                             │ watchdog, reconnect        │
                             └───────────────────────────┘
 ESP32:  link_task (UART, parser, ACK, STATUS)  ──mailbox+spinlock──►  control_task 50 Hz (unico a toccare i servo)
```

- **Code**: due `LatestSlot` a un elemento. Il controllo segue sempre il frame più
  recente; i frame scartati sono contati (`dropped`).
- **Detection + tracking nello stesso thread**: il tracker costa <1 ms e deve vedere le
  detection in ordine; un thread in più aggiungerebbe solo un salto di coda.
- **Coordinate normalizzate [0,1]** ovunque dopo la detection: indipendenti dalla risoluzione.
- **Tempi dal timestamp del frame**, non dall'orologio di elaborazione.

### Stati delle track
```
 TENTATIVE ──4 hit consecutivi (score ≥ 0.7)──► CONFIRMED ◄──match── LOST ◄──miss── CONFIRMED
     │ 1 miss = fantasma                                          │ > lost_s (0.5 s)
     ▼                                                            ▼
  DELETED ◄──────────── > hibernate_s (3 s) ──────────────── HIBERNATED (fermo, ri-agganciabile
                                                              solo con detection sicura vicina)
```
Associazione a cascata (CONFIRMED/LOST → TENTATIVE → HIBERNATED) con Hungarian su un
costo IoU + distanza centri + rapporto dimensioni, e **gate di Mahalanobis** sul Kalman
a velocità costante: una track non può saltare dove il moto previsto non la porta.
Gli ID non vengono mai riutilizzati. Il numero mostrato sul riquadro è un'etichetta separata:
torna libera quando la track viene cancellata, così una faccia che rientra non diventa «una nuova».

**Lock del bersaglio** (`target.py`): sull'ID, non sulla posizione. Cambia solo con
TAB/clic, o se il bersaglio resta invisibile per `release_s` (2 s, solo quando era stato scelto
da solo: una faccia scelta con TAB/clic tiene il lock finché la sua track non viene cancellata).
TAB va alla faccia subito a destra (anche se persa da pochi frame), poi riparte da sinistra; il
clic sceglie la faccia col centro più vicino. Un tasto tenuto premuto agisce una volta sola:
il loop chiede a Windows se il tasto è ancora fisicamente premuto (`GetAsyncKeyState`), perché
`waitKey` segnala ogni ripetizione della tastiera come una pressione nuova.
Bersaglio non visto →
nessun errore inviato → l'ESP va in HOLD.

Risultati in simulazione (`python benchmark.py tracking`, 5 seed × 20 s, due facce che si
incrociano con dropout 10%, occlusione 60%, fantasmi 3%):

| scenario | vecchio: cambi di persona | nuovo: cambi di persona | nuovo: scambi di ID |
|---|---|---|---|
| incrocio lento (4 s) | 528 | 0 | 0 |
| incrocio veloce (2 s) | 586 | 0 | 0 |

Limite noto: con passaggi estremi (tutta l'inquadratura in ~0,4 s) restano rari scambi.

## 4. Installazione

```powershell
cd pc
python -m venv venv
venv\Scripts\pip install -r requirements.txt -r requirements-dev.txt
venv\Scripts\python -m pytest          # 74 test, ~1 min la prima volta (compila il codec C++)
```
`requirements-dev.txt` include `ziglang` (compilatore C++ portatile) per il test che
verifica il codec del firmware; senza, quel test viene saltato.

## 5. Configurazione OV9281 (camera generica AliExpress)

1. Collega la camera, poi `venv\Scripts\python benchmark.py probe --camera 0` (prova
   anche 1, 2…). Stampa per ogni modalità: formato **negoziato**, letture/s,
   **frame distinti/s**, tempo di `read()`, luminosità, mono sì/no.
   **Misurato sulla OV9281 (MSMF):** chiedendo **120 fps** il driver sceglie MJPG
   (120 letture/s); chiedendo 60 sceglie YUY2 → **5 fps** su USB 2.0. Il formato lo
   decide l'fps richiesto, non il FOURCC (MSMF lo rifiuta). Quindi `fps: 120`.
2. Scegli la riga con più frame distinti e copiala in `pc/config.yaml` (`backend`,
   `fourcc`, `width`, `height`, `fps`).
3. Esposizione: default `exposure_mode: unchanged` (come OBS: non si tocca il driver).
   ⚠ Sui moduli UVC generici il valore manuale (`-7`) può essere interpretato male e
   viene **memorizzato nella camera**: immagine bianca/nera o congelata (frame letti ma
   0 distinti, contrasto ~0). Rimedio: `face_tracker.py --camera N --camera-settings`
   → nel pannello del driver riattiva l'esposizione automatica (o "Predefinito"), oppure
   da OBS → Proprietà → Configura video. `manual` solo dopo averlo verificato col probe.
4. `benchmark.py camera` deve dare frame distinti ≈ fps richiesti.

La OV9281 è monocromatica: via MJPG arriva BGR con il grigio replicato (rilevato e
mostrato nel log come "mono"); via GREY arriva 2-D e viene espansa a 3 canali **una
volta, dopo il resize** (YuNet richiede 3 canali). Nessun BGR→GRAY→BGR.

## 6. Firmware ESP32

```
idf.py build
idf.py -p COM7 flash          # NON usare "monitor": la linea ora porta frame binari
```
Dopo la build, rigenera gli eseguibili: `.\build-release.ps1 -UpdateFirmware` copia i `.bin`
di `build/` in `firmware/` e ricostruisce `release/*.exe` (`flash.exe` li contiene). Eseguibili
non rigenerati portano dietro firmware o PC **vecchi**, incompatibili con il nuovo protocollo:
il PC lo segnala ("OLD FIRMWARE").
I `.bin` in `firmware/` escono dalla build reale con ESP-IDF 6.1 del 7 dicembre 2026. Prima di
allora il firmware era stato verificato solo in host (header ESP-IDF finti per la sintassi;
codec del protocollo compilato e testato).

## 7. Avvio

| Modalità | Comando (da `pc/`) |
|---|---|
| normale | `venv\Scripts\python face_tracker.py --port COM7` |
| debug overlay | `... face_tracker.py --port COM7 --debug` (o tasto **D**) |
| senza hardware | `... face_tracker.py --sim --debug` |
| benchmark pipeline | `... benchmark.py pipeline --seconds 20 [--port COM7]` |
| log comandi seriali | `... face_tracker.py --port COM7 --command-log cmd.csv` |
| log per i calci | `... face_tracker.py --port COM7 --log g.csv` → `tools/analizza_calci.py g.csv` |

Tasti: **SPAZIO** arm/disarm (deciso dallo stato reale dell'ESP) · **ESC** halt ·
**C** centro · **TAB** faccia successiva (sinistra→destra) · **clic** seleziona ·
**D** debug · **X/Y** calcio · **F** schermo intero · **Q** esci (fa HALT).
L'overlay mostra ARMED solo se lo dice lo STATUS dell'ESP ("ARMING…" mentre attende).

## 8. Benchmark: come isolare il collo di bottiglia

1. `benchmark.py probe` — la camera/modalità sa dare gli fps? (USB, formato, esposizione)
2. `benchmark.py camera` — solo cattura + costo del preprocess.
3. `benchmark.py detect` — solo YuNet a 960/640/480/320 px, senza camera.
4. `benchmark.py pipeline` — tutto insieme: tabella per stadio (Hz, media, p50, p95,
   max) di `frame_age` (attesa in coda), `preprocess`, `detect`, `track`, `control`,
   `pipeline` (cattura → errore pronto), `e2e` (cattura → byte scritti sulla seriale),
   più contatori seriali e un suggerimento automatico sul collo di bottiglia.

Regola: il primo stadio con fps sotto quelli nominali della camera è il colpevole.
`distinct < reads` = esposizione troppo lunga. `detect` lento = abbassa
`detection.input_width`.

## 9. Validazione con hardware reale

1. **Banco, servo senza carico**, alimentatore 6,0 V / 3 A spento. Flash del firmware.
2. `face_tracker.py --port COM7 --debug`: la barra deve dire `ESP DISARMED`; `hw_ok`
   vero (altrimenti ARM viene rifiutato: controlla SDA/SCL/GND).
3. Accendi i servo. SPAZIO → ARMED (dallo STATUS). ESC → DISARMED e centro.
4. **Watchdog**: armato, stacca l'USB → entro 0,5 s la testa si centra e si ferma
   (`LINK_LOST`). Ricollega: il PC si riconnette **disarmato**.
5. **Chiudi il programma armato** (Q o chiusura finestra): HALT inviato.
6. Una persona: segue, ricentra; esce → HOLD → SEARCH dopo 4 s (PC vivo).
7. Due persone che si incrociano davanti alla camera: il riquadro verde (bersaglio)
   non deve cambiare persona; in debug l'ID resta lo stesso. TAB/clic cambiano.
8. Calci X/Y + `analizza_calci.py`: sorpasso e assestamento devono restare come prima
   (~13%, ~0,3 s), perché la legge di controllo non è cambiata.
9. `benchmark.py pipeline --port COM7`: `e2e` p95 < 30 ms, `crc` e `txerr` a zero.

## 10. Troubleshooting

| Sintomo | Causa / rimedio |
|---|---|
| `OLD FIRMWARE` | l'ESP ha il firmware ASCII: flash del nuovo |
| `link DOWN` | porta sbagliata o occupata (monitor ESP-IDF aperto?) |
| `no STATUS` | baud diverso, o ESP bloccato al boot: reset |
| ARM rifiutato | PCA9685 non risponde all'avvio (`hw_ok` falso) |
| `PROBLEM: ... image is WHITE/BLACK/FROZEN` | esposizione: `--camera-settings`, auto |
| fps camera bassi, `distinct < reads` | esposizione lunga: manual -7, più luce/gain |
| negoziato ≠ richiesto (warning) | modalità non nativa: usa `benchmark.py probe` |
| `proc` < `cam` | detection lenta: `input_width: 480` |
| bersaglio perso spesso | `lost_s`/`hibernate_s` più alti; luce; `score_threshold` |
| fantasmi confermati | `confirm_hits` o `confirm_min_score` più alti |
| la testa non si muove ma ARMED | nessun bersaglio CONFIRMED (barra: "no target") |

## 11. Changelog

**PC (`pc/`)**
- `htracker/camera.py`: thread di cattura dedicato, `LatestSlot` con scarto dei frame
  vecchi, backend/FOURCC/modalità/esposizione/gain/buffer da config, lettura del formato
  **negoziato**, rilevamento mono, conteggio frame distinti, riconnessione automatica.
- `htracker/detection.py`: preprocess (resize → rotate → gray→3ch solo se 2-D),
  YuNet a risoluzione ridotta, coordinate normalizzate.
- `htracker/tracking.py` (nuovo): Kalman a velocità costante scale-aware, Hungarian,
  gate di Mahalanobis + dimensione, cascata per stato, TENTATIVE/CONFIRMED/LOST/
  HIBERNATED/DELETED, metriche (fantasmi, riacquisizioni).
- `htracker/target.py` (nuovo): lock sull'ID, TAB deterministico, clic, rilascio a tempo.
- `htracker/filtering.py`: stesso filtro (mediana + adattivo + anticipo) ma con tempi del
  frame, reset al cambio di bersaglio, guardia NaN, rate limit; deadband PC a 0 (resta
  quella morbida dell'ESP).
- `htracker/esp32_protocol.py`, `servo_controller.py` (nuovi): protocollo binario con
  CRC, thread seriale non bloccante, ACK/retry, HALT prioritario, heartbeat, watchdog,
  riconnessione in stato sicuro, ARM esplicito, log CSV dei frame.
- `htracker/pipeline.py`, `app.py`, `debug_overlay.py`, `stats.py`, `sim.py` (nuovi):
  worker di inferenza, UI, overlay debug, statistiche per stadio, simulatore completo.
- `config.yaml` + `htracker/config.py`: configurazione esterna tipizzata e validata.
- `benchmark.py` (nuovo): probe/camera/detect/pipeline/tracking.
- `tests/`: 74 test (protocollo, codec firmware C++, Hungarian, ciclo di vita track,
  incroci simulati, lock, filtro, colore, fps/latenza, config, link seriale, integrazione).
- `requirements.txt` con versioni minime; `requirements-dev.txt`.

**Firmware**
- `main/protocol.*` (nuovo): codec frame + CRC16, parser con risincronizzazione.
- `main/link.*` (nuovo, sostituisce `console.*`): UART con driver, dispatch, ACK, STATUS 10 Hz.
- `main/tracker.*`: comandi in mailbox protetta da spinlock (solo `tick()` muove i servo),
  ARM/DISARM espliciti, rifiuto NaN, watchdog link (500 ms → disarm + centro), stato
  MANUAL per `SET_ANGLE`, ingresso/uscita da SEARCH senza salti, ARM che riparte dalla
  posizione reale, conteggio errori I2C. Legge di controllo invariata.
- `main/main.cpp`: verifica `pca.init/begin`, ARM rifiutato se l'hardware non risponde.
- `servo`: `tick()` restituisce l'errore I2C e ritenta il passo; `us_per_degree()`.
- `pca9685-controller`: rifiuta handle nullo, canale > 15 e impulsi fuori 500–2500 µs.
