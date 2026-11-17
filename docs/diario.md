# Diario di tappa

Tre righe per tappa, scritte quando la si chiude: **cosa ho imparato / pattern riusabile /
cosa rifarei**. Dal 2026-10-25 fa parte del criterio di superamento.

## T0 — Toolchain ✅
- **Imparato**: il ciclo build → flash → monitor; leggere il log di boot (motivo reset,
  versione IDF, tabella partizioni).
- **Pattern**: terminale «ESP-IDF 6.1 PowerShell» + `idf.py -p COMx flash monitor`;
  uscita dal monitor `Ctrl+]`.
- **Rifarei**: leggere il log di boot subito, non dopo giorni.

## T1 — Scan I2C ✅
- **Imparato**: handle bus vs device; il probe come «telefonata»; perché il bus a riposo è
  alto; il doppio nome 0x40 + 0x70 (all-call).
- **Pattern**: struct di config con TUTTI i campi nell'ordine di dichiarazione (`-Werror`);
  `I2C_ADDR_BIT_LEN_7` (non la enum deprecata); scan = probe da 1 a 0x7E.
- **Rifarei**: partire subito dal piano-nei-commenti invece di fissare il file vuoto.

## T2 — Primo movimento ✅ (2026-11-11)
- **Imparato**: la matematica del PWM end-to-end (prescaler 121 = 25 MHz÷(4096×50)−1;
  count = µs×4096÷20000 — **moltiplicare prima di dividere**: le parentesi sbagliate
  danno zero silenzioso che compila); transazioni I2C `[registro, valore]` e impulso a
  5 byte con ON=0 e OFF little-endian. E una lezione dura di elettronica: massa a catena
  + motori = brownout e hardware morto (DevKitC ritirata); il condensatore è la cache
  locale dell'alimentazione; i datasheet mentono, il campo reale si misura a orecchio.
- **Pattern**: il piano nei commenti come GPS del prossimo gesto; architettura a strati
  (driver finito una volta, riusato da tutto ciò che sta sopra); strumenti diagnostici
  preservati in git anziché cancellati (REPL `29b4fb0`, scan multi-pin `4535bbb`);
  pipeline commit con build come gate bloccante.
- **Rifarei**: massa a stella e condensatore sul V+ PRIMA del primo movimento, non dopo
  il primo funerale di una scheda; committare ogni strumento appena funziona (lo scan
  per poco non si perdeva); diffidare del "180°" dei datasheet e calibrare per primi.

## T3 — Classe Servo + calibrazione ✅ (2026-11-17)
- **Imparato**: il call-site PRIMA della classe (si progetta l'API dall'esterno);
  costruttore con reference al driver = «il cavo visibile» vs il globale «dato per
  scontato»; mappa gradi→µs a DUE tratti per onorare il centro reale; il movimento
  vive nello spazio dei µs (passi frazionari float) perché i gradi interi fanno
  stop-and-go; la deadband dell'MG996R (~10 µs) impone il passo minimo trasmesso.
- **Pattern**: identità/stato/comportamento per disegnare una classe; component
  unico `pca9685/` con strati `controller/` e `servo/` = una cartella da riusare;
  stile codice inglese + commenti italiani solo sul perché.
- **Rifarei**: calibrare i finecorsa il giorno del montaggio, non a progetto inoltrato
  (il debito più vecchio del progetto); validare i dati in costruzione
  (min < centro < max) prima di fidarsene.

## T4 — Occhi: face detection su PC ✅ (2026-11-17)
- **Imparato**: mediapipe 1.x ha RIMOSSO l'API `mp.solutions` (Tasks API + modello
  .tflite scaricato); YuNet batte BlazeFace sulle facce piccole (5% vs 12% di altezza
  frame, ~6 ms contro ~2); il naso come riferimento (il box pulsa, il keypoint no);
  jitter del keypoint si cura con mediana mobile + filtro adattivo alla velocità
  (One-Euro semplificato), non con un EMA fisso che o vibra o ritarda.
- **Pattern**: camera_probe.py per misurare le combinazioni backend/formato/fps
  prima di lamentarsi della camera (MSMF + MJPG + FPS60 espliciti = 59 fps reali;
  senza la richiesta di FPS Windows nega 30); i frame DISTINTI, non le letture,
  sono gli fps veri.
- **Rifarei**: partire da YuNet; verificare l'API di una libreria PRIMA di scrivere
  il codice per la versione di ieri.

## T5 — Ponte seriale PC↔ESP32 ✅ (2026-11-16)
- **Imparato**: la REPL `esp_console` su UART dà prompt, eco e cronologia senza
  collisioni — e il PC usa le stesse identiche righe; un solo canale, una riga alla
  volta, vince l'ultima; la lettura seriale NON bloccante (readdir con timeout
  mangiava 4 ms a ciclo aspettando un '\n' che il prompt non manda mai).
- **Pattern**: protocollo ASCII testuale debuggabile a mano; echi E e diagnostica X
  come battito del canale.
- **Rifarei**: niente di sostanziale — la via più semplice era quella giusta.

## T6 — Circuito chiuso ✅ (2026-11-17)
- **Imparato**: LA lezione del progetto — con la camera SULLA testa serve la legge
  INCREMENTALE (`pos += k·errore`): quella assoluta (`90 + errore·range`, giusta per
  camera fissa) convergeva a metà strada tra il centro elettrico e la faccia;
  il sorpasso non si cura solo alzando lo slew: un tappo al guadagno (~235°/s),
  l'anticipo SOLO nel centraggio fine e l'isteresi a due soglie per asse (i
  micro-comandi sotto soglia si accumulavano fino al passo minimo del servo =
  micro-scatti); i CALCI di prova (tasti x/y = gradini identici) + analizza_calci.py
  trasformano la taratura da sensazione a numeri: spostamento, sorpasso, assestamento.
- **Pattern**: misura prima di tarare; una manopola per concetto (base/boost/tappo/
  deadband/anticipo); regola di lettura: sorpasso alto = troppo guadagno, lento
  senza sorpasso = troppo poco.
- **Rifarei**: i calci dal giorno uno di ogni taratura; pensare ALLA POSA DELLA
  CAMERA (fissa vs a bordo) prima di scegliere la legge di controllo — è quella
  che decide la matematica.

## T7 — Robustezza ✅ (2026-11-17)
- **Imparato**: tre stati (TRK / HOLD / SEARCH) con transizioni a tempo = la testa
  «si comporta con grazia»; i falsi positivi di YuNet durano istanti: l'isteresi
  di rilevamento (4 frame consecutivi + soglie più alte per ACQUISIRE, più basse
  per MANTENERE) li filtra senza costo per la faccia vera (~70 ms).
- **Pattern**: isteresi ovunque ci sia una soglia (comando, rilevamento): le soglie
  nude fanno ciclare il sistema sul bordo.
- **Rifarei**: lo SEARCH dall'inizio della T6: rende ogni prova un piacere da vedere.
