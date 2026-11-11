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
