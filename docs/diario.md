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

## T2 — Primo movimento 🔧 in corso
- (da compilare alla chiusura — consegna attiva: `init(bus)` + `setPulseUs` + respiro)
