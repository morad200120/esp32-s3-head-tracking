# Protocollo PC ↔ ESP32 (v1)

UART0 dell'ESP32-S3 (bridge USB-UART), **115200 8N1**, nessun handshake hardware.
Implementazioni: `pc/htracker/esp32_protocol.py` e `main/protocol.cpp` (verificate l'una
contro l'altra da `pc/tests/test_firmware_protocol.py`).

## Frame

| Byte | Campo | Note |
|---|---|---|
| 0–1 | `0xAA 0x55` | header / sincronismo |
| 2 | `ver` | `0x01` |
| 3 | `seq` | contatore 8 bit del mittente (wrap) |
| 4 | `type` | vedi tabella |
| 5 | `len` | 0…32 |
| 6… | `payload` | little endian |
| ultimi 2 | `crc16` | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) su `ver..payload`, LE |

Il parser scarta byte finché non trova un header valido con `ver` e `len` corretti e
CRC esatto. Un frame incompleto o corrotto **non viene mai eseguito**. Testo ASCII sulla
linea (ROM di boot, vecchio firmware) viene saltato; il PC lo riconosce
("OLD FIRMWARE") se vede il prompt `head>`.

## Messaggi PC → ESP

| type | nome | payload | ACK |
|---|---|---|---|
| 0x01 | ERROR | `int16 dx·10⁴, int16 dy·10⁴, uint32 pc_ts_ms` | no (latest-wins, 60 Hz) |
| 0x02 | ARM | — | sì (`REJECTED` se il PCA9685 non risponde) |
| 0x03 | DISARM | — | sì |
| 0x04 | HALT | — (emergency stop: disarm + centro) | sì |
| 0x05 | CENTER | — | sì |
| 0x06 | HEARTBEAT | — | no (10 Hz se non c'è altro traffico) |
| 0x07 | SET_ANGLE | `uint8 asse (0 pan, 1 tilt), int16 gradi·10, uint16 velocità °/s (0 = default)` | sì (`BAD_PAYLOAD` fuori 0–180) |

`dx, dy ∈ [-1, 1]` = errore normalizzato del naso rispetto al centro immagine. Il PC
non decide gli angoli: la legge di controllo resta sull'ESP (anello deterministico a
50 Hz). `SET_ANGLE` serve a validazione/posizionamento manuale; la velocità è limitata
allo slew validato (40 µs/tick ≈ 180 °/s).

## Messaggi ESP → PC

| type | nome | payload |
|---|---|---|
| 0x81 | ACK | `uint8 seq, uint8 type, uint8 result` (0 OK, 1 REJECTED, 2 BAD_PAYLOAD) |
| 0x82 | STATUS | 18 B: `u8 state, u8 flags(bit0 armed, bit1 hw_ok), i16 pan·10, i16 tilt·10, u16 età errore ms, u16 rx_ok, u16 rx_bad, u16 errori I2C, u32 ultimo pc_ts` — a 10 Hz |
| 0x83 | LOG | testo UTF-8 |

Stati: 0 BOOT, 1 DISARMED, 2 TRK, 3 HOLD, 4 SEARCH, 5 LINK_LOST, 6 MANUAL.

## Regole di sicurezza

- L'ESP parte **DISARMED**. ARM e DISARM sono comandi espliciti (niente più toggle).
- **Watchdog ESP**: armato e nessun frame valido per 500 ms → disarm + centro, stato
  `LINK_LOST`. La testa NON va in SEARCH da sola se il PC muore.
- **Watchdog PC**: nessuno STATUS per 1 s → link giù, il PC abbandona l'intenzione di ARM.
  A ogni (ri)connessione il PC manda prima DISARM: serve sempre un umano per riarmare.
- Comandi con ACK ritrasmessi ogni 100 ms fino a 5 volte; HALT finché non arriva l'ACK.
- NaN/inf rifiutati su entrambi i lati; errori saturati a ±1; angoli saturati alla
  calibrazione; `set_pulse_us` rifiuta impulsi fuori 500–2500 µs.

## Banda

ERROR = 16 B a 60 Hz ≈ 1 KB/s; STATUS 26 B a 10 Hz. A 115200 baud (~11,5 KB/s) un
frame ERROR occupa ~1,4 ms di linea.
