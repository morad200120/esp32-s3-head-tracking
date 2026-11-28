# SETUP — installare il progetto su un nuovo computer

Tempo richiesto: ~30 minuti (di cui 20 per ESP-IDF).

## Prerequisiti

- Windows 10/11
- [Python 3.12+](https://python.org) (o `pyenv`)
- [Git](https://git-scm.com)
- Scheda ESP32-S3 con cavo USB (dati, non solo carica)
- Telecamera USB (IMX678 o compatibile)
- Alimentatore da banco 6,0 V / 3 A per i servi
- PCA9685 + 2× servo MG9965/MG996R cablati (vedi `docs/diagrammi/collegamenti.svg`)

## 1. Clona la repo

```powershell
git clone https://github.com/morad200120/esp32-s3-head-tracking.git
cd esp32-s3-head-tracking
```

## 2. ESP-IDF (il pezzo grosso)

1. Scarica e installa **ESP-IDF v6.1** con l'[ESP-IDF Installer](https://dl.espressif.com/dl/esp-idf/)
2. Alla fine dell'installazione, scegli il target **esp32s3**
3. Verifica: apri il terminale «ESP-IDF 6.1 PowerShell» e digita `idf.py --version`

## 3. Firmware

```powershell
# dal terminale ESP-IDF PowerShell, nella cartella del progetto:
idf.py build
```

Se builda verde, collega la scheda e:

```powershell
# trova la porta COM in Gestione dispositivi → porte COM
idf.py -p COM<N> flash   # niente monitor: la UART porta frame binari
```

Dovresti vedere: `pca.init -> ESP_OK`, `pca.begin -> ESP_OK`, prompt `head>`.
**Nota**: il sistema parte DISARMATO. Digita `A` per armare.

## 4. Python (il tracker)

```powershell
cd pc
python -m venv venv
.\venv\Scripts\activate
pip install -r requirements.txt
```

## 5. Prima prova (senza servo, solo video)

```powershell
python face_tracker.py --camera <N>
```

Se vedi la finestra con la tua faccia e il rettangolo verde: la percezione funziona.

## 6. Prova completa (con servi)

1. Chiudi il monitor ESP-IDF (la COM non si condivide)
2. Alimentatore da banco: 6,0 V, limite 3 A, **uscita spenta**
3. Collega i cavi: SDA→GPIO8, SCL→GPIO9, VCC(pca)→3V3, GND in comune
4. Accendi l'alimentatore
5. Lancia:

```powershell
python face_tracker.py --camera <N> --port COM<N>
```

6. Premi **SPAZIO** per armare → la testa parte in SEARCH e ti cerca

## Problemi comuni

| Sintomo | Causa | Cura |
|---|---|---|
| `ERRORE: seriale non apribile` | monitor ancora aperto | chiudi il monitor ESP-IDF |
| Finestra nera | camera occupata o USB sbagliato | chiudi OBS/Zoom, prova `--camera 0` poi `--camera 1` |
| `pca.begin -> ESP_ERR_INVALID_RESPONSE` | fili I2C o alimentazione | controlla SDA/SCL/GND, accendi il 6V |
| Servi non si muovono | alimentatore spento o limite troppo basso | accendi, alza il limite a 3A |
| FPS < 30 | poca luce o PC carico | accendi la lampada, chiudi le app |
| Immagine bruciata | esposizione manuale in memoria | `python tools/reset_camera.py` |

## File importanti

| File | Cos'è |
|---|---|
| `pc/config.yaml` | TUTTE le tarature (camera, tracking, filtri, seriale) — vedi docs/rebuild.md |
| `main/tracker.hpp` | Tarature del controllore (deg/tick, deadband, slew) |
| `main/main.cpp` | Calibrazioni e canali dei servi |
| `pc/camera_probe.py` | Diagnostica camera (fps, formato, backend) |
| `pc/tools/analizza_calci.py` | Misura la risposta a gradino (taratura) |
