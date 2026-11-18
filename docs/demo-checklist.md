# CHECKLIST DEMO — pre-presentazione e ripristino d'emergenza

Leggilo la sera prima, stampalo per la presentazione.

## La sera prima (10 minuti)

- [ ] `git pull` — hai l'ultima versione
- [ ] `idf.py build` — compila verde
- [ ] Prova completa: flash → Python → SPAZIO → la testa ti segue
- [ ] Prova ESC: si ferma e si centra
- [ ] Prova SPAZIO: si arma/disarma
- [ ] Registra un **video di backup** del funzionamento con il telefono
      (se tutto salta domani, puoi mostrarlo)
- [ ] Carica: cavo USB della camera, cavo USB dell'ESP32, alimentatore
- [ ] Chiudi TUTTE le app che usano la camera (OBS, Zoom, Teams)

## 15 minuti prima (setup fisico)

1. Monta la testa sulla scrivania, camera rivolta alla sedia
2. Collega: USB ESP32, USB camera, alimentatore (6,0 V / 3 A, **SPENTO**)
3. Accendi il PC, apri Gestione dispositivi → segna i numeri COM
4. Apri il terminale ESP-IDF PowerShell:

```powershell
cd <cartella progetto>
idf.py -p COM<N> flash monitor
```

5. Aspetta `head>` — digita `S` per verificare le posizioni
6. **Chiudi il monitor** (Ctrl+])
7. Apri un secondo terminale:

```powershell
cd <cartella progetto>\pc
.\venv\Scripts\activate
python face_tracker.py --camera <N> --port COM<N>
```

8. Verifica: finestra video, rettangolo sulla tua faccia, ~59 fps
9. **NON premere SPAZIO ancora** — si arma durante la demo

## Durante la demo

1. Presenta il progetto (la finestra è già aperta, DISARMED)
2. Siediti davanti alla camera
3. Premi **SPAZIO** → ARMED → SEARCH parte → ti trova → ti segue
4. Muoviti: la testa ti insegue
5. Esci dall'inquadratura → HOLD → SEARCH ti ritrova
6. Premi **SPAZIO** → DISARMED → la testa si ferma (bordo rosso)
7. Premi **ESC** → halt, torna al centro

## PIANO B — se qualcosa va storto

### La testa non si muove (DISARMED e non si arma)
```powershell
# nel terminale Python: premi SPAZIO
# se non risponde: chiudi Python, apri il monitor:
idf.py -p COM<N> monitor
# al prompt head> digita: A
# chiudi il monitor, rilancia Python
```

### La camera non si apre / finestra nera
```powershell
# chiudi TUTTO (Python, OBS, Zoom), poi:
python tools/reset_camera.py
# rilancia face_tracker.py
# se ancora nera: cambia porta USB della camera, poi prova --camera 0 e --camera 1
```

### L'immagine è bruciata / colorsi strani
```powershell
# l'esposizione manuale e' rimasta in memoria (capita):
python tools/reset_camera.py
# rilancia
```

### L'ESP32 non risponde (pca.begin fallisce)
```powershell
# 1. Controlla l'alimentatore: acceso? 6,0 V? limite 3 A?
# 2. Controlla i fili: SDA→GPIO8, SCL→GPIO9, GND in comune
# 3. Se ancora fallisce: stacca e riattacca l'USB dell'ESP32
# 4. Ultima spiaggia: idf.py -p COM<N> flash monitor (riflasha)
```

### Un servo non si muove / fa rumore
```powershell
# 1. Alimentatore: l'uscita e' ACCESA?
# 2. Il limite di corrente e' 3 A? (se scatta, alza)
# 3. Il connettore del servo sul PCA9685 e' nel canale giusto?
#    pan = CH0, tilt = CH15
# 4. Se fa un ronzio continuo: e' contro il finecorsa meccanico.
#    Premi ESC per centrarlo. Se non si centra: spegni, muovi a mano, riaccendi.
```

### Il Python va in crash
```powershell
# rilancia e basta:
python face_tracker.py --camera <N> --port COM<N>
# premi SPAZIO per armare
```

### TUTTO salta, niente funziona
1. Apri il monitor: `idf.py -p COM<N> monitor`
2. Al prompt `head>` usa i comandi manuali:
   - `D 0.5 0` → gira il pan a destra
   - `D -0.5 0` → gira a sinistra
   - `D 0 0.5` → tilt su
   - `C` → centro
   - `A` → arma (search parte)
3. Dimostra il funzionamento dalla REPL (meno scenografico ma funziona)

### ULTIMA SPIRALE: il video di backup
Mostra il video registrato la sera prima. Meglio che niente.

## Le tre regole d'oro della demo

1. **SPAZIO per armare, ESC per fermare** — le conosci a memoria
2. **Non forzare MAI i servi a mano con l'alimentatore acceso**
3. **Se qualcosa suona strano, premi ESC** — costa niente e mette in sicurezza
