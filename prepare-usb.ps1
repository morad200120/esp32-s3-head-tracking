# prepare-usb.ps1 -- prepara una chiavetta USB con TUTTO il necessario.
# Da eseguire sul TUO PC (che ha Python e internet), PRIMA della demo.
# Risultato: una cartella che copi su USB e che funziona su QUALUNQUE PC.

param(
    [string]$UsbPath = "D:\demo-kit"   # <-- cambia con la lettera della tua USB
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path

Write-Host "=== PREPARA USB DEMO KIT ===" -ForegroundColor Cyan
Write-Host "Destinazione: $UsbPath"

# --- crea la cartella ---
if (Test-Path $UsbPath) { Remove-Item $UsbPath -Recurse -Force }
New-Item -ItemType Directory -Path $UsbPath -Force | Out-Null

# --- 1. copia la repo completa (firmware .bin inclusi) ---
Write-Host "[1/3] Copio la repo..." -ForegroundColor Yellow
$repoZip = "$UsbPath\esp32-s3-head-tracking.zip"
git -C $root archive --format=zip -o $repoZip HEAD
if ($LASTEXITCODE -ne 0) {
    # fallback: copia la cartella direttamente
    Copy-Item $root "$UsbPath\esp32-s3-head-tracking" -Recurse -Force
    Write-Host "  repo copiata come cartella"
} else {
    Write-Host "  repo zippata: $([math]::Round((Get-Item $repoZip).Length/1MB, 1)) MB"
}

# --- 2. scarica il installer di Python (se il PC non ce l'ha) ---
Write-Host "[2/3] Scarico Python installer..." -ForegroundColor Yellow
$pyInstaller = "$UsbPath\python-3.12.8-amd64.exe"
if (-not (Test-Path $pyInstaller)) {
    $url = "https://www.python.org/ftp/python/3.12.8/python-3.12.8-amd64.exe"
    try {
        Invoke-WebRequest -Uri $url -OutFile $pyInstaller -UseBasicParsing
        Write-Host "  Python installer: $([math]::Round((Get-Item $pyInstaller).Length/1MB)) MB"
    } catch {
        Write-Host "  ERRORE download Python: $_" -ForegroundColor Red
        Write-Host "  Scaricalo a mano da python.org e mettilo su USB"
    }
} else {
    Write-Host "  gia' presente"
}

# --- 3. scarica i wheel Python (installazione offline, senza internet) ---
Write-Host "[3/3] Scarico i pacchetti Python (per installare offline)..." -ForegroundColor Yellow
$wheelsDir = "$UsbPath\wheels"
New-Item -ItemType Directory -Path $wheelsDir -Force | Out-Null
Push-Location $root\pc
pip download -r requirements.txt esptool -d $wheelsDir -q
Pop-Location
$wheelsCount = (Get-ChildItem $wheelsDir).Count
Write-Host "  $wheelsCount pacchetti .whl scaricati"

# --- istruzioni per la demo ---
$readme = @"
=== DEMO KIT — istruzioni per il 22 ===

SE IL PC HA PYTHON (verifica: python --version):

  1. Estrai la repo (zip) o copia la cartella
  2. cd esp32-s3-head-tracking
  3. .\setup-demo.ps1 -ComPort COM7
  4. cd pc; .\venv\Scripts\activate
  5. python face_tracker.py --camera 0 --port COM7
  6. SPAZIO per armare

SE IL PC NON HA PYTHON:

  1. Installa Python: doppio clic su python-3.12.8-amd64.exe
     IMPORTANT: spunta "Add Python to PATH" durante l'installazione!
  2. Segui i passi qui sopra

SE NON C'E' INTERNET (installazione offline):

  1. Dopo aver creato il venv, invece di pip install -r requirements.txt:
     pip install --no-index --find-links=wheels -r pc/requirements.txt esptool

FLASH D'EMERGENZA (se serve riflashare l'ESP32):

  pc\venv\Scripts\python.exe flash.py COM7

TASTI DURANTE LA DEMO:
  SPAZIO = arma/disarma
  ESC    = halt (ferma e centra)
  F      = schermo intero
  TAB    = cambia faccia
  Q      = esci
"@
$readme | Out-File "$UsbPath\LEGGI-MI.txt" -Encoding UTF8

Write-Host ""
Write-Host "=== USB KIT PRONTO ===" -ForegroundColor Green
Write-Host "Contenuto di $UsbPath :"
Get-ChildItem $UsbPath -Recurse -Depth 0 | ForEach-Object {
    $size = if ($_.PSIsContainer) { "" } else { "$([math]::Round($_.Length/1MB, 1)) MB" }
    Write-Host "  $($_.Name) $size"
}
Write-Host ""
Write-Host "Copia questa cartella su una chiavetta USB."
Write-Host "Leggi LEGGI-MI.txt sul PC della demo."
