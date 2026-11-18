# setup-demo.ps1 — setup completo su un PC nuovo, senza ESP-IDF.
# Richiede solo: Python 3.12+ e Git (per clonare la repo).
# Tempo: ~3 minuti (solo pip install, niente toolchain da 2 GB).

param(
    [string]$ComPort = "",
    [int]$CameraIndex = -1
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

Write-Host "=== SETUP DEMO — head tracking ===" -ForegroundColor Cyan

# --- 1. Python venv ---
Write-Host "`n[1/4] Ambiente Python..." -ForegroundColor Yellow
if (-not (Test-Path "pc\venv")) {
    Push-Location pc
    python -m venv venv
    .\venv\Scripts\pip install -q -r requirements.txt esptool
    Pop-Location
    Write-Host "  venv creato e dipendenze installate"
} else {
    Write-Host "  venv gia' presente (salto)"
}

# --- 2. Verifica firmware ---
Write-Host "`n[2/4] Firmware pre-compilato..." -ForegroundColor Yellow
$bins = @("firmware\bootloader.bin", "firmware\partition-table.bin", "firmware\esp32-s3.bin")
$missing = $bins | Where-Object { -not (Test-Path $_ }
if ($missing) {
    Write-Host "  ERRORE: mancano $($missing -join ', ')" -ForegroundColor Red
    Write-Host "  Clona la repo completa o copia i .bin da build/"
    exit 1
}
Write-Host "  3 file .bin presenti ($([math]::Round((Get-Item firmware\esp32-s3.bin).Length/1KB)) KB app)"

# --- 3. Flash (se richiesta la porta) ---
Write-Host "`n[3/4] Flash ESP32..." -ForegroundColor Yellow
if ($ComPort) {
    pc\venv\Scripts\python.exe flash.py $ComPort
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  flash fallito — controlla cavo e porta" -ForegroundColor Red
        exit 1
    }
} else {
    Write-Host "  salto (usa -ComPort COM<N> per flashare ora, o dopo con flash.py)"
}

# --- 4. Istruzioni per il lancio ---
Write-Host "`n[4/4] Pronto! Per la demo:" -ForegroundColor Green
Write-Host "`n  1. Alimentatore 6,0 V / 3 A (uscita spenta), poi accendi"
Write-Host "  2. CD pc; .\venv\Scripts\activate"
$camHint = if ($CameraIndex -ge 0) { "--camera $CameraIndex" } else { "--camera 0 (o 1)" }
$comHint = if ($ComPort) { $ComPort } else { "COM<N>" }
Write-Host "  3. python face_tracker.py $camHint --port $comHint"
Write-Host "  4. SPAZIO per armare → la testa cerca e segue"
Write-Host "  5. ESC per fermare tutto"
Write-Host "`n  In caso di guaio: docs\demo-checklist.md (piano B per ogni scenario)"
Write-Host ""
