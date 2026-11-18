# setup-demo.ps1 -- full setup on a new PC, no ESP-IDF needed.
# Requires: Python 3.12+ and Git (to clone the repo).
# Time: ~3 minutes (just pip install, no 2GB toolchain).

param(
    [string]$ComPort = "",
    [int]$CameraIndex = -1
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

Write-Host "=== DEMO SETUP - head tracking ===" -ForegroundColor Cyan

# --- 1. Python venv ---
Write-Host ""
Write-Host "[1/4] Python environment..." -ForegroundColor Yellow
if (-not (Test-Path "pc\venv")) {
    Push-Location pc
    python -m venv venv
    .\venv\Scripts\pip install -q -r requirements.txt esptool
    Pop-Location
    Write-Host "  venv created, dependencies installed"
} else {
    Write-Host "  venv already exists (skip)"
}

# --- 2. Check firmware ---
Write-Host ""
Write-Host "[2/4] Pre-built firmware..." -ForegroundColor Yellow
$bins = @("firmware\bootloader.bin", "firmware\partition-table.bin", "firmware\esp32-s3.bin")
$missing = @($bins | Where-Object { -not (Test-Path $_) })
if ($missing.Count -gt 0) {
    Write-Host "  ERROR: missing $($missing -join ', ')" -ForegroundColor Red
    Write-Host "  Clone the full repo or copy .bin files from build/"
    exit 1
}
Write-Host "  3 .bin files found"

# --- 3. Flash (if port given) ---
Write-Host ""
Write-Host "[3/4] Flash ESP32..." -ForegroundColor Yellow
if ($ComPort) {
    pc\venv\Scripts\python.exe flash.py $ComPort
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  flash failed - check cable and port" -ForegroundColor Red
        exit 1
    }
} else {
    Write-Host "  skipped (use -ComPort COM<N> to flash now, or later with flash.py)"
}

# --- 4. Instructions ---
Write-Host ""
Write-Host "[4/4] Ready! To run the demo:" -ForegroundColor Green
Write-Host ""
Write-Host "  1. Bench PSU 6.0V / 3A (output OFF), then switch ON"
Write-Host "  2. cd pc; .\venv\Scripts\activate"
$camHint = if ($CameraIndex -ge 0) { "--camera $CameraIndex" } else { "--camera 0 (or 1)" }
$comHint = if ($ComPort) { $ComPort } else { "COM<N>" }
Write-Host "  3. python face_tracker.py $camHint --port $comHint"
Write-Host "  4. SPACE to arm - the head searches and follows"
Write-Host "  5. ESC to stop everything"
Write-Host ""
Write-Host "  Troubleshooting: docs\demo-checklist.md"
Write-Host ""
