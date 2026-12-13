# build-release.ps1 -- ricostruisce gli eseguibili in release\ (girano da soli: sul PC che li
# usa non servono ne' Python ne' ESP-IDF).
#
#   release\face_tracker.exe   lato PC. Al primo avvio crea config.yaml accanto a se' (porta COM,
#                              camera, tarature); il modello YuNet e' dentro
#   release\flash.exe          flasha l'ESP32-S3:  flash.exe COM<N>   (i 3 .bin sono dentro)
#
# Uso (PowerShell, dalla cartella del progetto):
#   .\build-release.ps1                   # dopo aver cambiato il codice PC
#   .\build-release.ps1 -UpdateFirmware   # dopo idf.py build: copia i .bin di build\ in firmware\
#   .\build-release.ps1 -Zip              # anche release\head-tracker-kit.zip (un file solo da copiare)
#   .\build-release.ps1 -OneDir           # una cartella per programma invece di un file unico
#                                         # (avvio piu' rapido; NON committarle: centinaia di file)
#
# L'ambiente e' un venv dedicato in %LOCALAPPDATA%\esp32-head-tracking\build-venv (stesso Python
# di pc\venv, pacchetti da pc\requirements-exe.txt): pc\venv non viene toccato.
# Istruzioni per chi usa gli eseguibili: release\LEGGI-MI.txt.

param(
    [string]$Python = "",       # interprete con cui creare il venv di build (default: pc\venv, poi "python")
    [switch]$UpdateFirmware,    # build\ -> firmware\ (i .bin sono in git, la build\ no)
    [switch]$Zip,               # crea anche release\head-tracker-kit.zip
    [switch]$OneDir
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$pc = Join-Path $root "pc"
$fw = Join-Path $root "firmware"
$release = Join-Path $root "release"
$cache = Join-Path $env:LOCALAPPDATA "esp32-head-tracking"
$venv = Join-Path $cache "build-venv"
$work = Join-Path $cache "pyinstaller"
$py = Join-Path $venv "Scripts\python.exe"
$kitZip = Join-Path $release "head-tracker-kit.zip"
$model = "face_detection_yunet_2023mar.onnx"
$bins = @{                                   # file in build\ -> nome in firmware\
    "bootloader\bootloader.bin"            = "bootloader.bin"
    "partition_table\partition-table.bin"  = "partition-table.bin"
    "esp32-s3.bin"                         = "esp32-s3.bin"
}

function Invoke-Native([string]$exe, [string[]]$arguments, [string]$log, [switch]$Quiet) {
    # Esegue un programma esterno: l'output completo va in $log, a schermo solo le righe che
    # contano. ErrorActionPreference e' locale: una riga su stderr di un exe non e' un errore.
    $ErrorActionPreference = "Continue"
    & $exe @arguments 2>&1 | ForEach-Object { "$_" } | Out-File $log -Encoding utf8
    if (-not $Quiet) {
        Get-Content $log | Where-Object { $_ -match "WARNING|ERROR|Traceback|rror:" -and
                                          $_ -notmatch "Cache entry deserialization" } |
            ForEach-Object { Write-Host "  $_" -ForegroundColor DarkGray }
    }
    return $LASTEXITCODE
}

function Get-ZString([byte[]]$bytes, [int]$offset, [int]$count) {
    ([Text.Encoding]::ASCII.GetString($bytes, $offset, $count) -split "`0")[0]
}

function Get-AppInfo([string]$bin) {
    # Data e versione IDF dal descrittore dell'app ESP-IDF (in testa all'immagine, offset 0x20)
    $b = [IO.File]::ReadAllBytes($bin)
    "$(Get-ZString $b 0x80 16) $(Get-ZString $b 0x70 16) - ESP-IDF $(Get-ZString $b 0x90 32)"
}

Write-Host "=== BUILD RELEASE - head tracking ===" -ForegroundColor Cyan

# --- 0. firmware: build\ -> firmware\ ---
if ($UpdateFirmware) {
    if (-not (Test-Path "$root\build\esp32-s3.bin")) { throw "manca build\esp32-s3.bin: lancia prima idf.py build" }
    $app = Get-Item (Join-Path $root "build\esp32-s3.bin")
    $newest = Get-ChildItem (Join-Path $root "main"), (Join-Path $root "components") -Recurse -File |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($app.LastWriteTime -lt $newest.LastWriteTime) {
        Write-Host "  ATTENZIONE: build\esp32-s3.bin e' piu' vecchio di $($newest.Name): lancia prima idf.py build" -ForegroundColor Yellow
    }
    foreach ($b in $bins.Keys) {
        Copy-Item (Join-Path $root "build\$b") (Join-Path $fw $bins[$b]) -Force
    }
    Write-Host "[0] firmware\ aggiornato da build\ (app del $(Get-AppInfo "$fw\esp32-s3.bin"))" -ForegroundColor Yellow
}

# --- 1. ambiente di build ---
if (-not $Python) {
    $Python = Join-Path $pc "venv\Scripts\python.exe"
    if (-not (Test-Path $Python)) { $Python = "python" }
}
New-Item -ItemType Directory -Path $work -Force | Out-Null
if (-not (Test-Path $py)) {
    Write-Host "[1] Creo l'ambiente di build (solo la prima volta)..." -ForegroundColor Yellow
    $rc = Invoke-Native $Python @("-m", "venv", $venv) "$work\venv.log"
    if ($rc -ne 0) { throw "python -m venv fallito (exit $rc): guarda $work\venv.log" }
}
Write-Host "[1] Installo le dipendenze (pc\requirements-exe.txt)..." -ForegroundColor Yellow
$rc = Invoke-Native $py @("-m", "pip", "install", "-q", "--disable-pip-version-check",
                          "-r", (Join-Path $pc "requirements-exe.txt")) "$work\pip.log"
if ($rc -ne 0) { throw "pip install fallito (exit $rc): guarda $work\pip.log" }

# --- 2-3. PyInstaller ---
$sep = [IO.Path]::PathSeparator            # ";" su Windows: separa sorgente e destinazione in --add-data
$common = @("-m", "PyInstaller", "--noconfirm", "--console", "--distpath", $release,
            $(if ($OneDir) { "--onedir" } else { "--onefile" }))
$modelSrc = Join-Path $pc $model
if (-not (Test-Path $modelSrc)) { throw "manca $modelSrc" }

# Avviato con un doppio clic, un errore chiuderebbe la finestra prima che si possa leggere.
$hook = "$work\frozen_console_hook.py"
@'
import sys


def _report(exc_type, exc, tb):
    import traceback
    traceback.print_exception(exc_type, exc, tb)
    if len(sys.argv) == 1 and sys.stdin is not None and sys.stdin.isatty():
        input("\nErrore (vedi sopra). Premi Invio per chiudere...")
    sys.exit(1)


sys.excepthook = _report
'@ | Out-File $hook -Encoding ascii

Write-Host "[2] face_tracker.exe ..." -ForegroundColor Yellow
$rc = Invoke-Native $py ($common + @(
    "--name", "face_tracker", "--paths", $pc, "--runtime-hook", $hook,
    "--workpath", "$work\face_tracker", "--specpath", "$work\face_tracker",
    "--add-data", "$pc\config.yaml${sep}.",
    "--add-data", "$modelSrc${sep}.",
    "$pc\face_tracker.py")) "$work\face_tracker.log"
if ($rc -ne 0) { throw "PyInstaller fallito su face_tracker (exit $rc): guarda $work\face_tracker.log" }

Write-Host "[3] flash.exe ..." -ForegroundColor Yellow
$rc = Invoke-Native $py ($common + @(
    "--name", "flash",
    "--workpath", "$work\flash", "--specpath", "$work\flash",
    "--add-data", "$fw\bootloader.bin${sep}firmware",
    "--add-data", "$fw\partition-table.bin${sep}firmware",
    "--add-data", "$fw\esp32-s3.bin${sep}firmware",
    "$root\flash.py")) "$work\flash.log"
if ($rc -ne 0) { throw "PyInstaller fallito su flash (exit $rc): guarda $work\flash.log" }

if ($OneDir) {
    $ftDir = "$release\face_tracker"
    Write-Host ""
    Write-Host "=== FATTO (modalita' cartella) ===" -ForegroundColor Green
    Write-Host "  $ftDir\face_tracker.exe"
    Write-Host "  $release\flash\flash.exe"
    exit 0
}
$ftExe = "$release\face_tracker.exe"

# --- 4. cosa c'e' dentro ---
$versions = @'
from importlib.metadata import version
import platform
print("  Python " + platform.python_version())
for p in ("numpy", "opencv-python", "pyserial", "PyYAML", "esptool", "pyinstaller"):
    print(f"  {p}=={version(p)}")
'@ | & $py -I -
$info = @(
    "head tracking - eseguibili generati il $(Get-Date -Format 'yyyy-MM-dd HH:mm')",
    "",
    "firmware (dentro flash.exe)",
    "  app: $(Get-AppInfo "$fw\esp32-s3.bin")"
) + ($bins.Values | Sort-Object | ForEach-Object {
    $h = Get-FileHash "$fw\$_" -Algorithm SHA256
    "  {0,-20} {1,8} byte  sha256 {2}" -f $_, (Get-Item "$fw\$_").Length, $h.Hash.ToLower()
}) + @(
    "",
    "lato PC (dentro face_tracker.exe)"
) + $versions + @(
    "",
    "Per rigenerare tutto: .\build-release.ps1 [-UpdateFirmware]"
)
[IO.File]::WriteAllLines("$release\BUILD-INFO.txt", [string[]]$info)

# --- 5. zip facoltativo (creato fuori da release\: la zip non puo' contenere se stessa) ---
if ($Zip) {
    if (Test-Path $kitZip) { Remove-Item $kitZip -Force }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $zipTmp = Join-Path $work "head-tracker-kit.zip"
    if (Test-Path $zipTmp) { Remove-Item $zipTmp -Force }
    [IO.Compression.ZipFile]::CreateFromDirectory($release, $zipTmp)
    Move-Item $zipTmp $kitZip
}

# --- 6. prova a freddo da una cartella vuota: camera ed ESP32 simulati, nessun hardware ---
Write-Host "[4] Provo face_tracker.exe da una cartella vuota, senza hardware (--sim --benchmark 5)..." -ForegroundColor Yellow
$st = "$work\selftest"
if (Test-Path $st) { Remove-Item $st -Recurse -Force }
New-Item -ItemType Directory -Path $st -Force | Out-Null
Copy-Item $ftExe $st
$rc = Invoke-Native "$st\face_tracker.exe" @("--sim", "--benchmark", "5") "$work\selftest.log" -Quiet
if ($rc -ne 0) { throw "face_tracker.exe non parte (exit $rc): guarda $work\selftest.log" }
if (-not (Test-Path "$st\config.yaml")) { throw "face_tracker.exe non ha creato config.yaml accanto a se'" }
$lines = Get-Content "$work\selftest.log"
$i = [Array]::IndexOf($lines, "=== benchmark report ===")
if ($i -lt 0) { throw "face_tracker.exe non ha stampato il report: guarda $work\selftest.log" }
$lines[($i + 1)..($i + 3)] | ForEach-Object { Write-Host "  $_" -ForegroundColor DarkGray }
Write-Host "  config.yaml creato accanto all'exe; report completo: $work\selftest.log"

Write-Host ""
Write-Host "=== FATTO ===" -ForegroundColor Green
Get-ChildItem $release | ForEach-Object {
    $size = if ($_.PSIsContainer) { "<cartella>" } else { "{0,7:N1} MB" -f ($_.Length / 1MB) }
    Write-Host ("  {0,-24} {1}" -f $_.Name, $size)
}
Write-Host ""
Write-Host "Istruzioni per chi usa gli eseguibili: release\LEGGI-MI.txt"
