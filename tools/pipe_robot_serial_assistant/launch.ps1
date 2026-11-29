$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$appDir = Join-Path $PSScriptRoot "app"
$venv = Join-Path $PSScriptRoot ".venv"
$python = Join-Path $venv "Scripts\python.exe"
$pythonw = Join-Path $venv "Scripts\pythonw.exe"

Set-Location -LiteralPath $root

# Qt can emit repetitive font-database warnings for fallback scripts on Windows.
# They do not indicate a GUI or protocol failure and obscure real startup errors.
$env:QT_LOGGING_RULES = "qt.text.font.db.warning=false"

if (-not (Test-Path -LiteralPath $python)) {
    $systemPython = Get-Command python.exe -ErrorAction SilentlyContinue
    if (-not $systemPython) {
        throw "Python 3.11+ was not found. Install Python, then run this launcher again."
    }
    & $systemPython.Source -m venv $venv
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to create the project-local GUI environment."
    }
}

$moduleCheck = "import PySide6, serial"
& $python -c $moduleCheck 2>$null
if ($LASTEXITCODE -ne 0) {
    & $python -m pip install -r (Join-Path $appDir "requirements.txt")
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to install the GUI dependencies."
    }
}

# Keep the console attached to the GUI process. This makes Qt/import/startup
# failures visible when the launcher is double-clicked instead of silently
# disappearing through pythonw.exe.
& $python (Join-Path $appDir "serial_console.py")
$exitCode = $LASTEXITCODE
if ($exitCode -ne 0) {
    Write-Host "GUI exited with code $exitCode" -ForegroundColor Red
    Read-Host "Press Enter to close"
}
exit $exitCode
