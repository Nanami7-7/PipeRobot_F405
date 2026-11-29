@echo off
setlocal
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\launch_hardware_acceptance_gui.ps1" %*
if errorlevel 1 pause
endlocal
