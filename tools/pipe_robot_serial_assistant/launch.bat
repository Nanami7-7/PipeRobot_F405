@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0launch.ps1"
set "exitCode=%ERRORLEVEL%"
if not "%exitCode%"=="0" (
    echo.
    echo PipeRobot Serial Assistant failed to start. Exit code: %exitCode%
    pause
)
endlocal
exit /b %exitCode%
