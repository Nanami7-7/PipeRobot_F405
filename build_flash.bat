@echo off
setlocal
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_flash.ps1" %*
set "ec=%ERRORLEVEL%"
if not "%ec%"=="0" (
    echo.
    echo Build/Flash failed. Exit code: %ec%
)
pause
endlocal
exit /b %ec%
