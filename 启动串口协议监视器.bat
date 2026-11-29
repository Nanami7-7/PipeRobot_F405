@echo off
setlocal
cd /d "%~dp0"

call "%~dp0tools\pipe_robot_serial_assistant\launch.bat" %*
set "exitCode=%ERRORLEVEL%"

if not "%exitCode%"=="0" (
    echo.
    echo PipeRobot Serial Assistant failed to start. Exit code: %exitCode%
    pause
)

endlocal
exit /b %exitCode%
