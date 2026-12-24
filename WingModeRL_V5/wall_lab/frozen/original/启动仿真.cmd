@echo off
setlocal
cd /d "%~dp0"
echo WingModeRL V5 : http://127.0.0.1:8765/
echo Close this console or press Ctrl+C to stop the simulation server.
wsl.exe -d WingModeRL-22.04 -u wingrl --cd "%~dp0." --exec bash ./run.sh server --open
if errorlevel 1 pause
