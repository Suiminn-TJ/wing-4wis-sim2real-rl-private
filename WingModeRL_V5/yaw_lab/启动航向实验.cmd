@echo off
setlocal
cd /d "%~dp0"
echo WingModeRL V5 - heading experiments - http://127.0.0.1:8766/yaw_lab/analysis.html
echo Close this console or press Ctrl+C to stop.
wsl.exe -d WingModeRL-22.04 -u wingrl --cd "%~dp0.." --exec bash yaw_lab/run.sh desk --open
if errorlevel 1 pause
