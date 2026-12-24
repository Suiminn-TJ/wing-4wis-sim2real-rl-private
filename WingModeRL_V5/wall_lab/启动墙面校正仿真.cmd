@echo off
setlocal
cd /d "%~dp0"
echo WingModeRL V5 - wall alignment - http://127.0.0.1:8767/wall_lab/index.html
echo Press Ctrl+C to stop the local simulator.
wsl.exe -d WingModeRL-22.04 -u wingrl --cd "%~dp0.." --exec bash wall_lab/run.sh desk_wall --archive --open
if errorlevel 1 pause
