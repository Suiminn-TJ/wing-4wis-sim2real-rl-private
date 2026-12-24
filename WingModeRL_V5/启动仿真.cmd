@echo off
setlocal
cd /d "%~dp0"
echo WingModeRL V5 - Draw and simulate - http://127.0.0.1:8767/?case=P1^&studio=1
echo Loading MuJoCo and verifying data. Press Ctrl+C to stop.
wsl.exe -d WingModeRL-22.04 -u wingrl --cd "%~dp0." --exec bash wall_lab/run.sh desk_wall --studio --open
if errorlevel 1 pause
