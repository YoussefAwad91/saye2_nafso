@echo off
rem Opens the simulator and the settings window. The car stands still until you press Start car.
title Autonomous car simulation
echo Starting. The first time takes a minute or two.
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash ./start.sh
if errorlevel 1 pause
