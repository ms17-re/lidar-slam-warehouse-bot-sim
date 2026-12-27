@echo off
rem Close mapping and teleoperation first. This resets the simulated robot/world.
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- env LIBGL_ALWAYS_SOFTWARE=1 bash scripts/start_navigation.sh
if errorlevel 1 pause
