@echo off
rem WSLg software rendering is the validated path on this host.
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- env LIBGL_ALWAYS_SOFTWARE=1 bash scripts/start_mapping.sh
if errorlevel 1 pause
