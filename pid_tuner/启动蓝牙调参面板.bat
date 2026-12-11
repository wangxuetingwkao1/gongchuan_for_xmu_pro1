@echo off
setlocal
set "AGV_PANEL_PY=%USERPROFILE%\Documents\AGVPanel\venv\Scripts\python.exe"
if not exist "%AGV_PANEL_PY%" exit /b 1
cd /d "%~dp0"
"%AGV_PANEL_PY%" "%~dp0dbg_panel.py" --ble
if errorlevel 1 pause
