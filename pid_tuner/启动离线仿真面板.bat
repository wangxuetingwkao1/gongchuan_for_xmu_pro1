@echo off
setlocal
set "AGV_PANEL_PY=%USERPROFILE%\Documents\AGVPanel\venv\Scripts\python.exe"
if not exist "%AGV_PANEL_PY%" (
    echo Panel runtime is missing. Run the installer in this folder first.
    pause
    exit /b 1
)
cd /d "%~dp0"
"%AGV_PANEL_PY%" "%~dp0mission_panel.py" --simulate
if errorlevel 1 pause
