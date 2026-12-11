@echo off
setlocal
set "AGV_PANEL_PY=%USERPROFILE%\Documents\AGVPanel\venv\Scripts\python.exe"
if not exist "%AGV_PANEL_PY%" (
    echo Panel runtime is missing. Run the installer in this folder first.
    pause
    exit /b 1
)
cd /d "%~dp0pid_tuner"
if not exist "action_tuner.py" (
    echo action_tuner.py not found.
    pause
    exit /b 1
)
"%AGV_PANEL_PY%" action_tuner.py
if errorlevel 1 pause
