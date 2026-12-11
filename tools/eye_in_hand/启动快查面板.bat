@echo off
setlocal
set "AGV_WATCH_PY=%USERPROFILE%\Documents\AGVPanel\venv\Scripts\python.exe"
if not exist "%AGV_WATCH_PY%" (
    echo AGVPanel runtime missing. Install the existing pid_tuner panel environment first.
    pause
    exit /b 1
)
"%AGV_WATCH_PY%" "%~dp0quick_watch.py"
if errorlevel 1 pause
