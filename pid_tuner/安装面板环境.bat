@echo off
setlocal
set "AGV_PANEL_ENV=%USERPROFILE%\Documents\AGVPanel\venv"
if not exist "%AGV_PANEL_ENV%\Scripts\python.exe" (
    python -m venv "%AGV_PANEL_ENV%"
    if errorlevel 1 goto failed
)
"%AGV_PANEL_ENV%\Scripts\python.exe" -m pip install -r "%~dp0requirements-agv-panel.txt"
if errorlevel 1 goto failed
echo Panel runtime is ready. Run the launcher in this folder.
pause
exit /b 0
:failed
echo Installation failed. See the message above.
pause
exit /b 1
