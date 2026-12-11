@echo off
cd /d "%~dp0"
if exist "C:\Users\16844\Documents\AGVPanel\venv\Scripts\python.exe" (
 "C:\Users\16844\Documents\AGVPanel\venv\Scripts\python.exe" panel.py
) else (
 py -3 panel.py
)
pause
