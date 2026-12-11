@echo off
setlocal
cd /d "%~dp0"
py -3 -B rehearsal_panel.py
if errorlevel 1 pause
