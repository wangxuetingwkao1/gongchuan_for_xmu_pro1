@echo off
chcp 65001 >nul
setlocal
set "PYTHONPATH=%~dp0vendor;%PYTHONPATH%"
where py >nul 2>nul
if errorlevel 1 goto systempython
py -3 "%~dp0mechanism_calibration_panel.py"
goto finish
:systempython
python "%~dp0mechanism_calibration_panel.py"
:finish
if errorlevel 1 pause
endlocal
