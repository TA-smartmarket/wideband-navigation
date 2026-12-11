@echo off
cd /d "%~dp0"
set "ENCODER_PYTHON=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if exist "%ENCODER_PYTHON%" (
    "%ENCODER_PYTHON%" monitor.py --port COM9
) else (
    python monitor.py --port COM9
)
if errorlevel 1 pause
