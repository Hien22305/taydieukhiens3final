@echo off
chcp 65001 >nul
title Drone Live Map Server
cd /d "%~dp0"

set "PIO_PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if exist "%PIO_PY%" (
    "%PIO_PY%" "%~dp0server.py" --open-browser %*
    if errorlevel 1 pause
    exit /b
)

where python >nul 2>nul
if not errorlevel 1 (
    python -c "import serial" >nul 2>nul
    if errorlevel 1 (
        echo Dang cai thu vien pyserial...
        python -m pip install pyserial
    )
    python "%~dp0server.py" --open-browser %*
    if errorlevel 1 pause
    exit /b
)

echo [LOI] Khong tim thay Python tren may tinh!
pause
