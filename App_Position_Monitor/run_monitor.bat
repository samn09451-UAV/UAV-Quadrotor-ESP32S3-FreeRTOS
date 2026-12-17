@echo off
title Kalman Position & Telemetry Monitor
cd /d "%~dp0"
echo Dang khoi dong Giao dien Quan sat Chuyen sau Kalman Position...
python app_position_monitor.py
if %ERRORLEVEL% NEQ 0 (
    echo [LOI] Khong the chay script. Vui long kiem tra Python, PyQt5, pyqtgraph, pyserial.
    pause
)
