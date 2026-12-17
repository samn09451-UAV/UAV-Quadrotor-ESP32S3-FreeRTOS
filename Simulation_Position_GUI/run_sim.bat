@echo off
title Kalman 2D v1.5 - Drone Simulation Testbench
cd /d "%~dp0"
echo Dang khoi chay giao dien mo phong Kalman 2D v1.5...
python sim_position_gui.py
if %ERRORLEVEL% NEQ 0 (
    echo [LOI] Khong the chay script. Vui long kiem tra Python, PyQt5, pyqtgraph.
    pause
)
