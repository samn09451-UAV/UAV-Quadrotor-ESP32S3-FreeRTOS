@echo off
title AutoMission 8-State Simulator - DATN FC ESP32-S3
echo ============================================================================
echo   KHOI DONG GIAO DIEN MO PHONG & KIEM THU AUTO-MISSION (ESP32-S3)
echo ============================================================================
echo [1/2] Dang chay kiem thu Unit Test C++ goc (test_mission_core.exe)...
"%~dp0test_mission_core.exe"
echo.
echo [2/2] Dang khoi dong Giao dien Do hoa Mo phong 3D (PyQt5 + pyqtgraph)...
python "%~dp0sim_automission_gui.py"
pause
