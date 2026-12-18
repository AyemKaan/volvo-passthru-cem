@echo off
title Volvo OBD Professional - Diagnostic Suite Core
cd /d "%~dp0"
echo =================================================================
echo   Volvo OBD Professional · J2534 Diagnostic Suite (Volvo Core)
echo   Dual-Bus HS-CAN (500k) + MS-CAN (125k Pin 3/11) + K-Line
echo   Volvo D2-on-CAN (0x000FFFFE) + UDS (ISO-TP) · 4,147 Volvo DTCs
echo   Standard SAE J2534-1/2 PassThru Interfaces (Windows Registry)
echo =================================================================
echo.
echo Starting high-speed native C++ diagnostic server...
volvo_diag_server.exe
pause
